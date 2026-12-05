"""LoRa bridge: replaces the simulated RF mesh (living_map_radio) on real hardware.

One node per machine, ``role`` says which. It reads/writes LoRa lines through the
serial hub (living_map_hardware) and speaks the same ROS topics the simulation used,
so the Writer, Executor, gateway and command post code is unchanged.

role=writer
  inside/writer_status (RobotStatus)  -> LoRa telemetry ADVERT (reserved ID 0xFF01)
  writer/beacon_job (String JSON)      -> DROP through the payload, then WRITE + retries
                                          until the new beacon's ADVERT confirms it
  gateway heartbeat heard              -> radio/writer_link (Float32, delivery 0..1),
                                          /robot_estop and writer_return_request
  /map (Wi-Fi, when in range)          -> gateway/map_rx  (the Writer's last uploaded map)
role=executor (robot_id executor|firebot)
  beacon ADVERTs heard                 -> <id>/rf_rx (ByteMultiArray, the live memories)
  inside/<id>_beacon_write             -> TX 03 (RESOLVE or SUSPECT write-back)
  inside/<id>_status                   -> LoRa telemetry ADVERT
role=gateway
  beacon ADVERTs                       -> gateway/rf_rx, radio/metrics
  telemetry ADVERTs                    -> gateway/robot_status (RobotStatus)
  robots heard recently                -> radio/topology (E-STOP reach list)
  every heartbeat_period_s             -> heartbeat ADVERT (E-STOP and recall flags)

Everything inside the building therefore travels by LoRa, the same radio boundary as in
simulation. Only the briefing (MissionBrief + BeaconSeedBatch with the map) and the
Writer's map upload use the entrance Wi-Fi.
"""
from __future__ import annotations

from collections import deque
import json
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, ByteMultiArray, Float32, Float32MultiArray, String, UInt16

from living_map_beacons.protocol import FLAG_RESOLVED, decode
from living_map_interfaces.msg import RobotStatus

from .dongle_line import parse_line, tx_line
from .jobs import LinkQuality, WriteJobs
from .messages import (MSG_ADVERT, MSG_NAMES, MSG_RESOLVE, Heartbeat, RobotTelemetry, decode_heartbeat,
                       decode_telemetry, encode_heartbeat, encode_telemetry, from_message, is_reserved,
                       to_message)

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
SOURCE_TAG = "lora_bridge"


def _bytes(data) -> bytes:
    try:
        return bytes(data)
    except TypeError:
        return b"".join(v if isinstance(v, bytes) else bytes((v,)) for v in data)


class LoraBridge(Node):
    def __init__(self) -> None:
        super().__init__("lora_bridge", namespace="/living_map")
        self.declare_parameter("role", "writer")              # writer | executor | gateway
        self.declare_parameter("robot_id", "writer")          # writer | executor | firebot
        self.declare_parameter("serial_ns", "")               # default "/<robot_id>" or "/gateway"
        self.declare_parameter("telemetry_period_s", 5.0)
        self.declare_parameter("telemetry_min_gap_s", 1.0)
        self.declare_parameter("heartbeat_period_s", 5.0)
        self.declare_parameter("link_window_s", 30.0)
        self.declare_parameter("tx_answer_timeout_s", 0.6)
        self.declare_parameter("write_retry_s", 3.0)
        self.declare_parameter("write_timeout_s", 30.0)       # after a successful mechanical drop
        self.declare_parameter("manual_place_timeout_s", 300.0)  # operator places the beacon (fallback)
        self.declare_parameter("drop_answer_timeout_s", 5.0)
        self.declare_parameter("map_uplink_period_s", 5.0)
        self.declare_parameter("robot_silent_after_s", 20.0)

        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.role = str(p("role"))
        self.robot = "gateway" if self.role == "gateway" else str(p("robot_id"))
        ns = str(p("serial_ns")) or f"/{self.robot}"
        self.tx_q: deque[tuple[int, str, str]] = deque()      # (priority, line, label)
        self.waiting_answer_since = None
        self.counts = {"rx": 0, "rx_bad": 0, "tx": 0, "tx_err": 0, "adverts": 0, "telemetry": 0}
        self.link = LinkQuality(float(p("heartbeat_period_s")), float(p("link_window_s")))
        self.jobs = WriteJobs(retry_s=float(p("write_retry_s")))
        self.seq = int(time.time()) % 60000
        self.last_status = None
        self.last_tel_sent = 0.0
        self.last_state_sent = ""
        self.heard_estop = None
        self.heard_recall = False

        self.serial_tx = self.create_publisher(String, f"{ns}/serial/tx", 50)
        self.create_subscription(String, f"{ns}/lora/rx", self.on_rx_line, 100)
        self.create_subscription(String, f"{ns}/lora/tx_result", self.on_tx_result, 50)
        self.create_timer(0.05, self.pump_tx)

        if self.role in {"writer", "executor"}:
            self.estop_pub = self.create_publisher(String, "/robot_estop", LATCHED)
            self.create_subscription(RobotStatus, f"inside/{self.robot}_status", self.on_status, 20)
            self.create_timer(0.5, self.telemetry_tick)
        if self.role == "writer":
            self.link_pub = self.create_publisher(Float32, "radio/writer_link", 5)
            self.return_pub = self.create_publisher(Bool, "/living_map/writer_return_request", LATCHED)
            self.drop_result_pub = self.create_publisher(String, "writer/beacon_drop_result", 20)
            self.create_subscription(String, "writer/beacon_job", self.on_beacon_job, 20)
            self.create_subscription(String, f"{ns}/payload/events", self.on_payload, 20)
            self.map_pub = self.create_publisher(OccupancyGrid, "gateway/map_rx", LATCHED)
            self.create_subscription(OccupancyGrid, "/map", self.on_map, LATCHED)
            self.last_map_sent = 0.0
            self.pending_drops: dict[str, dict] = {}
            self.create_timer(1.0, self.writer_tick)
        if self.role == "executor":
            self.live_pub = self.create_publisher(ByteMultiArray, f"{self.robot}/rf_rx", 50)
            self.create_subscription(ByteMultiArray, f"inside/{self.robot}_beacon_write", self.on_write_back, 20)
            self.create_subscription(UInt16, f"inside/{self.robot}_beacon_confirmed",
                                     lambda m: setattr(self, "contact_beacon_id", int(m.data)), 20)
        if self.role == "gateway":
            self.rf_pub = self.create_publisher(ByteMultiArray, "gateway/rf_rx", 50)
            self.robot_pub = self.create_publisher(RobotStatus, "gateway/robot_status", 20)
            self.confirm_pub = self.create_publisher(UInt16, "gateway/beacon_confirmed", 20)
            self.metric_pub = self.create_publisher(Float32MultiArray, "radio/metrics", 50)
            self.topology_pub = self.create_publisher(String, "radio/topology", 5)
            self.gateway_estop = False
            self.gateway_recall = False
            self.robot_heard: dict[str, dict] = {}
            self.beacon_heard: dict[int, dict] = {}
            self.create_subscription(String, "/robot_estop", self.on_gateway_estop, LATCHED)
            self.create_subscription(Bool, "/living_map/writer_return_request", self.on_recall, LATCHED)
            self.create_timer(float(p("heartbeat_period_s")), self.send_heartbeat)
            self.create_timer(2.0, self.publish_topology)
        self.create_timer(15.0, lambda: self.get_logger().info(f"LoRa {self.role} counters {self.counts}"))
        self.get_logger().info(f"LoRa bridge role={self.role} robot={self.robot} serial={ns}")

    # ------------------------------------------------------------------ TX path
    def send(self, message: bytes, label: str, priority: int = 1) -> None:
        """Queue one 34-byte message. Lower priority number goes first (0 = write-backs)."""
        item = (priority, tx_line(message), label)
        if priority == 0:
            self.tx_q.appendleft(item)
        else:
            if len(self.tx_q) > 40:   # never let telemetry pile up behind a dead link
                self.tx_q = deque(i for i in self.tx_q if i[0] == 0)
            self.tx_q.append(item)

    def pump_tx(self) -> None:
        now = time.monotonic()
        if self.waiting_answer_since is not None:
            if now - self.waiting_answer_since < float(self.get_parameter("tx_answer_timeout_s").value):
                return   # half duplex: one packet in the air at a time
            self.waiting_answer_since = None
            self.counts["tx_err"] += 1
        if self.role == "writer":
            for message in self.jobs.due(time.time()):
                self.send(message, f"WRITE B{decode(message[1:]).beacon_id:03d}", priority=0)
            for job in self.jobs.pop_finished():
                self._job_finished(job)
        if not self.tx_q:
            return
        _, line, label = self.tx_q.popleft()
        self.serial_tx.publish(String(data=line))
        self.waiting_answer_since = now
        self.counts["tx"] += 1
        self.get_logger().debug(f"TX {label}")

    def on_tx_result(self, msg: String) -> None:
        line = parse_line(msg.data)
        if line.kind in {"ok", "err"}:
            self.waiting_answer_since = None
            if line.kind == "err":
                self.counts["tx_err"] += 1
                self.get_logger().warning(f"LoRa board refused a packet: {line.text}")

    # ------------------------------------------------------------------ RX path
    def on_rx_line(self, msg: String) -> None:
        line = parse_line(msg.data)
        if line.kind != "rx" or line.data is None:
            return
        try:
            msg_type, packet, frame = from_message(line.data)
        except ValueError as exc:
            self.counts["rx_bad"] += 1
            self.get_logger().debug(f"ignored packet: {exc}")
            return
        self.counts["rx"] += 1
        now = time.time()
        self.link.rssi(line.rssi)
        if msg_type != MSG_ADVERT:
            return   # WRITE / RESOLVE are one-hop requests for beacons, not for us
        heartbeat = decode_heartbeat(packet)
        if heartbeat is not None:
            self.on_heartbeat(heartbeat, now)
            return
        if is_reserved(packet.beacon_id):
            telemetry = decode_telemetry(packet)
            if telemetry is not None and self.role == "gateway":
                self.counts["telemetry"] += 1
                self.gateway_telemetry(telemetry, line.rssi, now)
            return
        self.counts["adverts"] += 1
        if self.role == "writer":
            job = self.jobs.on_advert(packet, now)
            if job is not None:
                self._job_finished(job)
        elif self.role == "executor":
            self.live_pub.publish(ByteMultiArray(data=frame))
        elif self.role == "gateway":
            self.rf_pub.publish(ByteMultiArray(data=frame))
            quality = max(0.0, min(1.0, (line.rssi + 120.0) / 90.0))
            self.metric_pub.publish(Float32MultiArray(data=[float(packet.beacon_id), 0.0, quality,
                                                            float(line.rssi), 1.0, 0.0]))
            self.beacon_heard[packet.beacon_id] = {"rssi": line.rssi, "snr": line.snr, "at": now}

    # ------------------------------------------------------------------ robots (writer/executor)
    def on_status(self, msg: RobotStatus) -> None:
        self.last_status = msg
        self.last_status_rx = time.time()
        if msg.state != self.last_state_sent or msg.state == "FAILED":
            self.telemetry_tick(force=True)   # FAILED: repeated every min gap for the dying gasp

    def telemetry_tick(self, force: bool = False) -> None:
        msg = self.last_status
        if msg is None:
            return
        now = time.time()
        if now - getattr(self, "last_status_rx", 0.0) > 3.0:
            return   # the robot node went quiet (e.g. after its FAILED dying gasp): radio silence
        gap = now - self.last_tel_sent
        if gap < float(self.get_parameter("telemetry_min_gap_s").value):
            return
        if not force and gap < float(self.get_parameter("telemetry_period_s").value):
            return
        self.seq += 1
        frame = encode_telemetry(RobotTelemetry(
            robot_id=self.robot, state=msg.state, x_m=msg.pose.pose.position.x, y_m=msg.pose.pose.position.y,
            battery_percent=float(msg.battery_percent), at_entrance=bool(msg.at_entrance),
            return_failed=bool(msg.return_failed), timestamp_sec=int(now), sequence=self.seq,
            contact_beacon_id=int(getattr(self, "contact_beacon_id", 0))))
        self.send(to_message(MSG_ADVERT, frame), f"telemetry {msg.state}", priority=1)
        self.last_tel_sent = now
        self.last_state_sent = msg.state

    def on_heartbeat(self, hb: Heartbeat, now: float) -> None:
        self.link.heartbeat(hb.sequence, now)
        if self.role not in {"writer", "executor"}:
            return
        if hb.estop != self.heard_estop:
            self.heard_estop = hb.estop
            self.estop_pub.publish(String(data=json.dumps(
                {"engaged": hb.estop, "robots": [self.robot], "request_id": f"lora-{hb.sequence}",
                 "source": SOURCE_TAG}, separators=(",", ":"))))
            self.get_logger().warning(f"gateway heartbeat: E-STOP {'ENGAGED' if hb.estop else 'released'}")
        if self.role == "writer" and hb.recall_writer and not self.heard_recall:
            self.heard_recall = True
            self.return_pub.publish(Bool(data=True))
            self.get_logger().warning("gateway heartbeat: operator recall -> returning home")

    # ------------------------------------------------------------------ Writer only
    def writer_tick(self) -> None:
        value = self.link.value(time.time())
        if value is not None:
            self.link_pub.publish(Float32(data=float(value)))
        now = time.time()
        for drop_id, drop in list(self.pending_drops.items()):
            if now - drop["sent_at"] > float(self.get_parameter("drop_answer_timeout_s").value):
                del self.pending_drops[drop_id]
                self._after_drop(drop, ok=False, reason="dispenser did not answer")

    def on_beacon_job(self, msg: String) -> None:
        try:
            job = json.loads(msg.data)
            frame = bytes.fromhex(job["frame"])
            packet = decode(frame)
        except (ValueError, KeyError, TypeError) as exc:
            self.get_logger().error(f"bad beacon job: {exc}")
            return
        if job.get("action") == "drop":
            drop_id = f"B{packet.beacon_id:03d}"
            self.pending_drops[drop_id] = {"frame": frame, "packet": packet, "sent_at": time.time(), "id": drop_id}
            self.serial_tx.publish(String(data=f"DROP {drop_id}"))
            self.get_logger().info(f"dispenser: DROP {drop_id}")
        else:  # rewrite an existing beacon (event written into a navigation beacon)
            self.jobs.start("write", frame, time.time(), float(self.get_parameter("write_timeout_s").value))
            self.get_logger().info(f"rewriting B{packet.beacon_id:03d} over LoRa")

    def on_payload(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(data, dict) or data.get("type") != "drop_result":
            return
        drop = self.pending_drops.pop(str(data.get("id")), None)
        if drop is None:
            return
        self._after_drop(drop, ok=bool(data.get("ok")), reason=str(data.get("reason", "")),
                         left=data.get("left"))

    def _after_drop(self, drop: dict, ok: bool, reason: str = "", left=None) -> None:
        timeout = float(self.get_parameter("write_timeout_s" if ok else "manual_place_timeout_s").value)
        self.jobs.start("write", drop["frame"], time.time(), timeout)
        packet = drop["packet"]
        result = {"beacon_id": packet.beacon_id, "stage": "dropped" if ok else "manual_placement",
                  "reason": reason, "left": left, "x": round(packet.x_m, 2), "y": round(packet.y_m, 2)}
        self.drop_result_pub.publish(String(data=json.dumps(result)))
        if ok:
            self.get_logger().info(f"B{packet.beacon_id:03d} released ({left} left); writing its memory")
        else:
            self.get_logger().error(
                f"Dispenser failed for B{packet.beacon_id:03d} ({reason}). FALLBACK: an operator places a blank "
                f"beacon at map ({packet.x_m:.2f}, {packet.y_m:.2f}); the WRITE is repeated for {timeout:.0f} s")

    def _job_finished(self, job) -> None:
        ok = job.result == "confirmed"
        (self.get_logger().info if ok else self.get_logger().error)(
            f"B{job.beacon_id:03d} {job.kind} {job.result} after {job.attempts} transmission(s)")
        if self.role == "writer":
            self.drop_result_pub.publish(String(data=json.dumps(
                {"beacon_id": job.beacon_id, "stage": "confirmed" if ok else "unconfirmed",
                 "attempts": job.attempts})))

    def on_map(self, msg: OccupancyGrid) -> None:
        """Republish the Writer's SLAM map toward the gateway (delivered only over Wi-Fi)."""
        now = time.time()
        if now - self.last_map_sent >= float(self.get_parameter("map_uplink_period_s").value):
            self.last_map_sent = now
            self.map_pub.publish(msg)

    # ------------------------------------------------------------------ Executor only
    def on_write_back(self, msg: ByteMultiArray) -> None:
        frame = _bytes(msg.data)
        try:
            packet = decode(frame)
        except ValueError as exc:
            self.get_logger().error(f"write-back not sent: {exc}")
            return
        kind = "RESOLVE" if packet.flags & FLAG_RESOLVED else "SUSPECT" if packet.confidence <= 0 else "RESOLVE?"
        self.send(to_message(MSG_RESOLVE, frame), f"{kind} B{packet.beacon_id:03d}", priority=0)

    # ------------------------------------------------------------------ Gateway only
    def gateway_telemetry(self, t: RobotTelemetry, rssi: float, now: float) -> None:
        heard = self.robot_heard.get(t.robot_id)
        if heard is not None and heard.get("seq") == t.sequence:
            return   # same telemetry relayed by another beacon
        self.robot_heard[t.robot_id] = {"seq": t.sequence, "at": now, "rssi": rssi}
        msg = RobotStatus()
        msg.robot_id = t.robot_id
        msg.state = t.state
        msg.heartbeat.sec = int(t.timestamp_sec)
        msg.pose.header.frame_id = "map"
        msg.pose.header.stamp = msg.heartbeat
        msg.pose.pose.position.x, msg.pose.pose.position.y = t.x_m, t.y_m
        msg.pose.pose.orientation.w = 1.0
        msg.detail = f"via LoRa (RSSI {rssi:.0f} dBm)" + (f"; target B{t.target_beacon_id:03d}"
                                                          if t.target_beacon_id else "")
        msg.battery_percent = float(t.battery_percent)
        msg.at_entrance = t.at_entrance
        msg.return_failed = t.return_failed
        self.robot_pub.publish(msg)
        if t.contact_beacon_id and not is_reserved(t.contact_beacon_id):
            self.confirm_pub.publish(UInt16(data=int(t.contact_beacon_id)))   # Executor heard this beacon

    def on_gateway_estop(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except (TypeError, ValueError):
            return
        if not isinstance(data, dict) or data.get("source") == SOURCE_TAG:
            return   # a robot bridge's local echo, not the gateway's decision
        engaged = bool(data.get("engaged"))
        if engaged != self.gateway_estop:
            self.gateway_estop = engaged
            self.send_heartbeat()   # tell the robots inside at once, not at the next period

    def on_recall(self, msg: Bool) -> None:
        self.gateway_recall = bool(msg.data)
        if self.gateway_recall:
            self.send_heartbeat()

    def send_heartbeat(self) -> None:
        self.seq += 1
        frame = encode_heartbeat(Heartbeat(self.seq, int(time.time()), self.gateway_estop, self.gateway_recall))
        self.send(to_message(MSG_ADVERT, frame), "heartbeat", priority=0 if self.gateway_estop else 1)

    def publish_topology(self) -> None:
        now = time.time()
        silent = float(self.get_parameter("robot_silent_after_s").value)
        topology = {
            "source": "lora",
            "robots": {rid: {"connected": now - h["at"] <= silent, "rssi": h["rssi"],
                             "age_s": round(now - h["at"], 1)} for rid, h in self.robot_heard.items()},
            "routes": {str(bid): {"path": [bid, "gateway"], "hops": None,
                                  "p": round(max(0.0, min(1.0, (h["rssi"] + 120.0) / 90.0)), 2)}
                       for bid, h in self.beacon_heard.items() if now - h["at"] <= 60.0},
        }
        self.topology_pub.publish(String(data=json.dumps(topology)))


def main() -> None:
    rclpy.init()
    node = LoraBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
