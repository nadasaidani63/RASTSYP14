from __future__ import annotations

import json
import os
import threading
import queue
import subprocess
import sys
import time
import uuid
from pathlib import Path

import yaml

from .demo import DemoController, select_target
from .watchdog import RobotWatchdog, LOST

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import SetBool

from .state import CommandPostState
from .scenario import prepare_scenario, scenario_layout


class CommandPost(Node):
    """Independent browser/API process beyond the simulated long-distance link."""

    def __init__(self) -> None:
        super().__init__("command_post", namespace="/living_map")
        self.state = CommandPostState()
        self.watchdog = RobotWatchdog(timeout_s=15.0)
        for robot_id in ("writer", "executor", "firebot"):
            self.watchdog.register(robot_id)
        self.mission_pub = self.create_publisher(String, "link/command_post_tx", 20)
        # E-STOP fast path: zero velocity on each
        # robot's own cmd_vel. In the physical setup this is the entrance Wi-Fi (Handshake 2).
        # It is paired with the latched /robot_estop broadcast sent through the gateway, which
        # makes robots cancel their Nav2 goals; zero Twist alone would be overridden by Nav2.
        self.robot_ids = ("writer", "executor", "firebot")
        self.cmd_vel_pubs = {rid: self.create_publisher(Twist, f"/{rid}/cmd_vel", 10) for rid in self.robot_ids}
        self.create_timer(0.05, self.stream_zero_velocity)
        self.create_subscription(String, "command_post/link_rx", self.on_snapshot, 50)
        self.outbox = queue.SimpleQueue()
        self.pending_missions: dict[str, dict] = {}
        self.sent_mission_ids: set[str] = set()
        self.declare_parameter("events_file", "")
        self.declare_parameter("fleet_config", "")
        # Gas hazards the autonomous demo waits for; -1 = count them in events_file.
        self.declare_parameter("min_gas_hazards", -1)
        events_file = Path(str(self.get_parameter("events_file").value))
        gas_count = 1
        if int(self.get_parameter("min_gas_hazards").value) >= 0:
            gas_count = int(self.get_parameter("min_gas_hazards").value)
        elif events_file.is_file():
            events = yaml.safe_load(events_file.read_text())["events"]
            gas_count = sum(event["type"] == "GAS_HAZARD" for event in events)
        fleet_config = {}
        fleet_path = Path(str(self.get_parameter("fleet_config").value))
        if fleet_path.is_file():
            fleet_config = yaml.safe_load(fleet_path.read_text()) or {}
        fleet = fleet_config.get("fleet")
        mission_types = fleet_config.get("mission_types")
        self.demo = DemoController(self.state, self.outbox.put, os.environ.get("LIVING_MAP_DEMO_MODE", "guided"),
                                   speed=os.environ.get("LIVING_MAP_SPEED", "normal"),
                                   min_gas_hazards=gas_count, fleet=fleet,
                                   mission_types=mission_types)
        # Simulation harness only: the outage switch of the simulated satellite link.
        self.link_client = self.create_client(SetBool, "link/set_enabled")
        self.link_restore_at: float | None = None
        self.create_timer(0.2, self.tick)
        self.restarting = False
        self.start_http()

    def set_link(self, up: bool, restore_after_s: float | None = None) -> bool:
        if not self.link_client.service_is_ready():
            return False
        self.link_client.call_async(SetBool.Request(data=bool(up)))
        self.link_restore_at = None if up or not restore_after_s else time.monotonic() + float(restore_after_s)
        self.demo.note("Harness: satellite link restored" if up else
                       f"Harness: satellite link cut{f' for {restore_after_s:.0f} s' if restore_after_s else ''}")
        return True

    def tick(self):
        if self.link_restore_at is not None and time.monotonic() >= self.link_restore_at:
            self.set_link(True)
        self._apply_watchdog_state()
        self.demo.tick()
        if self.demo.estop:
            self.pending_missions.clear()  # never re-send a brief behind a latched stop
        now = time.monotonic()
        for request_id, pending in list(self.pending_missions.items()):
            if now < pending["next_try"]:
                continue
            if pending["attempts"] >= 5:
                self.pending_missions.pop(request_id, None)
                continue
            pending["attempts"] += 1
            pending["next_try"] = now + 8.0
            self.outbox.put(pending["payload"])
        while True:
            try:
                payload = self.outbox.get_nowait()
            except queue.Empty:
                break
            self.mission_pub.publish(String(data=json.dumps(payload, separators=(",", ":"))))

    def request_restart(self, mode, speed="normal", events=None):
        """Apply optional event positions and start the local simulation replay."""
        root = Path(os.environ.get("LIVING_MAP_ROOT", ""))
        helper = root / "tools" / "restart_demo.py"
        if self.restarting or not helper.is_file():
            return False
        if events is not None:
            prepare_scenario(root, events)
        self.restarting = True
        log = (root / "runtime" / "restart.log").open("a")
        subprocess.Popen([sys.executable, str(helper), mode, speed], cwd=root,
                         stdin=subprocess.DEVNULL, stdout=log, stderr=log,
                         start_new_session=True)
        log.close()
        return True

    def on_snapshot(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
            if self.state.replace(payload):
                for robot_id, robot in payload.get("robots", {}).items():
                    if robot.get("comms") == "LIVE":
                        self.watchdog.report(robot_id)
                self._apply_watchdog_state()
        except (TypeError, ValueError) as exc:
            self.get_logger().warning(f"Rejected malformed gateway snapshot: {exc}")

    def _apply_watchdog_state(self) -> None:
        statuses = self.watchdog.check()
        with self.state._lock:
            robots = self.state._snapshot.get("robots", {})
            for robot_id, health in statuses.items():
                if robot_id in robots and health == LOST:
                    robots[robot_id]["comms"] = "COMMUNICATION_LOST"

    def direct_stop(self) -> float:
        """Publish zero velocity to every robot at once; returns the time taken in ms."""
        start = time.perf_counter()
        zero = Twist()
        for publisher in self.cmd_vel_pubs.values():
            publisher.publish(zero)
        return (time.perf_counter() - start) * 1000.0

    def stream_zero_velocity(self) -> None:
        """While the stop is latched, keep sending zero to robots not yet reporting E_STOPPED.

        A robot that heard /robot_estop has cancelled its goals and holds itself;
        one that did not (out of radio reach) still gets zero velocity at 20 Hz on
        this direct path for as long as the operator keeps the stop engaged.
        """
        if not self.demo.estop:
            return
        with self.state._lock:
            robots = self.state._snapshot.get("robots", {})
            pending = [rid for rid in self.robot_ids
                       if (robots.get(rid) or {}).get("state") not in {"E_STOPPED", "FAILED"}]
        zero = Twist()
        for rid in pending:
            self.cmd_vel_pubs[rid].publish(zero)

    def request_mission(self, payload: dict) -> bool:
        """Send a WHO/WHAT mission through the uplink; the gateway validates it."""
        payload = dict(payload)
        payload.setdefault("request_id", uuid.uuid4().hex)
        request_id = payload["request_id"]
        if request_id in self.sent_mission_ids:
            return True
        if not payload.get("target_beacon_id"):
            target = select_target(self.state.snapshot(), int(payload.get("target_type", 1)),
                                   int(payload.get("mission_id", 1)))
            if target is None:
                raise ValueError("No live memory of the requested type to target")
            payload["target_beacon_id"] = int(target["beacon_id"])
        payload.pop("target_type", None)
        self.outbox.put(payload)
        self.sent_mission_ids.add(request_id)
        self.pending_missions[request_id] = {"payload": payload, "attempts": 1,
                                              "next_try": time.monotonic() + 8.0}
        self.state.mark_mission_sent(int(payload.get("mission_id", 1)))
        return True

    def start_http(self) -> None:
        import uvicorn
        from .web import create_app
        host = os.environ.get("LIVING_MAP_COMMAND_POST_HOST", "127.0.0.1")
        port = int(os.environ.get("LIVING_MAP_COMMAND_POST_PORT", "8081"))
        app = create_app(self.state, self.request_mission, self.demo, self.request_restart,
                         lambda: scenario_layout(Path(os.environ.get("LIVING_MAP_ROOT", ""))),
                         self.set_link, direct_stop=self.direct_stop)
        thread = threading.Thread(
            target=lambda: uvicorn.run(app, host=host, port=port, log_level="warning"),
            daemon=True,
            name="living_map_command_post_http",
        )
        thread.start()
        self.get_logger().info(f"Command Post available on http://localhost:{port}")


def main() -> None:
    rclpy.init()
    node = CommandPost()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
