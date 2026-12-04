"""Writer event sensing on real hardware: replaces living_map_events (the simulated zones).

Inputs
  /writer/payload/events  String JSON   robot ESP32: {"type":"gas"|"fire"|"env"|...} (fire: "source" heat or flame)
  /writer/victims         String JSON   victim_camera: {"bearing_rad", "range_guess_m", "confidence", ...}
  /writer/scan            LaserScan     to range the camera bearing / the flame direction / blockages
  /writer/cmd_vel         Twist         blocked-path rule needs "told to advance"
  TF map -> writer/base_link
Output
  /writer/detected_event  DetectedEvent  (same message the beacon policy consumes in simulation)

Each type has a cooldown, and the beacon manager also suppresses duplicates within 0.75 m.
Gas is gated by the MQ2 warm-up (the ESP32 sends no gas line before its baseline exists).
"""
from __future__ import annotations

import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from living_map_interfaces.msg import DetectedEvent

from .events import (BLOCKED_PATH, EVENT_NAMES, FIRE, GAS_HAZARD, VICTIM, BlockedPathDetector, Cooldown,
                     point_ahead, scan_range_at)


class EventFusion(Node):
    def __init__(self) -> None:
        super().__init__("event_fusion")
        self.declare_parameter("robot_id", "writer")
        self.declare_parameter("cooldown_s", 10.0)
        self.declare_parameter("fire_max_range_m", 1.5)      # IR flame modules see ~1 m forward
        self.declare_parameter("fire_default_range_m", 0.8)
        self.declare_parameter("fire_heat_ahead_m", 0.2)     # fire found by temperature (DHT22): right in front
        self.declare_parameter("victim_max_range_m", 4.0)
        self.declare_parameter("victim_min_confidence", 0.5)
        self.declare_parameter("gas_ahead_m", 0.0)            # MQ2 on the body: the gas is here
        self.declare_parameter("blocked_detection", True)
        self.declare_parameter("blocked_range_m", 0.35)
        self.declare_parameter("blocked_hold_s", 3.0)
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.robot = str(p("robot_id"))
        self.severity = {VICTIM: 3, GAS_HAZARD: 4, BLOCKED_PATH: 2, FIRE: 5}
        self.cool = Cooldown(float(p("cooldown_s")))
        self.blocked = BlockedPathDetector(float(p("blocked_range_m")), float(p("blocked_hold_s")))
        self.scan: LaserScan | None = None
        self.v_cmd = 0.0
        self.counts = {k: 0 for k in EVENT_NAMES}
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        ns = f"/{self.robot}"
        self.pub = self.create_publisher(DetectedEvent, f"{ns}/detected_event", 10)
        self.create_subscription(String, f"{ns}/payload/events", self.on_payload, 20)
        self.create_subscription(String, f"{ns}/victims", self.on_victim, 10)
        self.create_subscription(LaserScan, f"{ns}/scan", self.on_scan, 5)
        self.create_subscription(Twist, f"{ns}/cmd_vel", lambda m: setattr(self, "v_cmd", float(m.linear.x)), 10)
        self.create_timer(0.2, self.check_blocked)

    # -- helpers -----------------------------------------------------------
    def pose(self):
        try:
            t = self.tf_buffer.lookup_transform("map", f"{self.robot}/base_link", Time())
        except TransformException:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def range_at(self, bearing: float):
        s = self.scan
        if s is None:
            return None
        return scan_range_at(list(s.ranges), s.angle_min, s.angle_increment, bearing)

    def emit(self, event_type: int, x: float, y: float, confidence: float, note: str) -> None:
        if not self.cool.ready(event_type, time.monotonic()):
            return
        self.counts[event_type] += 1
        msg = DetectedEvent()
        msg.event_id = f"{EVENT_NAMES[event_type][0]}{self.counts[event_type]:02d}"
        msg.event_type = event_type
        msg.pose.header.frame_id = "map"
        msg.pose.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
        msg.pose.pose.orientation.w = 1.0
        msg.severity = self.severity[event_type]
        msg.confidence = float(max(0.0, min(1.0, confidence)))
        msg.detected_at = msg.pose.header.stamp
        self.pub.publish(msg)
        self.get_logger().warning(f"{EVENT_NAMES[event_type]} {msg.event_id} at map ({x:.2f}, {y:.2f}): {note}")

    # -- inputs ------------------------------------------------------------
    def on_scan(self, msg: LaserScan) -> None:
        self.scan = msg

    def on_payload(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        kind = data.get("type") if isinstance(data, dict) else None
        if kind not in {"gas", "fire"}:
            return
        pose = self.pose()
        if pose is None:
            self.get_logger().warning(f"{kind} sensed but no map pose yet: event not placed")
            return
        x, y, yaw = pose
        if kind == "gas":
            ex, ey = point_ahead(x, y, yaw, float(self.get_parameter("gas_ahead_m").value))
            self.emit(GAS_HAZARD, ex, ey, 0.9, f"MQ2 {data.get('value')} (baseline {data.get('baseline')})")
        elif data.get("source") == "heat":
            # DHT22 temperature: the heat source is within ~20 cm of the robot.
            ex, ey = point_ahead(x, y, yaw, float(self.get_parameter("fire_heat_ahead_m").value))
            self.emit(FIRE, ex, ey, 0.7, f"heat {data.get('temp_c')} C (ambient {data.get('baseline')} C)")
        else:
            r = self.range_at(0.0)
            limit = float(self.get_parameter("fire_max_range_m").value)
            r = r if r is not None and r <= limit else float(self.get_parameter("fire_default_range_m").value)
            ex, ey = point_ahead(x, y, yaw, r)
            self.emit(FIRE, ex, ey, 0.85, f"IR flame sensor, {r:.2f} m ahead")

    def on_victim(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            bearing = float(data["bearing_rad"])
        except (ValueError, KeyError, TypeError):
            return
        confidence = float(data.get("confidence", 0.0))
        if confidence < float(self.get_parameter("victim_min_confidence").value):
            return
        pose = self.pose()
        if pose is None:
            return
        x, y, yaw = pose
        r = self.range_at(bearing)
        source = "LiDAR"
        if r is None or r > float(self.get_parameter("victim_max_range_m").value):
            r = float(data.get("range_guess_m", 1.5))
            source = "box size"
        ex, ey = point_ahead(x, y, yaw, r, bearing)
        self.emit(VICTIM, ex, ey, confidence,
                  f"camera bearing {math.degrees(bearing):.0f} deg, {r:.2f} m ({source}), {data.get('posture', '?')}")

    def check_blocked(self) -> None:
        if not bool(self.get_parameter("blocked_detection").value):
            return
        rng = self.blocked.update(time.monotonic(), self.range_at(0.0), self.v_cmd)
        if rng is None:
            return
        pose = self.pose()
        if pose is not None:
            ex, ey = point_ahead(pose[0], pose[1], pose[2], rng)
            self.emit(BLOCKED_PATH, ex, ey, 0.8, f"obstacle {rng:.2f} m ahead while advancing")


def main() -> None:
    rclpy.init()
    node = EventFusion()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
