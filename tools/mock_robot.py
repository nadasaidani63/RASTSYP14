#!/usr/bin/env python3
"""Small ROS 2 robot double for command-post integration testing."""
from __future__ import annotations

import argparse

import rclpy
from rclpy.node import Node

from living_map_interfaces.msg import MissionBrief, RobotStatus


class MockRobot(Node):
    def __init__(self, robot_id: str, work_ticks: int = 30):
        super().__init__(f"mock_{robot_id}", namespace="/living_map")
        self.robot_id = robot_id
        self.work_ticks = work_ticks
        self.ticks = 0
        self.active = False
        self.brief = None
        self.pub = self.create_publisher(RobotStatus, f"inside/{robot_id}_status", 10)
        self.create_subscription(MissionBrief, "inside/mission_brief", self.on_brief, 10)
        self.create_timer(0.1, self.tick)

    def on_brief(self, msg: MissionBrief) -> None:
        if msg.robot_id != self.robot_id:
            return
        self.brief = msg
        self.ticks = 0
        self.active = True

    def tick(self) -> None:
        if self.active:
            self.ticks += 1
            if self.ticks >= self.work_ticks:
                self.active = False
        status = RobotStatus()
        status.robot_id = self.robot_id
        status.state = "NAVIGATING" if self.active else ("MISSION_COMPLETE" if self.brief else "READY")
        status.detail = "mock robot: RESOLVED" if self.brief and not self.active else "mock robot"
        status.heartbeat = self.get_clock().now().to_msg()
        status.at_entrance = not self.active
        status.return_failed = False
        status.battery_percent = 100.0
        status.pose.header.frame_id = "map"
        status.pose.header.stamp = status.heartbeat
        status.pose.pose.orientation.w = 1.0
        self.pub.publish(status)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--robot-id", default="executor")
    parser.add_argument("--work-ticks", type=int, default=30)
    args = parser.parse_args()
    rclpy.init()
    node = MockRobot(args.robot_id, args.work_ticks)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
