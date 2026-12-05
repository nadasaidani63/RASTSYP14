"""Publish a private entrance wall for the Writer's native Nav2 costmaps."""
import copy
import math

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from .entrance import arena_box, boundary_mask


class EntranceBoundary(Node):
    def __init__(self):
        super().__init__("entrance_boundary", namespace="/writer")
        self.declare_parameter("entrance_x", -1.0)
        # Optional arena floor box (map frame); NaN = no box (simulation).
        for name in ("arena_min_x", "arena_max_x", "arena_min_y", "arena_max_y"):
            self.declare_parameter(name, math.nan)
        self.box = arena_box(*(float(self.get_parameter(n).value)
                               for n in ("arena_min_x", "arena_max_x", "arena_min_y", "arena_max_y")))
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.mask_pub = self.create_publisher(OccupancyGrid, "/writer/entrance_mask", qos)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, qos)

    def on_map(self, msg):
        q = msg.info.origin.orientation
        # Nav2 StaticLayer requires a grid aligned with its header frame.
        if msg.header.frame_id != "map" or any(abs(v) > 1e-6 for v in (q.x, q.y, q.z)):
            raise ValueError("Writer entrance mask requires a map-aligned SLAM grid")
        mask = OccupancyGrid()
        mask.header = copy.deepcopy(msg.header)
        mask.info = copy.deepcopy(msg.info)
        mask.data = boundary_mask(msg.info.width, msg.info.height, msg.info.resolution,
                                  msg.info.origin.position.x, msg.info.origin.position.y,
                                  float(self.get_parameter("entrance_x").value), self.box)
        self.mask_pub.publish(mask)


def main():
    rclpy.init()
    node = EntranceBoundary()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
