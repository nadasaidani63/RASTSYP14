"""Command post laptop (outside, far from the mine).

    export ROS_DOMAIN_ID=43            # its OWN domain: only the TCP uplink joins the two sides
    ros2 launch living_map_bringup hw_command_post.launch.py
    # dashboard: http://localhost:8081 (same as the simulation)

No event file: on real hardware events come from the Writer's sensors, never from a script.
"""
from __future__ import annotations

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from launch import LaunchDescription  # noqa: E402
from launch_ros.actions import Node  # noqa: E402

from hardware_common import config_path  # noqa: E402


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        Node(package="living_map_uplink", executable="command_post_uplink", name="command_post_uplink",
             output="screen", parameters=[config_path("hardware", "gateway.yaml")]),
        Node(package="living_map_command_post", executable="command_post", output="screen",
             parameters=[{"events_file": "", "fleet_config": config_path("fleet.yaml")}]),
    ])
