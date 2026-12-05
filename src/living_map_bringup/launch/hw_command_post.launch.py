"""Command post laptop (outside, away from the building).

    export ROS_DOMAIN_ID=43            # its OWN domain: only the TCP uplink joins the two sides
    ros2 launch living_map_bringup hw_command_post.launch.py
    # dashboard: http://localhost:8081 (same as the simulation)

No event file: on real hardware events come from the Writer (sensors and arena markers).
The dashboard draws the 3 m arena (LIVING_MAP_SITE=real); the fleet is the Executor alone.
"""
from __future__ import annotations

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from launch import LaunchDescription  # noqa: E402
from launch.actions import SetEnvironmentVariable  # noqa: E402
from launch_ros.actions import Node  # noqa: E402

from hardware_common import arena, config_path  # noqa: E402


def generate_launch_description() -> LaunchDescription:
    site = arena()
    gas = sum(e["type"] == "GAS_HAZARD" for e in site["events"]) if site else -1
    return LaunchDescription([
        SetEnvironmentVariable("LIVING_MAP_SITE", "real"),
        Node(package="living_map_uplink", executable="command_post_uplink", name="command_post_uplink",
             output="screen", parameters=[config_path("hardware", "gateway.yaml")]),
        Node(package="living_map_command_post", executable="command_post", output="screen",
             parameters=[{"events_file": "", "fleet_config": config_path("hardware", "fleet.yaml"),
                          "min_gas_hazards": gas}]),
    ])
