"""Gateway at the building entrance (a Raspberry Pi or laptop with the LoRa USB dongle).

    export ROS_DOMAIN_ID=42            # inside side: same id as the robots
    ros2 launch living_map_bringup hw_gateway.launch.py command_post_host:=192.168.1.10

serial_hub (dongle) + lora_bridge (role gateway) feed the gateway node exactly
as the simulated radio does; gateway_uplink carries snapshots/commands to the command
post over TCP (store and forward).
"""
from __future__ import annotations

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from launch import LaunchDescription  # noqa: E402
from launch.actions import DeclareLaunchArgument  # noqa: E402
from launch.substitutions import LaunchConfiguration  # noqa: E402
from launch_ros.actions import Node  # noqa: E402

from hardware_common import config_path  # noqa: E402


def generate_launch_description() -> LaunchDescription:
    hw = config_path("hardware", "gateway.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("command_post_host", default_value="192.168.1.10"),
        DeclareLaunchArgument("dongle_port", default_value="/dev/ttyUSB0"),
        Node(package="living_map_hardware", executable="serial_hub", name="serial_hub", output="screen",
             parameters=[hw, {"port": LaunchConfiguration("dongle_port")}], respawn=True, respawn_delay=2.0),
        Node(package="living_map_lora", executable="lora_bridge", output="screen",
             parameters=[{"role": "gateway", "robot_id": "gateway"}]),
        Node(package="living_map_gateway", executable="gateway", output="screen",
             parameters=[config_path("serial.yaml"),
                         {"use_sim_time": False, "serial_enabled": False,   # the dongle belongs to serial_hub
                          "gps_anchor": config_path("hardware", "gps_anchor.yaml"), "fleet": ["executor"]}]),
        Node(package="living_map_uplink", executable="gateway_uplink", name="gateway_uplink", output="screen",
             parameters=[hw, {"host": LaunchConfiguration("command_post_host")}]),
    ])
