"""Real Writer robot (run ON the Writer's Raspberry Pi 4).

    export ROS_DOMAIN_ID=42            # same id on Writer, Executor and gateway (mine side)
    ros2 launch living_map_bringup hw_writer.launch.py [camera:=false] [auto_explore:=false]

Replaces Gazebo, the simulated event zones, the simulated radio and scan_frames with:
serial_hub (ESP32: LD06 LiDAR, ultrasonic, gas/heat, LoRa), base_driver (2 motors),
event_fusion + victim_camera (Pi Camera + YOLO on this Pi; camera:=false skips it), lora_bridge (role writer). SLAM Toolbox, Nav2, the
Writer brain, frontier explorer and beacon manager are the same nodes as in simulation.
"""
from __future__ import annotations

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from ament_index_python.packages import get_package_share_directory  # noqa: E402
from launch import LaunchDescription  # noqa: E402
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription  # noqa: E402
from launch.conditions import IfCondition  # noqa: E402
from launch.launch_description_sources import PythonLaunchDescriptionSource  # noqa: E402
from launch.substitutions import LaunchConfiguration  # noqa: E402
from launch_ros.actions import Node  # noqa: E402

from hardware_common import RUNTIME, config_path, nav2_params, nav_nodes, platform, robot_hardware_nodes, slam_params  # noqa: E402


def generate_launch_description() -> LaunchDescription:
    hw = config_path("hardware", "writer.yaml")
    nav = nav2_params("writer")
    beacons = dict(platform()["beacons"])
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("slam_toolbox"),
                                                   "launch", "online_async_launch.py")),
        launch_arguments={"use_sim_time": "false", "autostart": "true", "use_lifecycle_manager": "false",
                          "slam_params_file": slam_params()}.items())
    return LaunchDescription([
        DeclareLaunchArgument("camera", default_value="true", description="Run the YOLO victim camera"),
        DeclareLaunchArgument("auto_explore", default_value="false",
                              description="Start exploring without the dashboard Start button"),
        *robot_hardware_nodes("writer", hw),
        slam,
        *nav_nodes("writer", nav),
        Node(package="living_map_writer", executable="writer", output="screen",
             parameters=[{"use_sim_time": False, "auto_explore": LaunchConfiguration("auto_explore"),
                          "battery_topic": "/writer/battery"}]),
        Node(package="living_map_writer", executable="entrance_boundary", parameters=[nav], output="screen"),
        Node(package="living_map_writer", executable="frontier_explorer", parameters=[nav], output="screen"),
        Node(package="living_map_hardware", executable="event_fusion", name="event_fusion",
             parameters=[hw], output="screen"),
        Node(package="living_map_hardware", executable="victim_camera", name="victim_camera",
             parameters=[hw], output="screen", condition=IfCondition(LaunchConfiguration("camera"))),
        Node(package="living_map_beacons", executable="beacon_manager", output="screen",
             parameters=[{"use_sim_time": False, "hardware_mode": True,
                          "store_path": os.path.join(RUNTIME, "beacons.json"), **beacons}]),
        Node(package="living_map_lora", executable="lora_bridge", output="screen",
             parameters=[{"role": "writer", "robot_id": "writer"}]),
    ])
