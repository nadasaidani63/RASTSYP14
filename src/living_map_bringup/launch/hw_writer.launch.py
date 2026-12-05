"""Real Writer robot (run ON the Writer's Raspberry Pi 4).

    export ROS_DOMAIN_ID=42            # same id on Writer, Executor and gateway (inside side)
    ros2 launch living_map_bringup hw_writer.launch.py [camera:=false] [auto_explore:=false] [arena_events:=true] [guided:=true]

guided:=true (default) replaces frontier exploration with the arena video route (config/arena/arena.yaml,
video_route), driven on odometry while SLAM maps: the most repeatable run for a jury.

Put the Writer at writer_start of config/arena/arena.yaml (home room, facing north) before
launching: its start pose is the map origin. The arena gives the Writer its entrance line and
a floor box it stays inside, and (arena_events:=true) reports the arena's victims, fire and
blocked path when it comes near them, since no camera is fitted and the demo fire is not hot.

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
from launch.conditions import IfCondition, UnlessCondition  # noqa: E402
from launch.launch_description_sources import PythonLaunchDescriptionSource  # noqa: E402
from launch.substitutions import LaunchConfiguration  # noqa: E402
from launch_ros.actions import Node  # noqa: E402

from hardware_common import (RUNTIME, arena_events_file, beacon_params, config_path, nav2_params,  # noqa: E402
                             nav_nodes, platform, robot_hardware_nodes, route_params, slam_params)


def generate_launch_description() -> LaunchDescription:
    hw = config_path("hardware", "writer.yaml")
    nav = nav2_params("writer")
    beacons = beacon_params()
    events = arena_events_file()
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("slam_toolbox"),
                                                   "launch", "online_async_launch.py")),
        launch_arguments={"use_sim_time": "false", "autostart": "true", "use_lifecycle_manager": "false",
                          "slam_params_file": slam_params()}.items())
    return LaunchDescription([
        DeclareLaunchArgument("camera", default_value="true", description="Run the YOLO victim camera"),
        DeclareLaunchArgument("auto_explore", default_value="false",
                              description="Start exploring without the dashboard Start button"),
        DeclareLaunchArgument("guided", default_value="true",
                              description="Drive the arena video route instead of frontier exploration"),
        DeclareLaunchArgument("arena_events", default_value="true" if events else "false",
                              description="Report the arena's victims, fire and blocked path (config/arena/arena.yaml)"),
        *robot_hardware_nodes("writer", hw),
        slam,
        *nav_nodes("writer", nav),
        Node(package="living_map_writer", executable="writer", output="screen",
             parameters=[{"use_sim_time": False, "auto_explore": LaunchConfiguration("auto_explore"),
                          "battery_topic": "/writer/battery"}]),
        Node(package="living_map_writer", executable="entrance_boundary", parameters=[nav], output="screen"),
        Node(package="living_map_writer", executable="frontier_explorer", parameters=[nav], output="screen",
             condition=UnlessCondition(LaunchConfiguration("guided"))),
        Node(package="living_map_writer", executable="demo_fallback", output="screen",
             parameters=[{"use_sim_time": False, "max_linear_vel": float(platform()["speeds"]["writer_linear_mps"]),
                          "max_angular_vel": float(platform()["speeds"]["angular_radps"]),
                          "reach_tolerance_m": 0.06, "min_linear_vel": 0.08, **route_params("real")}],
             condition=IfCondition(LaunchConfiguration("guided"))),
        Node(package="living_map_hardware", executable="event_fusion", name="event_fusion",
             parameters=[hw], output="screen"),
        Node(package="living_map_hardware", executable="victim_camera", name="victim_camera",
             parameters=[hw], output="screen", condition=IfCondition(LaunchConfiguration("camera"))),
        *([Node(package="living_map_events", executable="event_sensor", output="screen",
                parameters=[{"use_sim_time": False, "events_file": events}],
                condition=IfCondition(LaunchConfiguration("arena_events")))] if events else []),
        Node(package="living_map_beacons", executable="beacon_manager", output="screen",
             parameters=[{"use_sim_time": False, "hardware_mode": True,
                          "store_path": os.path.join(RUNTIME, "beacons.json"), **beacons}]),
        Node(package="living_map_lora", executable="lora_bridge", output="screen",
             parameters=[{"role": "writer", "robot_id": "writer"}]),
    ])
