"""Real Executor robot (run ON the Executor's Raspberry Pi 4 Model B, Ubuntu Server 24.04 64-bit).

    export ROS_DOMAIN_ID=42
    ros2 launch living_map_bringup hw_executor.launch.py [start_x:=.. start_y:=.. start_yaw:=..]

Put the Executor at executor_start of config/arena/arena.yaml (home room, beside the Writer,
facing north): the default start pose is computed from it.

The Executor has no SLAM: it localizes with AMCL in the Writer's map, which it receives
over the entrance Wi-Fi as /executor/inherited_map (latched by the executor node when the
gateway briefing arrives). start_x/y/yaw = where it waits, in the Writer's map frame
(the Writer's start pose is the origin). Live beacon memory comes over LoRa (lora_bridge).
"""
from __future__ import annotations

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from launch import LaunchDescription  # noqa: E402
from launch.actions import DeclareLaunchArgument, OpaqueFunction  # noqa: E402
from launch.substitutions import LaunchConfiguration  # noqa: E402
from launch_ros.actions import Node  # noqa: E402

from hardware_common import config_path, executor_start, nav2_params, nav_nodes, platform, robot_hardware_nodes  # noqa: E402


def amcl_nodes(context) -> list[Node]:
    pose = {k: float(LaunchConfiguration(k).perform(context)) for k in ("start_x", "start_y", "start_yaw")}
    return [
        Node(package="nav2_amcl", executable="amcl", name="amcl", namespace="executor", output="screen",
             parameters=[{
                 "use_sim_time": False,
                 "base_frame_id": "executor/base_link",
                 "odom_frame_id": "executor/odom",
                 "global_frame_id": "map",
                 "scan_topic": "/executor/scan",
                 "map_topic": "/executor/inherited_map",
                 "robot_model_type": "nav2_amcl::DifferentialMotionModel",
                 "tf_broadcast": True,
                 "transform_tolerance": 0.5,
                 # ToF scanner: 72 points per sweep, about 2 m range, about one sweep per second.
                 "laser_max_range": float(platform()["executor_scanner"]["max_range_m"]),
                 "max_beams": int(platform()["executor_scanner"]["beams"]),
                 "min_particles": 300,
                 "max_particles": 1500,
                 # Encoders + gyro: the base slips a little, so slightly less trust than ideal wheels.
                 # Without calibrated encoders (dead reckoning) raise these to 0.4.
                 "alpha1": 0.25, "alpha2": 0.25, "alpha3": 0.25, "alpha4": 0.25,
                 "update_min_d": 0.05,
                 "update_min_a": 0.1,
                 "set_initial_pose": True,
                 "initial_pose": {"x": pose["start_x"], "y": pose["start_y"], "z": 0.0, "yaw": pose["start_yaw"]},
             }]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", namespace="executor",
             name="lifecycle_manager_localization", output="screen",
             parameters=[{"use_sim_time": False, "autostart": True, "node_names": ["amcl"], "bond_timeout": 8.0}]),
    ]


def generate_launch_description() -> LaunchDescription:
    hw = config_path("hardware", "executor.yaml")
    nav = nav2_params("executor")
    mission = dict(platform()["executor"])
    start = executor_start()
    return LaunchDescription([
        DeclareLaunchArgument("start_x", default_value=str(start["start_x"])),
        DeclareLaunchArgument("start_y", default_value=str(start["start_y"])),
        DeclareLaunchArgument("start_yaw", default_value=str(start["start_yaw"])),
        *robot_hardware_nodes("executor", hw),
        OpaqueFunction(function=amcl_nodes),
        *nav_nodes("executor", nav),
        Node(package="living_map_executor", executable="executor", output="screen",
             parameters=[{"use_sim_time": False, "return_home_after_mission": True,
                          "battery_topic": "/executor/battery", "suspect_scan_topic": "/executor/scan",
                          **mission}]),
        Node(package="living_map_lora", executable="lora_bridge", output="screen",
             parameters=[{"role": "executor", "robot_id": "executor"}]),
    ])
