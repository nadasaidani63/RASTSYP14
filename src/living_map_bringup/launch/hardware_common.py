"""Shared pieces of the real-robot launch files (hw_*.launch.py).

The simulation Nav2 / SLAM files describe Gazebo robots (a 1.5x SubT X2 Writer, a Husky
Executor) on simulated time. ``generated_params`` rewrites a copy for the real platform
from config/hardware/platform.yaml: wall clock, the measured footprint, small inflation,
slower speeds, more TF tolerance. The originals are never modified.
"""
from __future__ import annotations

import copy
import os
import sys

import yaml
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node

BRINGUP = get_package_share_directory("living_map_bringup")
CONFIG = os.path.join(BRINGUP, "config")
RUNTIME = os.environ.get("LIVING_MAP_RUNTIME_DIR", "/tmp/living_map")

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arena_layout  # noqa: E402  (same folder; pure Python)


def config_path(*parts: str) -> str:
    return os.path.join(CONFIG, *parts)


def load_yaml(path: str) -> dict:
    with open(path, encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


def platform() -> dict:
    return load_yaml(config_path("hardware", "platform.yaml"))


def arena() -> dict | None:
    """The demonstration arena (config/arena/arena.yaml), unless platform.yaml turns it off."""
    path = config_path("arena", "arena.yaml")
    if not platform().get("arena", {}).get("enabled", True) or not os.path.exists(path):
        return None
    return arena_layout.load(path)


def footprint_string(plat: dict) -> str:
    hx = float(plat["robot"]["length_m"]) / 2.0
    hy = float(plat["robot"]["width_m"]) / 2.0
    return f"[[{hx:.3f}, {hy:.3f}], [{hx:.3f}, {-hy:.3f}], [{-hx:.3f}, {-hy:.3f}], [{-hx:.3f}, {hy:.3f}]]"


def _walk(obj, fn, path=()):
    if isinstance(obj, dict):
        for key in list(obj):
            obj[key] = fn(path + (key,), _walk(obj[key], fn, path + (key,)))
    return obj


def hardware_overrides(data: dict, plat: dict, robot: str, arena: dict | None = None) -> dict:
    """Pure function (unit-tested): simulated parameters -> real-robot parameters.

    With an arena, the Writer's entrance line comes from it and its frontier explorer and
    entrance mask also get the arena floor as a box it must stay inside.
    """
    out = copy.deepcopy(data)
    entrance = arena_layout.entrance_x(arena) if arena else float(plat["beacons"]["entrance_x"])
    bounds = arena_layout.map_bounds(arena) if arena else {}
    fp = footprint_string(plat)
    linear = float(plat["speeds"]["writer_linear_mps" if robot == "writer" else "rescue_linear_mps"])
    size = int(plat["nav2"]["local_costmap_size_m"])
    frontier_scale = {"frontier_zone_radius_m": 0.6, "frontier_visited_radius_m": 0.5,
                      "frontier_map_growth_threshold_m2": 0.5, "nav_watchdog_min_progress_m": 0.1}

    def fn(path, value):
        key = path[-1]
        if key == "use_sim_time":
            return False
        if key == "footprint":
            return fp
        if key == "footprint_padding":
            return float(plat["robot"]["footprint_padding_m"])
        if key == "inflation_radius":
            return float(plat["robot"]["inflation_radius_m"])
        if key == "desired_linear_vel":
            return linear
        if key == "max_lookahead_dist":
            return float(plat["speeds"]["lookahead_m"])
        if key == "rotate_to_heading_angular_vel" or key == "max_rotational_vel":
            return float(plat["speeds"]["angular_radps"])
        if key == "transform_tolerance":
            return max(float(value), float(plat["nav2"]["transform_tolerance_s"]))
        if key in ("width", "height") and "local_costmap" in path[0]:
            return size
        if key == "controller_frequency" and "controller_server" in path[0]:
            return float(plat["nav2"].get("controller_frequency_hz", value))
        if key == "update_frequency" and "local_costmap" in path[0]:
            return float(plat["nav2"].get("local_costmap_update_hz", value))
        if key == "update_frequency" and "global_costmap" in path[0]:
            return float(plat["nav2"].get("global_costmap_update_hz", value))
        if key == "resolution" and "global_costmap" in path[0]:
            return float(plat["nav2"]["global_costmap_resolution_m"])
        if key == "entrance_x" and ("frontier_explorer" in path[0] or "entrance_boundary" in path[0]):
            return entrance
        if key in frontier_scale and "frontier_explorer" in path[0]:
            return frontier_scale[key]
        return value

    out = _walk(out, fn)
    if bounds:
        for node in ("/writer/frontier_explorer", "/writer/entrance_boundary"):
            if node in out:
                out[node].setdefault("ros__parameters", {}).update(bounds)
    return out


def slam_overrides(data: dict, plat: dict) -> dict:
    out = copy.deepcopy(data)
    params = out.setdefault("slam_toolbox", {}).setdefault("ros__parameters", {})
    params.update({
        "use_sim_time": False,
        "max_laser_range": float(plat["slam"]["max_laser_range_m"]),
        "minimum_travel_distance": float(plat["slam"]["minimum_travel_distance_m"]),
        "minimum_travel_heading": float(plat["slam"]["minimum_travel_heading_rad"]),
        "transform_timeout": float(plat["nav2"]["transform_tolerance_s"]),
    })
    return out


def write_generated(name: str, data: dict) -> str:
    os.makedirs(RUNTIME, exist_ok=True)
    path = os.path.join(RUNTIME, f"hw_{name}.yaml")
    with open(path, "w", encoding="utf-8") as f:
        f.write("# GENERATED by hardware_common.py from the simulation file + config/hardware/platform.yaml\n")
        yaml.safe_dump(data, f, sort_keys=False)
    return path


def nav2_params(robot: str) -> str:
    plat = platform()
    data = hardware_overrides(load_yaml(config_path("nav2", f"{robot}.yaml")), plat, robot, arena())
    return write_generated(f"nav2_{robot}", data)


def slam_params() -> str:
    return write_generated("slam_writer", slam_overrides(load_yaml(config_path("slam", "writer.yaml")), platform()))


def nav_nodes(namespace: str, params_file: str) -> list[Node]:
    """The Nav2 servers LivingMap uses, namespaced explicitly (same set as the simulation)."""
    common = {"namespace": namespace, "output": "screen", "parameters": [params_file]}
    lifecycle_nodes = ["controller_server", "planner_server", "behavior_server", "bt_navigator"]
    return [
        Node(package="nav2_controller", executable="controller_server", name="controller_server", **common),
        Node(package="nav2_planner", executable="planner_server", name="planner_server", **common),
        Node(package="nav2_behaviors", executable="behavior_server", name="behavior_server", **common),
        Node(package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator", **common),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", namespace=namespace,
             name="lifecycle_manager_navigation", output="screen",
             parameters=[{"use_sim_time": False, "autostart": True, "node_names": lifecycle_nodes,
                          "bond_timeout": 8.0}]),
    ]


def beacon_params() -> dict:
    """Beacon manager parameters: platform.yaml, with the arena's entrance line when there is one."""
    params = dict(platform()["beacons"])
    a = arena()
    if a:
        params["entrance_x"] = arena_layout.entrance_x(a)
    return params


def arena_events_file() -> str | None:
    """Write the arena's events in the Writer map frame for living_map_events."""
    a = arena()
    if not a or not a.get("events"):
        return None
    return write_generated("arena_events", arena_layout.events_in_map(a))


def route_params(scale: str = "real") -> dict:
    """The arena video route (config/arena/routes.yaml) as demo_fallback parameters."""
    data = load_yaml(config_path("arena", "routes.yaml"))
    return {"waypoints": [float(v) for point in data[scale] for v in point], "return_from": int(data["return_from"])}


def executor_start() -> dict:
    """Executor waiting pose in the map frame: from the arena, else the old default."""
    a = arena()
    return arena_layout.executor_start(a) if a else {"start_x": 0.0, "start_y": -0.4, "start_yaw": 0.0}


def robot_hardware_nodes(robot: str, hw_file: str) -> list[Node]:
    """ESP32 serial hub, motor driver and the base_link -> laser transform."""
    r = platform()["robot"]
    return [
        Node(package="living_map_hardware", executable="serial_hub", name="serial_hub",
             parameters=[hw_file], output="screen", respawn=True, respawn_delay=2.0),
        Node(package="living_map_hardware", executable="base_driver", name="base_driver",
             parameters=[hw_file], output="screen", respawn=True, respawn_delay=1.0),
        Node(package="tf2_ros", executable="static_transform_publisher", output="screen",
             arguments=["--x", str(r["laser_x_m"]), "--y", str(r["laser_y_m"]), "--z", str(r["laser_z_m"]),
                        "--yaw", str(r["laser_yaw_rad"]),
                        "--frame-id", f"{robot}/base_link", "--child-frame-id", f"{robot}/laser"]),
    ]
