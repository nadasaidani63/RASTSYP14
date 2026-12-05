"""Real-robot Nav2/SLAM parameters generated from the simulation files (hardware_common.py)."""
import importlib.util
from pathlib import Path
import sys
import types

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture(scope="module")
def hc():
    # The helper imports ROS launch packages at module level: stub them for a plain PC.
    stubs = {"ament_index_python": types.ModuleType("ament_index_python"),
             "ament_index_python.packages": types.ModuleType("ament_index_python.packages"),
             "launch_ros": types.ModuleType("launch_ros"), "launch_ros.actions": types.ModuleType("launch_ros.actions")}
    stubs["ament_index_python.packages"].get_package_share_directory = lambda name: str(ROOT)
    stubs["launch_ros.actions"].Node = object
    saved = {k: sys.modules.get(k) for k in stubs}
    sys.modules.update(stubs)
    try:
        spec = importlib.util.spec_from_file_location(
            "hardware_common", ROOT / "src/living_map_bringup/launch/hardware_common.py")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
    finally:
        for k, v in saved.items():
            if v is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = v
    return module


def load(rel):
    return yaml.safe_load((ROOT / rel).read_text(encoding="utf-8"))


@pytest.mark.parametrize("robot", ["writer", "executor"])
def test_nav2_overrides(hc, robot):
    plat = load("config/hardware/platform.yaml")
    out = hc.hardware_overrides(load(f"config/nav2/{robot}.yaml"), plat, robot)
    text = yaml.safe_dump(out)
    assert "use_sim_time: true" not in text
    fp = hc.footprint_string(plat)
    assert out[f"/{robot}/local_costmap/local_costmap"]["ros__parameters"]["footprint"] == fp
    assert out[f"/{robot}/global_costmap/global_costmap"]["ros__parameters"]["inflation_layer"]["inflation_radius"] \
        == plat["robot"]["inflation_radius_m"]
    ctrl = out[f"/{robot}/controller_server"]["ros__parameters"]
    assert ctrl["controller_frequency"] == plat["nav2"]["controller_frequency_hz"]
    assert out[f"/{robot}/local_costmap/local_costmap"]["ros__parameters"]["update_frequency"]         == plat["nav2"]["local_costmap_update_hz"]
    follow = ctrl["FollowPath"]
    assert follow["desired_linear_vel"] <= 0.25
    # the simulation file is untouched
    assert "use_sim_time: true" in (ROOT / f"config/nav2/{robot}.yaml").read_text(encoding="utf-8")


def test_footprint_and_slam(hc):
    plat = load("config/hardware/platform.yaml")
    assert hc.footprint_string({"robot": {"length_m": 0.4, "width_m": 0.2}}) == \
        "[[0.200, 0.100], [0.200, -0.100], [-0.200, -0.100], [-0.200, 0.100]]"
    slam = hc.slam_overrides(load("config/slam/writer.yaml"), plat)["slam_toolbox"]["ros__parameters"]
    assert slam["use_sim_time"] is False and slam["max_laser_range"] == plat["slam"]["max_laser_range_m"]
    assert slam["scan_topic"] == "/writer/scan" and slam["base_frame"] == "writer/base_link"


def test_hardware_yaml_files_parse():
    for name in ("writer", "executor", "gateway"):
        data = load(f"config/hardware/{name}.yaml")
        assert all("ros__parameters" in v for v in data.values())
    writer, executor = load("config/hardware/writer.yaml"), load("config/hardware/executor.yaml")
    assert writer["base_driver"]["ros__parameters"]["channels"] == executor["base_driver"]["ros__parameters"]["channels"]
    assert "event_fusion" not in executor and executor["serial_hub"]["ros__parameters"]["robot_id"] == "executor"


def test_arena_sets_the_writer_entrance_and_floor_box(hc):
    plat = load("config/hardware/platform.yaml")
    arena = load("config/arena/arena.yaml")
    out = hc.hardware_overrides(load("config/nav2/writer.yaml"), plat, "writer", arena)
    entrance = arena["entrance_y"] - arena["writer_start"]["y"]
    for node in ("/writer/frontier_explorer", "/writer/entrance_boundary"):
        p = out[node]["ros__parameters"]
        assert p["entrance_x"] == pytest.approx(entrance)
        assert p["arena_min_x"] < entrance < 0.0 < p["arena_max_x"]
        assert p["arena_min_y"] < 0.0 < p["arena_max_y"]
    # Without the arena the simulation's own box (the arena at 8:1) is kept and platform.yaml's entrance is used.
    sim = load("config/nav2/writer.yaml")["/writer/frontier_explorer"]["ros__parameters"]
    plain = hc.hardware_overrides(load("config/nav2/writer.yaml"), plat, "writer")
    p = plain["/writer/frontier_explorer"]["ros__parameters"]
    assert p["arena_min_x"] == sim["arena_min_x"] and p["entrance_x"] == plat["beacons"]["entrance_x"]
    # The simulation box is the real one at 8:1.
    real = out["/writer/frontier_explorer"]["ros__parameters"]
    for key in ("arena_min_x", "arena_max_x", "arena_min_y", "arena_max_y"):
        assert sim[key] == pytest.approx(8 * real[key])
    assert sim["entrance_x"] == pytest.approx(8 * real["entrance_x"])


def test_arena_helpers_used_by_the_launch_files(hc, tmp_path, monkeypatch):
    monkeypatch.setattr(hc, "RUNTIME", str(tmp_path))
    start = hc.executor_start()
    assert (start["start_x"], start["start_y"], start["start_yaw"]) == pytest.approx((0.0, -0.3, 0.0))
    assert hc.beacon_params()["entrance_x"] == pytest.approx(-0.15)
    events = yaml.safe_load(Path(hc.arena_events_file()).read_text(encoding="utf-8"))["events"]
    assert {e["id"] for e in events} == {"V01", "V02", "F01", "P01"}
