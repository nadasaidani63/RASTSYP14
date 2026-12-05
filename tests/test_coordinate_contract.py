"""The simulated world, event zones, gateway and launch transforms share the Writer map frame.

All of them are generated from config/arena/arena.yaml by tools/arena_world.py (the arena at 8:1).
"""
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
WORLD = ROOT / "src/living_map_sim/worlds/arena.sdf"


def _world_pose(root, model_name):
    for element in root.findall(".//include"):
        if element.findtext("name") == model_name:
            values = [float(v) for v in element.findtext("pose").split()]
            return values[0], values[1]
    for element in root.findall(".//model"):
        if element.attrib.get("name") == model_name:
            values = [float(v) for v in element.findtext("pose").split()]
            return values[0], values[1]
    raise AssertionError(f"pose for {model_name} not found")


def test_generated_simulation_files_are_up_to_date():
    result = subprocess.run([sys.executable, str(ROOT / "tools/arena_world.py"), "--check"],
                            capture_output=True, text=True)
    assert result.returncode == 0, result.stdout + result.stderr


def test_the_only_world_is_the_arena():
    assert [p.name for p in (ROOT / "src/living_map_sim/worlds").iterdir()] == ["arena.sdf"]
    assert ET.parse(WORLD).getroot().find("world").get("name") == "living_map_arena"


def test_event_and_gateway_config_share_writer_map_frame():
    root = ET.parse(WORLD).getroot()
    wx, wy = _world_pose(root, "writer")
    events = yaml.safe_load((ROOT / "config/events.yaml").read_text())["events"]
    anchor = yaml.safe_load((ROOT / "config/gps_anchor.yaml").read_text())
    for event in events:
        prefix = {"VICTIM": "victim", "FIRE": "fire", "GAS_HAZARD": "gas"}.get(event["type"])
        if prefix is None:
            continue
        ex, ey = _world_pose(root, f"{prefix}_{event['id']}")
        assert (event["x"], event["y"]) == pytest.approx((ex - wx, ey - wy))
    gx, gy = _world_pose(root, "gateway")
    assert (anchor["map_x"], anchor["map_y"]) == pytest.approx((gx - wx, gy - wy))


@pytest.mark.parametrize("robot", ["executor", "firebot"])
def test_rescue_robot_odom_origin_transform_matches_spawn_offset(robot):
    root = ET.parse(WORLD).getroot()
    wx, wy = _world_pose(root, "writer")
    rx, ry = _world_pose(root, robot)
    launch_text = (ROOT / "src/living_map_bringup/launch/demo.launch.py").read_text()
    assert f'arguments=["{rx-wx:g}", "{ry-wy:g}", "0", "0", "0", "0", "writer/odom", "{robot}/odom"]' in launch_text
    assert f'"{robot}": ({rx-wx:.1f}, {ry-wy:.1f})' in launch_text
    frames = (ROOT / "src/living_map_writer/living_map_writer/scan_frames.py").read_text()
    assert f"self.fix_odom(m, '{robot}', {rx:.1f}, {ry:.1f}," in frames
