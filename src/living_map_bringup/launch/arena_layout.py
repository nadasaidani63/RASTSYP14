"""The Phase 2 demonstration arena (config/arena/arena.yaml) in the robots' map frame.

Pure Python, no ROS: imported by the hardware launch files and by tools/arena_map.py, and
unit-tested (tests/test_arena.py).

Arena coordinates: origin at the bottom-left floor corner, x east, y north (metres).
Map frame: the Writer's start pose (SLAM starts there), x = the Writer's forward direction.
"""
from __future__ import annotations

import math
from pathlib import Path

import yaml

HEADINGS = {"east": 0.0, "north": math.pi / 2, "west": math.pi, "south": -math.pi / 2}
ARENA_FILE = Path(__file__).resolve().parents[3] / "config" / "arena" / "arena.yaml"


def load(path: str | Path | None = None) -> dict:
    with open(path or ARENA_FILE, encoding="utf-8") as f:
        return yaml.safe_load(f)


def heading_rad(pose: dict) -> float:
    value = pose.get("heading", "north")
    return HEADINGS[value] if isinstance(value, str) else math.radians(float(value))


class ArenaFrame:
    """Arena <-> map conversion, anchored at the Writer's start pose."""

    def __init__(self, arena: dict) -> None:
        start = arena["writer_start"]
        self.ox, self.oy = float(start["x"]), float(start["y"])
        self.theta = heading_rad(start)

    def to_map(self, x: float, y: float) -> tuple[float, float]:
        dx, dy = x - self.ox, y - self.oy
        c, s = math.cos(self.theta), math.sin(self.theta)
        return dx * c + dy * s, -dx * s + dy * c

    def to_arena(self, mx: float, my: float) -> tuple[float, float]:
        c, s = math.cos(self.theta), math.sin(self.theta)
        return self.ox + mx * c - my * s, self.oy + mx * s + my * c

    def yaw_to_map(self, heading: float) -> float:
        return math.atan2(math.sin(heading - self.theta), math.cos(heading - self.theta))


def _check_north(arena: dict) -> None:
    # The Writer's entrance boundary is a map-frame x half-plane: it is an arena y line only
    # when the Writer starts facing north.
    if abs(heading_rad(arena["writer_start"]) - math.pi / 2) > 1e-9:
        raise ValueError("arena.yaml: writer_start heading must be north (the entrance line is an arena y line)")


def entrance_x(arena: dict) -> float:
    """Map-frame entrance line for the Writer (frontier_explorer, entrance_boundary, beacons)."""
    _check_north(arena)
    return float(arena["entrance_y"]) - float(arena["writer_start"]["y"])


def map_bounds(arena: dict) -> dict:
    """Arena floor as a map-frame box: the Writer never plans or explores outside it."""
    frame = ArenaFrame(arena)
    w, h = (float(v) for v in arena["size_m"])
    corners = [frame.to_map(x, y) for x in (0.0, w) for y in (0.0, h)]
    xs, ys = [c[0] for c in corners], [c[1] for c in corners]
    return {"arena_min_x": round(min(xs), 3), "arena_max_x": round(max(xs), 3),
            "arena_min_y": round(min(ys), 3), "arena_max_y": round(max(ys), 3)}


def executor_start(arena: dict) -> dict:
    """Executor waiting pose in the map frame (AMCL initial pose and its home)."""
    frame = ArenaFrame(arena)
    pose = arena["executor_start"]
    x, y = frame.to_map(float(pose["x"]), float(pose["y"]))
    return {"start_x": round(x, 3), "start_y": round(y, 3), "start_yaw": round(frame.yaw_to_map(heading_rad(pose)), 4)}


def events_in_map(arena: dict) -> dict:
    """events.yaml content for living_map_events (Writer map/odom frame, both start at the Writer)."""
    frame = ArenaFrame(arena)
    out = []
    for event in arena.get("events", []):
        x, y = frame.to_map(float(event["x"]), float(event["y"]))
        out.append({"id": event["id"], "type": event["type"], "x": round(x, 3), "y": round(y, 3),
                    "detection_radius": float(event["detection_radius_m"]),
                    "severity": int(event["severity"]), "confidence": float(event.get("confidence", 0.95))})
    return {"events": out}


def segments(arena: dict) -> list[tuple[str, tuple[float, float, float, float]]]:
    return [(group, tuple(float(v) for v in seg)) for group, segs in arena.get("walls", {}).items() for seg in segs]


def obstacles(arena: dict) -> list[tuple[str, tuple[float, float, float, float]]]:
    return [(name, tuple(float(v) for v in box)) for name, box in (arena.get("obstacles") or {}).items()]


def walkways(arena: dict) -> list[tuple[str, tuple[float, float, float, float]]]:
    """Floor marks (the collapsed slab the robot drives along): drawn, never obstacles."""
    return [(name, tuple(float(v) for v in box)) for name, box in (arena.get("walkways") or {}).items()]
