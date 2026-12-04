"""Where a real sensor reading puts an event on the map (pure Python, no ROS).

The sensors say WHAT; this module says WHERE, in the SLAM ``map`` frame, so the
Writer's beacon policy receives the same ``DetectedEvent`` as in simulation:

* gas    MQ2 on the robot body      -> the robot's own position (the gas is here)
* fire   DHT22 heat (or an optional IR flame sensor), forward -> LiDAR range ahead, capped
* victim camera bearing (YOLO box) -> LiDAR range along that bearing (or a box-size guess)
* blocked path                     -> LiDAR: forward obstacle closer than blocked_range_m
                                      for blocked_hold_s while the robot is told to advance
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional, Sequence

VICTIM, GAS_HAZARD, BLOCKED_PATH, FIRE = 1, 2, 3, 4
EVENT_NAMES = {VICTIM: "VICTIM", GAS_HAZARD: "GAS", BLOCKED_PATH: "BLOCKED", FIRE: "FIRE"}


def point_ahead(x: float, y: float, yaw: float, distance: float, bearing: float = 0.0) -> tuple[float, float]:
    a = yaw + bearing
    return x + distance * math.cos(a), y + distance * math.sin(a)


def scan_range_at(ranges: Sequence[float], angle_min: float, angle_increment: float,
                  bearing: float, half_width: float = math.radians(5.0)) -> Optional[float]:
    """Closest finite return within +-half_width of ``bearing`` (robot frame, rad)."""
    if angle_increment <= 0 or not ranges:
        return None
    best = None
    n = len(ranges)
    steps = max(0, int(half_width / angle_increment))
    centre = int(round((bearing - angle_min) / angle_increment))
    for k in range(centre - steps, centre + steps + 1):
        r = ranges[k % n]
        if math.isfinite(r) and r > 0.0 and (best is None or r < best):
            best = r
    return best


def camera_bearing(x_centre_px: float, image_width_px: float, hfov_rad: float) -> float:
    """Bearing of a pixel column, robot frame (left positive), pinhole model."""
    f = (image_width_px / 2.0) / math.tan(hfov_rad / 2.0)
    return math.atan2((image_width_px / 2.0) - x_centre_px, f)


def range_from_box(box_height_px: float, image_height_px: float, vfov_rad: float,
                   person_height_m: float = 0.9) -> float:
    """Rough range from the box height; 0.9 m covers lying and sitting victims."""
    f = (image_height_px / 2.0) / math.tan(vfov_rad / 2.0)
    return person_height_m * f / max(box_height_px, 1.0)


@dataclass
class BlockedPathDetector:
    blocked_range_m: float = 0.35
    hold_s: float = 3.0
    min_cmd_mps: float = 0.03
    _since: Optional[float] = None

    def update(self, now: float, forward_range: Optional[float], v_cmd: float) -> Optional[float]:
        """Returns the obstacle range once the path has stayed blocked for hold_s."""
        blocked = forward_range is not None and forward_range < self.blocked_range_m and v_cmd > self.min_cmd_mps
        if not blocked:
            self._since = None
            return None
        if self._since is None:
            self._since = now
            return None
        if now - self._since >= self.hold_s:
            self._since = None
            return forward_range
        return None


class Cooldown:
    def __init__(self, seconds: float):
        self.seconds = seconds
        self._last: dict = {}

    def ready(self, key, now: float) -> bool:
        last = self._last.get(key)
        if last is not None and now - last < self.seconds:
            return False
        self._last[key] = now
        return True


class FrameVote:
    """Confirmation rule: a person must be seen in ``needed`` of the last ``window`` frames."""

    def __init__(self, needed: int = 3, window: int = 5):
        self.needed, self.window = needed, window
        self.history: list[bool] = []

    def update(self, seen: bool) -> bool:
        self.history.append(bool(seen))
        del self.history[:-self.window]
        return sum(self.history) >= self.needed


def posture_from_box(width_px: float, height_px: float) -> str:
    """Fallback without keypoints: box proportions give the posture."""
    if width_px > 1.15 * height_px:
        return "lying"
    if height_px > 1.7 * width_px:
        return "standing"
    return "sitting"
