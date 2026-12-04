"""SUSPECT check: the Executor's own LiDAR contradicts a remembered blockage.

A BLOCKED_PATH memory says "something blocks the way here". If the Executor looks at
that spot from a short distance and its laser beams pass *through* it, several scans
in a row, the memory is contradicted: the Executor marks it SUSPECT and writes it back
to the beacon with confidence 0 (beacon firmware, rule 7). Gas and fire are not
checked: a LiDAR cannot see them, so they stay hazards whatever their age.
Pure Python (no ROS), unit-tested.
"""
from __future__ import annotations

import math
from typing import Optional, Sequence

BLOCKED_PATH = 3


def beam_clear_through(ranges: Sequence[float], angle_min: float, angle_increment: float,
                       robot_xy: tuple[float, float], robot_yaw: float, point: tuple[float, float],
                       min_distance_m: float = 0.6, max_distance_m: float = 3.0, margin_m: float = 0.4,
                       half_width_rad: float = math.radians(3.0), laser_yaw: float = 0.0) -> Optional[bool]:
    """True = every beam toward ``point`` returns beyond it (the spot is empty);
    False = something is at or before it; None = cannot judge from here."""
    dx, dy = point[0] - robot_xy[0], point[1] - robot_xy[1]
    distance = math.hypot(dx, dy)
    if not min_distance_m <= distance <= max_distance_m or angle_increment <= 0 or not ranges:
        return None
    bearing = math.atan2(dy, dx) - robot_yaw - laser_yaw
    bearing = (bearing + math.pi) % (2.0 * math.pi) - math.pi
    n = len(ranges)
    centre = int(round((bearing - angle_min) / angle_increment))
    steps = max(1, int(half_width_rad / angle_increment))
    seen = 0
    for k in range(centre - steps, centre + steps + 1):
        r = ranges[k % n]
        if r is None or math.isnan(r):
            continue
        seen += 1
        if math.isfinite(r) and r < distance + margin_m:
            return False
    return True if seen else None


class SuspectMonitor:
    """Require ``needed`` consecutive clear observations before declaring SUSPECT."""

    def __init__(self, needed: int = 5):
        self.needed = needed
        self.counts: dict[int, int] = {}
        self.declared: set[int] = set()

    def observe(self, beacon_id: int, clear: Optional[bool]) -> bool:
        if beacon_id in self.declared or clear is None:
            return False
        if not clear:
            self.counts[beacon_id] = 0
            return False
        self.counts[beacon_id] = self.counts.get(beacon_id, 0) + 1
        if self.counts[beacon_id] >= self.needed:
            self.declared.add(beacon_id)
            return True
        return False

    def reset(self) -> None:
        self.counts.clear()
        self.declared.clear()
