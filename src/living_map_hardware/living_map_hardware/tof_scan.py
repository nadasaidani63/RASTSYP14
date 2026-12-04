"""ToF scanner lines -> 360 degree scans (pure Python, no ROS).

The Executor's robot ESP32 runs your scanner code (firmware/robot_esp32/my_scanner.cpp),
which prints one line per servo position:

    S <servo_deg> <mm_1> <mm_2> <mm_3>        (mm = 0: no return)

Sensor k points ``mount_deg[k] + sweep_sign * (servo_deg - servo_start_deg)`` degrees
CLOCKWISE from the robot's front (seen from above). A sweep ends when the servo changes
direction; it is then published as one scan, in the same ROS convention as the LD06
assembler (counter-clockwise, ``bins`` sectors from -pi to +pi, rotated by ``yaw_offset_rad``).
"""
from __future__ import annotations

import math

from .ld06 import Scan


class TofSweepAssembler:
    def __init__(self, bins: int = 72, range_min: float = 0.02, range_max: float = 2.0,
                 yaw_offset_rad: float = 0.0, servo_start_deg: float = 30.0,
                 mount_deg=(0.0, 120.0, 240.0), sweep_sign: int = 1):
        self.bins = int(bins)
        self.range_min, self.range_max = range_min, range_max
        self.yaw_offset = yaw_offset_rad
        self.servo_start = float(servo_start_deg)
        self.mount = tuple(float(m) for m in mount_deg)
        self.sign = 1 if sweep_sign >= 0 else -1
        self._last_deg: float | None = None
        self._last_mm: tuple = ()
        self._dir = 0
        self._points = 0
        self._last_emit_s: float | None = None
        self._reset()

    def _reset(self) -> None:
        self.ranges = [math.inf] * self.bins
        self.intensities = [0.0] * self.bins
        self._points = 0

    def bearing_cw(self, sensor: int, servo_deg: float) -> float:
        """Clockwise direction (deg) of a sensor at a servo angle."""
        return (self.mount[sensor] + self.sign * (servo_deg - self.servo_start)) % 360.0

    def _bin(self, bearing_cw_deg: float) -> int:
        a = math.radians(-bearing_cw_deg) + self.yaw_offset
        a = (a + math.pi) % (2.0 * math.pi) - math.pi
        # the 1e-6 keeps directions that fall exactly on a bin edge (every 5 deg) in their own bin
        return int((a + math.pi) / (2.0 * math.pi) * self.bins + 1e-6) % self.bins

    def add(self, servo_deg: float, distances_mm, now_s: float) -> Scan | None:
        """Add one servo position; returns the finished sweep when the servo turns back."""
        done = None
        if self._last_deg is not None and servo_deg != self._last_deg:
            direction = 1 if servo_deg > self._last_deg else -1
            if self._dir and direction != self._dir and self._points:
                done = self._emit(now_s)
                # the turnaround position is measured once but belongs to both sweeps
                self._store(self._last_deg, self._last_mm)
            self._dir = direction
        self._last_deg = servo_deg
        self._last_mm = tuple(distances_mm)
        self._store(servo_deg, self._last_mm)
        return done

    def _store(self, servo_deg: float, distances_mm) -> None:
        for k, mm in enumerate(list(distances_mm)[:len(self.mount)]):
            self._points += 1
            if mm <= 0:
                continue
            dist = mm / 1000.0
            if not self.range_min <= dist <= self.range_max:
                continue
            i = self._bin(self.bearing_cw(k, servo_deg))
            if dist < self.ranges[i]:
                self.ranges[i] = dist
                self.intensities[i] = 200.0

    def _emit(self, now_s: float) -> Scan:
        scan_time = now_s - self._last_emit_s if self._last_emit_s is not None else 1.0
        self._last_emit_s = now_s
        scan = Scan(-math.pi, 2.0 * math.pi / self.bins, self.ranges, self.intensities,
                    max(0.05, scan_time))
        self._reset()
        return scan
