"""Robot telemetry watchdog.

A robot with no telemetry for ``timeout_s`` (15 s by default) is marked
COMMUNICATION_LOST. Valid telemetry restores LIVE. The watchdog only reports
link state: it never touches objective or mission state, so a silent robot can
never cause an objective to be counted as completed.
"""
from __future__ import annotations
import time
from typing import Callable

LIVE = "LIVE"
LOST = "COMMUNICATION_LOST"
UNKNOWN = "UNKNOWN"  # never heard from


class RobotWatchdog:
    def __init__(self, timeout_s: float = 15.0, clock: Callable[[], float] = time.monotonic):
        self.timeout_s = timeout_s
        self._clock = clock
        self._last: dict[str, float] = {}
        self._state: dict[str, str] = {}
        self.events: list[tuple[float, str, str]] = []  # (time, robot, new state)

    def register(self, robot_id: str) -> None:
        self._state.setdefault(robot_id, UNKNOWN)

    def report(self, robot_id: str) -> None:
        """Call for every valid telemetry message."""
        self._last[robot_id] = self._clock()
        self._set(robot_id, LIVE)

    def check(self) -> dict[str, str]:
        now = self._clock()
        for rid, t in self._last.items():
            if now - t > self.timeout_s:
                self._set(rid, LOST)
        return dict(self._state)

    def status(self, robot_id: str) -> str:
        return self.check().get(robot_id, UNKNOWN)

    def age(self, robot_id: str):
        t = self._last.get(robot_id)
        return None if t is None else self._clock() - t

    def _set(self, rid: str, new: str) -> None:
        if self._state.get(rid) != new:
            self._state[rid] = new
            self.events.append((self._clock(), rid, new))
