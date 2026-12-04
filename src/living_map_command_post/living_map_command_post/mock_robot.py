"""Mock robot with the same status shape and mission contract as a real Executor.

No hardware, ROS or Gazebo. Telemetry is a dict matching what the gateway
publishes per robot (state, detail, at_entrance, battery). It is always
labelled ``simulated`` so it can never be mistaken for physical hardware.
"""
from __future__ import annotations
from typing import Callable, Optional


class MockRobot:
    def __init__(self, robot_id: str, resolve_cb: Callable[[int], None],
                 work_steps: int = 3, return_steps: int = 2,
                 fail_on: Optional[int] = None, unreachable: tuple = (),
                 return_fails: bool = False, battery_percent: Optional[float] = 100.0):
        self.robot_id, self.resolve_cb = robot_id, resolve_cb
        self.work_steps, self.return_steps = work_steps, return_steps
        self.fail_on, self.unreachable, self.return_fails = fail_on, set(unreachable), return_fails
        self.battery_percent = battery_percent
        self.muted = False          # simulate lost telemetry
        self.state, self.detail, self.at_entrance = "READY", "", True
        self.return_failed = False
        self._queue: list[int] = []
        self._count = 0

    def brief(self, beacon_ids: list[int]) -> bool:
        """Accept a mission. An empty brief is rejected (incomplete mission)."""
        if not beacon_ids or self.state == "E_STOPPED":
            return False
        self._queue, self._count = list(beacon_ids), 0
        self.state, self.at_entrance, self.return_failed = "NAVIGATING", False, False
        return True

    def stop(self) -> bool:
        """Emergency stop: zero motion, latched until reset()."""
        self.state, self._queue, self.detail = "E_STOPPED", [], "emergency stop (simulated)"
        return True

    def reset(self) -> None:
        self.state, self.detail = "READY", ""

    def step(self) -> None:
        if self.state == "NAVIGATING" and self._queue:
            bid = self._queue[0]
            self._count += 1
            if self._count < self.work_steps:
                return
            self._count = 0
            if bid == self.fail_on:
                self.state, self.detail = "MISSION_FAILED", f"B{bid:03d} failed (simulated)"
            elif bid in self.unreachable:
                self._queue.pop(0)
                self.detail += f"B{bid:03d} not reached; "
            else:
                self.resolve_cb(bid)
                self._queue.pop(0)
                self.detail += f"B{bid:03d} now advertises RESOLVED; "
            if not self._queue and self.state == "NAVIGATING":
                self.state = "MISSION_COMPLETE"
        elif self.state == "MISSION_COMPLETE" and not self.at_entrance and not self.return_failed:
            self._count += 1
            if self._count >= self.return_steps:
                if self.return_fails:
                    self.return_failed = True
                    self.detail += "could not get back"
                else:
                    self.at_entrance = True
                    self.detail += "back at the entrance"

    def telemetry(self) -> Optional[dict]:
        if self.muted:
            return None
        return {"state": self.state, "detail": self.detail, "at_entrance": self.at_entrance,
                "return_failed": self.return_failed, "battery": self.battery_percent,
                "simulated": True}
