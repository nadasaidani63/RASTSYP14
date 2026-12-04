"""Staged fleet orchestration driven by verified state, not acknowledgements.

Stage 1: FireBot is dispatched; we wait until (a) every FIRE beacon memory
reads RESOLVED, (b) the robot reports MISSION_COMPLETE and (c) it reports
``at_entrance``. Stage 2: RescueBot is dispatched with victims in priority
order; completion again needs RESOLVED beacons and a confirmed return.

Inputs each tick are plain dicts (the command-post snapshot shape):
  memories: [{beacon_id, event_type, roles, severity, confidence, freshness, age_s}]
  robots:   {robot_id: {state, at_entrance, return_failed, comms}}
Outputs are action tuples ("dispatch", robot_id, [beacon_ids]) or ("stop", robot_id).
Objective results and return journeys are tracked separately.
"""
from __future__ import annotations
import time
from enum import Enum
from typing import Callable

VICTIM, GAS, BLOCKED, FIRE = 1, 2, 3, 4
FRESHNESS_RANK = {"FRESH": 0, "AGING": 1, "STALE": 2, "EXPIRED": 3}


def is_resolved(memory):
    return "RESOLVED" in (memory.get("roles") or [])


def priority(memory):
    return (
        -int(memory.get("severity", 0)),
        -float(memory.get("confidence", 0.0)),
        FRESHNESS_RANK.get(memory.get("freshness"), 3),
        float(memory.get("age_s", 0.0)),
        int(memory.get("beacon_id", 0)),
    )


class Phase(str, Enum):
    IDLE = "IDLE"
    FIRE = "FIRE"
    FIRE_RETURN = "FIRE_RETURN"
    RESCUE = "RESCUE"
    RESCUE_RETURN = "RESCUE_RETURN"
    COMPLETE = "COMPLETE"
    FAILED = "FAILED"
    HALTED = "HALTED"  # emergency stop: never resumes by itself


class FleetOrchestrator:
    def __init__(self, fire_robot="firebot", rescue_robot="executor",
                 return_timeout_s: float = 300.0, clock: Callable[[], float] = time.monotonic):
        self.fire_robot, self.rescue_robot = fire_robot, rescue_robot
        self.return_timeout_s = return_timeout_s
        self._clock = clock
        self.phase = Phase.IDLE
        self.message = ""
        self.paused_reason: str | None = None  # set while a needed robot has lost comms
        self._halted_from: Phase | None = None
        self._since = 0.0
        self.targets: dict[str, list[int]] = {}
        self.results = {"fire_resolved": None, "victims_resolved": None,
                        "fire_robot_returned": None, "rescue_robot_returned": None}

    # -- helpers ----------------------------------------------------------
    @staticmethod
    def _unresolved(memories, etype):
        return sorted((m for m in memories if int(m.get("event_type", 0)) == etype and not is_resolved(m)),
                      key=priority)

    def _to(self, phase: Phase, message: str) -> None:
        self.phase, self.message, self._since = phase, message, self._clock()

    # -- operator commands ------------------------------------------------
    def start(self, memories) -> list[tuple]:
        """Operator DISPATCH FLEET (or auto trigger when the Writer is HOME)."""
        if self.phase not in (Phase.IDLE, Phase.COMPLETE, Phase.FAILED):
            return []
        self.results = dict.fromkeys(self.results)
        return self._begin_fire(memories)

    def halt(self) -> list[tuple]:
        """Emergency stop: stop every dispatched robot and refuse to resume automatically."""
        if self.phase == Phase.HALTED:
            return []
        self._halted_from = self.phase
        self._to(Phase.HALTED, "Emergency stop: operator must explicitly resume or restart")
        return [("stop", self.fire_robot), ("stop", self.rescue_robot)]

    def resume(self) -> None:
        """Explicit operator resume; returns to the phase held at the stop."""
        if self.phase == Phase.HALTED and self._halted_from not in (None, Phase.IDLE):
            self._to(self._halted_from, "Resumed by operator")

    # -- phase entries ----------------------------------------------------
    def _begin_fire(self, memories):
        fires = self._unresolved(memories, FIRE)
        if not fires:
            self.results["fire_resolved"] = True
            return self._begin_rescue(memories)
        ids = [int(m["beacon_id"]) for m in fires]
        self.targets[self.fire_robot] = ids
        self._to(Phase.FIRE, "FireBot dispatched")
        return [("dispatch", self.fire_robot, ids)]

    def _begin_rescue(self, memories):
        victims = self._unresolved(memories, VICTIM)
        if not victims:
            self.results["victims_resolved"] = True
            self._to(Phase.COMPLETE, "No unresolved objectives")
            return []
        ids = [int(m["beacon_id"]) for m in victims]
        self.targets[self.rescue_robot] = ids
        self._to(Phase.RESCUE, "RescueBot dispatched")
        return [("dispatch", self.rescue_robot, ids)]

    # -- main tick --------------------------------------------------------
    def update(self, memories, robots) -> list[tuple]:
        if self.phase in (Phase.IDLE, Phase.COMPLETE, Phase.FAILED, Phase.HALTED):
            return []
        rid = {Phase.FIRE: self.fire_robot, Phase.FIRE_RETURN: self.fire_robot,
               Phase.RESCUE: self.rescue_robot, Phase.RESCUE_RETURN: self.rescue_robot}[self.phase]
        robot = robots.get(rid, {})
        if robot.get("comms") in ("COMMUNICATION_LOST", "UNKNOWN"):
            # Pause: lost telemetry proves nothing about objectives or return.
            self.paused_reason = f"{rid} COMMUNICATION_LOST" if robot.get("comms") != "UNKNOWN" else f"{rid} no telemetry yet"
            return []
        self.paused_reason = None
        state = robot.get("state")

        if state == "MISSION_FAILED":
            self._finish_failed(rid, memories)
            return []

        if self.phase == Phase.FIRE:
            if not self._unresolved(memories, FIRE) and state == "MISSION_COMPLETE":
                self.results["fire_resolved"] = True
                self._to(Phase.FIRE_RETURN, "Fire verified RESOLVED; waiting for FireBot to return")
        elif self.phase == Phase.FIRE_RETURN:
            if robot.get("at_entrance"):
                self.results["fire_robot_returned"] = True
                return self._begin_rescue(memories)
            if robot.get("return_failed") or self._clock() - self._since > self.return_timeout_s:
                # Do not send RescueBot past an unconfirmed FireBot: hold for the operator.
                self.results["fire_robot_returned"] = False
                self._to(Phase.FAILED, "FireBot did not confirm return to the entrance")
        elif self.phase == Phase.RESCUE:
            if state == "MISSION_COMPLETE":
                self.results["victims_resolved"] = not self._unresolved(memories, VICTIM)
                self._to(Phase.RESCUE_RETURN, "Rescue run finished; waiting for return to entrance")
        elif self.phase == Phase.RESCUE_RETURN:
            if robot.get("at_entrance"):
                self.results["rescue_robot_returned"] = True
                ok = self.results["victims_resolved"]
                self._to(Phase.COMPLETE, "All objectives resolved" if ok else "Finished with unresolved victims")
            elif robot.get("return_failed") or self._clock() - self._since > self.return_timeout_s:
                self.results["rescue_robot_returned"] = False
                self._to(Phase.COMPLETE, "Objectives finished; RescueBot did not confirm return")
        return []

    def _finish_failed(self, rid, memories):
        if rid == self.rescue_robot:
            self.results["victims_resolved"] = not self._unresolved(memories, VICTIM)
        else:
            self.results["fire_resolved"] = not self._unresolved(memories, FIRE)
        self._to(Phase.FAILED, f"{rid} reported MISSION_FAILED")

    def snapshot(self) -> dict:
        return {"phase": self.phase.value, "message": self.message,
                "paused_reason": self.paused_reason, "results": dict(self.results)}
