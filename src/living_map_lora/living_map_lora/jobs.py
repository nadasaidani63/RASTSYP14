"""Reliable one-hop writes over LoRa, and the radio link-quality estimate.

Beacon firmware rules 6/7: after ``TX 02`` (WRITE) or ``TX 03`` (RESOLVE / SUSPECT) the sender waits
for the beacon's own ADVERT as the confirmation and sends again (every ~3 s) until it
hears it. ``WriteJobs`` is that rule as a small, clock-driven state machine (no ROS, no
serial), so it is unit-tested on any PC.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from typing import Optional

from living_map_beacons.protocol import FLAG_RESOLVED, BeaconPacket, decode

from .messages import MSG_RESOLVE, MSG_WRITE, to_message


@dataclass
class WriteJob:
    kind: str                 # "write" | "resolve" | "suspect"
    beacon_id: int
    frame: bytes
    sequence: int
    created_at: float
    deadline: float
    next_send: float
    attempts: int = 0
    done: bool = False
    result: str = ""          # "confirmed" | "timeout" | "superseded"

    @property
    def msg_type(self) -> int:
        return MSG_WRITE if self.kind == "write" else MSG_RESOLVE


def _newer_or_same(a: int, b: int) -> bool:
    """Sequence a is b or newer (16-bit wrap-safe, like the beacon firmware)."""
    return ((a - b) & 0xFFFF) < 0x8000


@dataclass
class WriteJobs:
    retry_s: float = 3.0
    finished: list = field(default_factory=list)
    _jobs: dict = field(default_factory=dict)

    def start(self, kind: str, frame: bytes, now: float, timeout_s: float) -> WriteJob:
        packet = decode(frame)
        old = self._jobs.get(packet.beacon_id)
        if old is not None and not old.done:
            old.done, old.result = True, "superseded"
            self.finished.append(old)
        job = WriteJob(kind, packet.beacon_id, bytes(frame), packet.sequence, now, now + timeout_s, now)
        self._jobs[packet.beacon_id] = job
        return job

    def due(self, now: float) -> list[bytes]:
        """34-byte messages to transmit now; expires jobs past their deadline."""
        out = []
        for job in list(self._jobs.values()):
            if job.done:
                continue
            if now >= job.deadline:
                job.done, job.result = True, "timeout"
                self.finished.append(job)
                del self._jobs[job.beacon_id]
                continue
            if now >= job.next_send:
                job.attempts += 1
                job.next_send = now + self.retry_s
                out.append(to_message(job.msg_type, job.frame))
        return out

    def on_advert(self, packet: BeaconPacket, now: float) -> Optional[WriteJob]:
        """A beacon advertised: does it confirm a pending job?"""
        job = self._jobs.get(packet.beacon_id)
        if job is None or job.done:
            return None
        if job.kind == "write":
            ok = _newer_or_same(packet.sequence, job.sequence)
        elif job.kind == "resolve":
            ok = bool(packet.flags & FLAG_RESOLVED)
        else:  # suspect
            ok = packet.confidence <= 0.0
        if not ok:
            return None
        job.done, job.result = True, "confirmed"
        self.finished.append(job)
        del self._jobs[job.beacon_id]
        return job

    def pending(self) -> list[WriteJob]:
        return [j for j in self._jobs.values() if not j.done]

    def pop_finished(self) -> list[WriteJob]:
        out, self.finished = self.finished, []
        return out


class LinkQuality:
    """End-to-end link estimate from the gateway heartbeat (0..1).

    The gateway broadcasts a numbered heartbeat every ``period_s``; beacons relay it
    like any ADVERT. The share of heartbeats heard over the last ``window_s`` is the
    measured delivery probability of the mesh between the robot and the gateway, the
    same 0..1 meaning as the simulation's ``radio/writer_link``. Before any heartbeat
    has been heard, an RSSI mapping of the last packet is used instead (or None).
    """

    def __init__(self, period_s: float = 5.0, window_s: float = 30.0):
        self.period_s = period_s
        self.window_s = window_s
        self._heard: deque[float] = deque()
        self._seqs: set[int] = set()
        self._last_rssi: Optional[float] = None
        self._first_heard: Optional[float] = None

    def heartbeat(self, sequence: int, now: float) -> None:
        if sequence in self._seqs:
            return  # the same heartbeat relayed by several beacons
        self._seqs.add(sequence)
        if len(self._seqs) > 512:
            self._seqs = set(list(self._seqs)[-256:])
        self._heard.append(now)
        if self._first_heard is None:
            self._first_heard = now

    def rssi(self, rssi_dbm: float) -> None:
        self._last_rssi = rssi_dbm

    def value(self, now: float) -> Optional[float]:
        while self._heard and now - self._heard[0] > self.window_s:
            self._heard.popleft()
        if self._first_heard is None:
            if self._last_rssi is None:
                return None
            return max(0.0, min(1.0, (self._last_rssi + 120.0) / 90.0))
        span = min(self.window_s, max(self.period_s, now - self._first_heard))
        expected = max(1.0, span / self.period_s)
        return max(0.0, min(1.0, len(self._heard) / expected))
