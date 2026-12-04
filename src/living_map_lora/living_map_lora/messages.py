"""What travels on the LoRa air: the 34-byte beacon messages, plus robot telemetry.

On air every packet is ``1 type byte + the 33-byte frame v2`` (firmware/lora_network/docs/message_types.md):

    1 ADVERT   a beacon repeats its memory; relayed by every beacon once per (id, sequence)
    2 WRITE    the Writer gives a dropped beacon its memory (one hop)
    3 RESOLVE  an Executor writes back RESOLVED, or SUSPECT (confidence 0) (one hop)

Robot telemetry and the gateway heartbeat travel as ordinary **ADVERT** frames with a
*reserved beacon ID* (0xFF00 and above). The physical beacons already relay any ADVERT
with a valid CRC and drop duplicates, so the beacon firmware needs no change, and a
telemetry frame never links into a chain because its ``previous_beacon_id`` is 0.
Real beacons are numbered from 1 by the Writer, far below the reserved range.
"""
from __future__ import annotations

from dataclasses import dataclass
import math

from living_map_beacons.protocol import (FRAME_SIZE, BeaconPacket, decode, encode)

MSG_ADVERT = 1
MSG_WRITE = 2
MSG_RESOLVE = 3
MESSAGE_SIZE = 1 + FRAME_SIZE
MSG_NAMES = {MSG_ADVERT: "ADVERT", MSG_WRITE: "WRITE", MSG_RESOLVE: "RESOLVE"}

# Reserved IDs (never allocated to a physical beacon).
TELEMETRY_BASE_ID = 0xFF00
GATEWAY_HEARTBEAT_ID = 0xFFFE
ROBOT_CODES = {"writer": 1, "executor": 2, "firebot": 3}
ROBOT_NAMES = {code: name for name, code in ROBOT_CODES.items()}

# Robot states carried in the ``severity`` byte.
STATES = [
    "UNKNOWN", "ONLINE", "PAUSED", "RETURNING", "HOME", "STUCK", "FAILED", "E_STOPPED",
    "READY", "MISSION_READY", "NAVIGATING", "ASSISTING", "EXTINGUISHING", "REPORTING",
    "MISSION_COMPLETE", "MISSION_FAILED", "RETURN_FAILED", "HALTED", "SEARCHING",
]
STATE_CODES = {name: code for code, name in enumerate(STATES)}

# Telemetry flag bits (robot frames).
TEL_BATTERY_VALID = 0x01
TEL_AT_ENTRANCE = 0x02
TEL_RETURN_FAILED = 0x04
# Heartbeat flag bits (gateway frame).
HB_ESTOP = 0x01
HB_RECALL_WRITER = 0x02
TELEMETRY_TTL_S = 60


def to_message(msg_type: int, frame: bytes) -> bytes:
    if msg_type not in MSG_NAMES:
        raise ValueError(f"unknown message type {msg_type}")
    if len(frame) != FRAME_SIZE:
        raise ValueError(f"frame must be {FRAME_SIZE} bytes, got {len(frame)}")
    return bytes([msg_type]) + bytes(frame)


def from_message(data: bytes) -> tuple[int, BeaconPacket, bytes]:
    """Split and check a 34-byte packet. Raises ValueError when it is not valid."""
    if len(data) != MESSAGE_SIZE:
        raise ValueError(f"expected {MESSAGE_SIZE} bytes, got {len(data)}")
    msg_type = data[0]
    if msg_type not in MSG_NAMES:
        raise ValueError(f"unknown message type {msg_type}")
    frame = bytes(data[1:])
    return msg_type, decode(frame), frame


def is_reserved(beacon_id: int) -> bool:
    return beacon_id >= TELEMETRY_BASE_ID


# ---------------------------------------------------------------- robot telemetry
@dataclass(frozen=True)
class RobotTelemetry:
    robot_id: str
    state: str
    x_m: float
    y_m: float
    battery_percent: float = -1.0       # negative = unknown
    at_entrance: bool = False
    return_failed: bool = False
    target_beacon_id: int = 0
    timestamp_sec: int = 0
    sequence: int = 0
    contact_beacon_id: int = 0          # last real beacon heard (Executor "physical contact")


def _clamp_cm(v: float) -> float:
    return max(-327.67, min(327.67, v if math.isfinite(v) else 0.0))


def encode_telemetry(t: RobotTelemetry) -> bytes:
    code = ROBOT_CODES.get(t.robot_id)
    if code is None:
        raise ValueError(f"unknown robot {t.robot_id!r}")
    flags = 0
    battery = t.battery_percent
    if battery is not None and battery >= 0:
        flags |= TEL_BATTERY_VALID
    if t.at_entrance:
        flags |= TEL_AT_ENTRANCE
    if t.return_failed:
        flags |= TEL_RETURN_FAILED
    packet = BeaconPacket(
        # mission_id carries the last beacon heard: robot frames have no mission of their own.
        flags=flags, mission_id=max(0, min(65535, int(t.contact_beacon_id))), beacon_id=TELEMETRY_BASE_ID + code, sequence=t.sequence % 65536,
        timestamp_sec=max(0, int(t.timestamp_sec)), x_m=_clamp_cm(t.x_m), y_m=_clamp_cm(t.y_m),
        event_type=0, severity=STATE_CODES.get(t.state, 0),
        confidence=max(0.0, min(1.0, battery / 100.0)) if flags & TEL_BATTERY_VALID else 0.0,
        previous_beacon_id=0,                           # never 0 -> would link into a chain
        next_beacon_id=max(0, min(65535, int(t.target_beacon_id))), ttl_sec=TELEMETRY_TTL_S,
    )
    return encode(packet)


def decode_telemetry(packet: BeaconPacket) -> RobotTelemetry | None:
    robot = ROBOT_NAMES.get(packet.beacon_id - TELEMETRY_BASE_ID)
    if robot is None:
        return None
    state = STATES[packet.severity] if packet.severity < len(STATES) else "UNKNOWN"
    return RobotTelemetry(
        robot_id=robot, state=state, x_m=packet.x_m, y_m=packet.y_m,
        battery_percent=round(packet.confidence * 100.0, 1) if packet.flags & TEL_BATTERY_VALID else -1.0,
        at_entrance=bool(packet.flags & TEL_AT_ENTRANCE), return_failed=bool(packet.flags & TEL_RETURN_FAILED),
        target_beacon_id=packet.next_beacon_id, timestamp_sec=packet.timestamp_sec, sequence=packet.sequence,
        contact_beacon_id=packet.mission_id,
    )


# ---------------------------------------------------------------- gateway heartbeat
@dataclass(frozen=True)
class Heartbeat:
    sequence: int
    timestamp_sec: int
    estop: bool = False
    recall_writer: bool = False


def encode_heartbeat(h: Heartbeat) -> bytes:
    flags = (HB_ESTOP if h.estop else 0) | (HB_RECALL_WRITER if h.recall_writer else 0)
    return encode(BeaconPacket(flags=flags, mission_id=0, beacon_id=GATEWAY_HEARTBEAT_ID,
                               sequence=h.sequence % 65536, timestamp_sec=max(0, int(h.timestamp_sec)),
                               ttl_sec=TELEMETRY_TTL_S))


def decode_heartbeat(packet: BeaconPacket) -> Heartbeat | None:
    if packet.beacon_id != GATEWAY_HEARTBEAT_ID:
        return None
    return Heartbeat(packet.sequence, packet.timestamp_sec, bool(packet.flags & HB_ESTOP),
                     bool(packet.flags & HB_RECALL_WRITER))


# ---------------------------------------------------------------- SUSPECT write-back
# Defined with resolve_update in the shared protocol module; re-exported here.
from living_map_beacons.protocol import suspect_update  # noqa: E402,F401
