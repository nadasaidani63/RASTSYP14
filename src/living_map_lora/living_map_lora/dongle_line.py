"""Parse and build the text lines of the serial link to a LoRa board.

The gateway's USB dongle speaks the dongle protocol (firmware/lora_network/docs/dongle_protocol.md).
The robot ESP32 speaks the same protocol plus a few extra line kinds (IMU, LiDAR, battery,
encoders, ultrasonic, ToF scanner "S" lines, payload JSON). The gateway dongle may also copy GPS sentences ($..GGA). One parser handles both, so every machine reads lines the same way.
"""
from __future__ import annotations

from dataclasses import dataclass
import json
from typing import Any, Optional


@dataclass(frozen=True)
class Line:
    kind: str                    # rx ok err pong status imu lidar lidar_raw tof battery encoder range nmea json comment unknown
    text: str
    rssi: Optional[float] = None
    snr: Optional[float] = None
    data: Optional[bytes] = None
    values: tuple = ()
    payload: Optional[dict] = None
    reason: str = ""


def _hex(text: str) -> Optional[bytes]:
    try:
        return bytes.fromhex(text.replace(" ", ""))
    except ValueError:
        return None


def parse_line(raw: str) -> Line:
    text = raw.strip()
    if not text:
        return Line("unknown", text)
    if text.startswith("#"):
        return Line("comment", text)
    if text.startswith("$"):
        return Line("nmea", text)
    if text.startswith("{"):
        try:
            payload: Any = json.loads(text)
        except ValueError:
            return Line("unknown", text)
        return Line("json", text, payload=payload if isinstance(payload, dict) else None)
    head, _, rest = text.partition(" ")
    word = head.upper()
    if word == "RX":
        parts = rest.split()
        if len(parts) >= 3:
            try:
                rssi, snr = float(parts[0]), float(parts[1])
            except ValueError:
                return Line("unknown", text)
            data = _hex("".join(parts[2:]))
            if data is not None:
                return Line("rx", text, rssi=rssi, snr=snr, data=data)
        return Line("unknown", text)
    if word == "OK" and not rest:
        return Line("ok", text)
    if word == "ERR":
        return Line("err", text, reason=rest.strip())
    if word == "PONG":
        return Line("pong", text)
    if word == "STATUS":
        return Line("status", text)
    if word == "IMU":
        try:
            values = tuple(float(v) for v in rest.split())
        except ValueError:
            return Line("unknown", text)
        return Line("imu", text, values=values) if len(values) == 6 else Line("unknown", text)
    if word in {"L", "LR"}:
        data = _hex(rest)
        if data is None:
            return Line("unknown", text)
        return Line("lidar" if word == "L" else "lidar_raw", text, data=data)
    if word == "S":                              # ToF scanner: S <servo_deg> <mm_1> [<mm_2> <mm_3>]
        try:
            parts = rest.split()
            values = (float(parts[0]),) + tuple(int(float(v)) for v in parts[1:])
        except (ValueError, IndexError):
            return Line("unknown", text)
        return Line("tof", text, values=values) if 2 <= len(values) <= 4 else Line("unknown", text)
    if word == "ENC":
        try:
            values = tuple(int(v) for v in rest.split())
        except ValueError:
            return Line("unknown", text)
        return Line("encoder", text, values=values) if len(values) == 3 else Line("unknown", text)
    if word == "US":
        try:
            return Line("range", text, values=(float(rest),))
        except ValueError:
            return Line("unknown", text)
    if word == "BAT":
        try:
            return Line("battery", text, values=(float(rest),))
        except ValueError:
            return Line("unknown", text)
    return Line("unknown", text)


def tx_line(message: bytes) -> str:
    """The command that sends one 34-byte message by radio."""
    return "TX " + bytes(message).hex().upper()


def format_rx(rssi: float, snr: float, data: bytes) -> str:
    """Same format as the dongle prints (used by tests and the fake link)."""
    return f"RX {int(round(rssi))} {snr:.2f} {bytes(data).hex().upper()}"
