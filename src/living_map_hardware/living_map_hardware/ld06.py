"""LDROBOT LD06 / LD19 LiDAR packets -> 360 degree scans (pure Python, no ROS).

Packet (47 bytes, little endian): 0x54 0x2C | speed u16 (deg/s) | start angle u16 (0.01 deg)
| 12 x (distance u16 mm, intensity u8) | end angle u16 (0.01 deg) | timestamp u16 (ms) | CRC8.
The sensor turns clockwise seen from above; ROS angles are counter-clockwise, so the
assembler mirrors them. The robot ESP32 already checked the CRC; it is checked again here.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import struct

PACKET_SIZE = 47
POINTS_PER_PACKET = 12


def _crc_table() -> list[int]:
    table = []
    for i in range(256):
        c = i
        for _ in range(8):
            c = ((c << 1) ^ 0x4D) & 0xFF if c & 0x80 else (c << 1) & 0xFF
        table.append(c)
    return table


CRC_TABLE = _crc_table()


def crc8(data: bytes) -> int:
    crc = 0
    for b in data:
        crc = CRC_TABLE[(crc ^ b) & 0xFF]
    return crc


@dataclass(frozen=True)
class Ld06Packet:
    speed_dps: int
    start_deg: float
    end_deg: float
    timestamp_ms: int
    points: tuple  # ((angle_deg, distance_m, intensity), ...) sensor angles, clockwise


def parse_packet(data: bytes) -> Ld06Packet:
    if len(data) != PACKET_SIZE or data[0] != 0x54 or data[1] != 0x2C:
        raise ValueError("not an LD06 packet")
    if crc8(data[:-1]) != data[-1]:
        raise ValueError("LD06 CRC mismatch")
    speed, start = struct.unpack_from("<HH", data, 2)
    raw = [struct.unpack_from("<HB", data, 6 + 3 * i) for i in range(POINTS_PER_PACKET)]
    end, stamp = struct.unpack_from("<HH", data, 42)
    start_deg, end_deg = start / 100.0, end / 100.0
    span = (end_deg - start_deg) % 360.0
    step = span / (POINTS_PER_PACKET - 1)
    points = tuple(((start_deg + step * i) % 360.0, dist / 1000.0, inten) for i, (dist, inten) in enumerate(raw))
    return Ld06Packet(speed, start_deg, end_deg, stamp, points)


def build_packet(start_deg: float, end_deg: float, distances_mm, intensity: int = 200,
                 speed_dps: int = 3600, timestamp_ms: int = 0) -> bytes:
    """Make a valid packet (tests and the fake sensor)."""
    body = struct.pack("<BBHH", 0x54, 0x2C, speed_dps, int(round(start_deg * 100)) % 36000)
    for d in distances_mm:
        body += struct.pack("<HB", int(d), intensity)
    body += struct.pack("<HH", int(round(end_deg * 100)) % 36000, timestamp_ms)
    return body + bytes([crc8(body)])


@dataclass
class Scan:
    angle_min: float
    angle_increment: float
    ranges: list
    intensities: list
    scan_time: float


class ScanAssembler:
    """Accumulate packets into one revolution; ``add`` returns a Scan when one completes.

    Output uses ``bins`` equal sectors from -pi to +pi in the ROS (counter-clockwise)
    convention, rotated by ``yaw_offset_rad`` (LiDAR zero vs robot forward axis).
    Points closer than ``range_min``, farther than ``range_max`` or weaker than
    ``min_intensity`` are left as +inf ("no return").
    """

    def __init__(self, bins: int = 450, range_min: float = 0.05, range_max: float = 12.0,
                 min_intensity: int = 10, yaw_offset_rad: float = 0.0, clockwise: bool = True):
        self.bins = bins
        self.range_min, self.range_max = range_min, range_max
        self.min_intensity = min_intensity
        self.yaw_offset = yaw_offset_rad
        self.clockwise = clockwise
        self._reset()
        self._last_start: float | None = None

    def _reset(self) -> None:
        self.ranges = [math.inf] * self.bins
        self.intensities = [0.0] * self.bins
        self._speed = 0

    def _bin(self, sensor_deg: float) -> int:
        a = math.radians(-sensor_deg if self.clockwise else sensor_deg) + self.yaw_offset
        a = (a + math.pi) % (2.0 * math.pi) - math.pi
        return min(self.bins - 1, int((a + math.pi) / (2.0 * math.pi) * self.bins))

    def add(self, packet: Ld06Packet) -> Scan | None:
        done = None
        if self._last_start is not None and packet.start_deg < self._last_start - 180.0:
            done = self._emit()
        self._last_start = packet.start_deg
        self._speed = packet.speed_dps or self._speed
        for angle, dist, inten in packet.points:
            if inten < self.min_intensity or not self.range_min <= dist <= self.range_max:
                continue
            i = self._bin(angle)
            if dist < self.ranges[i]:
                self.ranges[i] = dist
                self.intensities[i] = float(inten)
        return done

    def _emit(self) -> Scan:
        scan_time = 360.0 / self._speed if self._speed > 0 else 0.1
        scan = Scan(-math.pi, 2.0 * math.pi / self.bins, self.ranges, self.intensities, scan_time)
        self._reset()
        return scan
