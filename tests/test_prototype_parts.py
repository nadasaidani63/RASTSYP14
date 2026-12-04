"""Prototype parts: ToF scanner packets, ultrasonic front stop, new serial lines, and the
firmware constants that must agree with config/hardware/*.yaml."""
import math
import pathlib
import re

import pytest
import yaml

from living_map_hardware.drive import front_limit
from living_map_hardware.events import scan_range_at
from living_map_hardware.ld06 import ScanAssembler, crc8, parse_packet
from living_map_lora.dongle_line import parse_line

ROOT = pathlib.Path(__file__).resolve().parents[1]
FIRMWARE = (ROOT / "firmware" / "robot_esp32" / "robot_config.h").read_text(encoding="utf-8")


def fw_int(name: str) -> int:
    m = re.search(rf"const\s+(?:unsigned\s+long|int)\s+{name}\s*=\s*(-?\d+)", FIRMWARE)
    assert m, name
    return int(m.group(1))


def hw(robot: str) -> dict:
    return yaml.safe_load((ROOT / "config" / "hardware" / f"{robot}.yaml").read_text(encoding="utf-8"))


# ---------------------------------------------------------------- ToF scanner
def tof_sweep_packets(mm, mounts=(0, 120, 240), steps=24, step_deg=5, sign=1, speed=360):
    """Python copy of scanEmit() in robot_esp32.ino: one sweep -> LD06 packets."""
    def angle(k, i):
        return (mounts[k] + sign * step_deg * i) % 360

    packets = []
    for k in range(3):
        for f in range(0, steps, 12):
            lo = f if sign > 0 else f + 11
            packets.append((angle(k, lo), k, f))
    packets.sort()
    out = []
    for start, k, f in packets:
        end = (start + 11 * step_deg) % 360
        body = bytes([0x54, 0x2C]) + speed.to_bytes(2, "little") + (start * 100).to_bytes(2, "little")
        for j in range(12):
            step = f + j if sign > 0 else f + 11 - j
            d = mm[k][step]
            body += d.to_bytes(2, "little") + bytes([200 if d else 0])
        body += (end * 100).to_bytes(2, "little") + (0).to_bytes(2, "little")
        out.append(body + bytes([crc8(body)]))
    return out


@pytest.mark.parametrize("sign", [1, -1])
def test_tof_sweep_becomes_one_full_scan(sign):
    steps = fw_int("SCAN_STEPS")
    mm = [[0] * steps for _ in range(3)]
    mm[0][0] = 800                 # sensor 0 at step 0 looks straight ahead
    mm[1][0] = 1500                # sensor 1 at step 0: 120 deg clockwise = robot right-rear
    asm = ScanAssembler(bins=3 * steps, range_max=2.0)
    scans = [asm.add(parse_packet(p)) for sweep in range(2) for p in tof_sweep_packets(mm, sign=sign, steps=steps)]
    done = [s for s in scans if s is not None]
    assert len(done) == 1, "the second sweep must close the first revolution"
    scan = done[0]
    assert len(scan.ranges) == 72
    ahead = scan_range_at(scan.ranges, scan.angle_min, scan.angle_increment, 0.0, half_width=math.radians(3))
    rear_right = scan_range_at(scan.ranges, scan.angle_min, scan.angle_increment, math.radians(-120),
                               half_width=math.radians(3))
    assert ahead == pytest.approx(0.8) and rear_right == pytest.approx(1.5)
    assert sum(math.isfinite(r) for r in scan.ranges) == 2      # zero distance = no return


def test_tof_firmware_matches_executor_config():
    assert 3 * fw_int("SCAN_STEPS") == hw("executor")["serial_hub"]["ros__parameters"]["lidar_bins"]
    assert fw_int("SCAN_STEPS") * fw_int("SCAN_STEP_DEG") == 120
    assert fw_int("TOF_MAX_MM") / 1000.0 == hw("executor")["serial_hub"]["ros__parameters"]["lidar_range_max_m"]
    plat = yaml.safe_load((ROOT / "config" / "hardware" / "platform.yaml").read_text(encoding="utf-8"))
    assert plat["executor_scanner"]["max_range_m"] == fw_int("TOF_MAX_MM") / 1000.0


def test_imu_and_encoders_match_the_parts_list():
    writer = hw("writer")["base_driver"]["ros__parameters"]
    executor = hw("executor")["base_driver"]["ros__parameters"]
    assert writer["use_imu_yaw"] is False and executor["use_imu_yaw"] is True     # one MPU6050, on the Executor
    assert "#define IMU_ENABLED (ROBOT_IS_WRITER ? 0 : 1)" in FIRMWARE
    assert writer["encoder_mode"] == executor["encoder_mode"] == "single"         # optical fork sensors
    assert "#define ENCODER_QUADRATURE 0" in FIRMWARE


# ---------------------------------------------------------------- ultrasonic
def test_front_limit_stops_forward_only():
    assert front_limit(0.2, 0.10, 0.15, 0.35) == 0.0
    assert front_limit(0.2, 0.25, 0.15, 0.35) == pytest.approx(0.1)
    assert front_limit(0.2, 0.50, 0.15, 0.35) == 0.2
    assert front_limit(-0.1, 0.05, 0.15, 0.35) == -0.1      # reversing away is allowed
    assert front_limit(0.0, 0.05, 0.15, 0.35) == 0.0
    assert front_limit(0.2, None, 0.15, 0.35) == 0.2        # no echo / stale: no limit


def test_ultrasonic_and_gps_lines():
    line = parse_line("US 0.523")
    assert line.kind == "range" and line.values == (0.523,)
    assert parse_line("US -1").values == (-1.0,)
    assert parse_line("US x").kind == "unknown"
    assert parse_line("$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47").kind == "nmea"
