"""Prototype parts: ToF scanner lines, ultrasonic front stop, new serial lines, and the
firmware constants that must agree with config/hardware/*.yaml."""
import math
import pathlib
import re

import pytest
import yaml

from living_map_hardware.drive import front_limit
from living_map_hardware.events import scan_range_at
from living_map_hardware.tof_scan import TofSweepAssembler
from living_map_lora.dongle_line import parse_line

ROOT = pathlib.Path(__file__).resolve().parents[1]
FIRMWARE = (ROOT / "firmware" / "robot_esp32" / "robot_config.h").read_text(encoding="utf-8")


def fw_int(name: str) -> int:
    m = re.search(rf"const\s+(?:unsigned\s+long|int)\s+{name}\s*=\s*(-?\d+)", FIRMWARE)
    assert m, name
    return int(m.group(1))


def hw(robot: str) -> dict:
    return yaml.safe_load((ROOT / "config" / "hardware" / f"{robot}.yaml").read_text(encoding="utf-8"))


# ---------------------------------------------------------------- ToF scanner (your my_scanner.cpp)
def sweep_lines(mm_at, lo=30, hi=145, step=5, reverse=False):
    """The S lines one sweep of my_scanner.cpp prints; mm_at(k, servo_deg) -> mm."""
    angles = list(range(lo, hi + 1, step))
    if reverse:
        angles.reverse()
    return [f"S {a} {mm_at(0, a)} {mm_at(1, a)} {mm_at(2, a)}" for a in angles]


def feed(asm, lines, t0=0.0):
    scans = []
    for i, text in enumerate(lines):
        line = parse_line(text)
        assert line.kind == "tof", text
        scan = asm.add(line.values[0], line.values[1:], t0 + 0.05 * i)
        if scan is not None:
            scans.append(scan)
    return scans


def test_s_line_parsing():
    line = parse_line("S 35 812 0 1490")
    assert line.kind == "tof" and line.values == (35.0, 812, 0, 1490)
    assert parse_line("S 35 812").values == (35.0, 812)
    assert parse_line("S").kind == "unknown"
    assert parse_line("S 35 a b c").kind == "unknown"
    assert parse_line("STATUS up=1").kind == "status"        # "S" is a whole word only


@pytest.mark.parametrize("sign", [1, -1])
def test_tof_sweep_becomes_one_full_scan(sign):
    def mm_at(k, a):
        if k == 0 and a == 30:
            return 800             # sensor 1 at the start angle looks straight ahead
        if k == 1 and a == 30:
            return 1500            # sensor 2 at the start angle: 120 deg clockwise = right-rear
        return 0
    asm = TofSweepAssembler(bins=72, range_max=2.0, servo_start_deg=30, sweep_sign=sign)
    scans = feed(asm, sweep_lines(mm_at) + sweep_lines(mm_at, reverse=True)[1:2])
    assert len(scans) == 1, "turning back closes the sweep"
    scan = scans[0]
    assert len(scan.ranges) == 72
    ahead = scan_range_at(scan.ranges, scan.angle_min, scan.angle_increment, 0.0, half_width=math.radians(3))
    rear_right = scan_range_at(scan.ranges, scan.angle_min, scan.angle_increment, math.radians(-120),
                               half_width=math.radians(3))
    assert ahead == pytest.approx(0.8) and rear_right == pytest.approx(1.5)
    assert sum(math.isfinite(r) for r in scan.ranges) == 2      # 0 mm = no return


def test_tof_sweeps_both_ways_fill_every_bin():
    asm = TofSweepAssembler(bins=72, range_max=2.0)
    lines = sweep_lines(lambda k, a: 1000) + sweep_lines(lambda k, a: 1000, reverse=True)[1:]         + sweep_lines(lambda k, a: 1000)[1:2]
    scans = feed(asm, lines)
    assert len(scans) == 2                                      # forward sweep, then backward sweep
    for scan in scans:
        assert all(r == pytest.approx(1.0) for r in scan.ranges)  # 72 points, one per 5 deg bin
    assert scans[1].scan_time == pytest.approx(0.05 * 23)


def test_tof_firmware_matches_executor_config():
    cfg = hw("executor")["serial_hub"]["ros__parameters"]
    positions = (fw_int("SCAN_SERVO_MAX") - fw_int("SCAN_SERVO_MIN")) // fw_int("SCAN_STEP_DEG") + 1
    assert 3 * positions == cfg["lidar_bins"]
    assert fw_int("SCAN_SERVO_MIN") == cfg["tof_servo_start_deg"]
    assert positions * fw_int("SCAN_STEP_DEG") == 120 == cfg["tof_mount_deg"][1] - cfg["tof_mount_deg"][0]
    assert fw_int("TOF_MAX_MM") / 1000.0 == cfg["lidar_range_max_m"]
    plat = yaml.safe_load((ROOT / "config" / "hardware" / "platform.yaml").read_text(encoding="utf-8"))
    assert plat["executor_scanner"]["max_range_m"] == fw_int("TOF_MAX_MM") / 1000.0


def test_scanner_code_is_the_users_file():
    ino = (ROOT / "firmware" / "robot_esp32" / "robot_esp32.ino").read_text(encoding="utf-8")
    mine = (ROOT / "firmware" / "robot_esp32" / "my_scanner.cpp").read_text(encoding="utf-8")
    assert "myScannerBegin()" in ino and "myScannerTick(now)" in ino
    assert "#include <VL53L0X.h>" not in ino and "readRangeContinuousMillimeters" not in ino
    assert 'Serial.printf("S %d %d %d %d' in mine


def test_scanner_esp32_matches_robot_config():
    """The separate scanner ESP32 must sweep exactly like robot_config.h (and so executor.yaml)."""
    sketch = (ROOT / "firmware" / "scanner_esp32" / "scanner_esp32.ino").read_text(encoding="utf-8")
    for name in ("SCAN_SERVO_MIN", "SCAN_SERVO_MAX", "SCAN_STEP_DEG", "TOF_MAX_MM", "PIN_SCAN_SERVO"):
        m = re.search(rf"const\s+(?:unsigned\s+long|int)\s+{name}\s*=\s*(-?\d+)", sketch)
        assert m and int(m.group(1)) == fw_int(name), name
    baud = re.search(r"const long LINK_BAUD = (\d+);", sketch).group(1)
    assert f"const long SCANNER_LINK_BAUD = {baud};" in FIRMWARE
    assert 'snprintf(out, sizeof(out), "S %d %d %d %d"' in sketch
    assert "#define SCANNER (ROBOT_IS_WRITER ? SCANNER_LD06 : SCANNER_TOF_REMOTE)" in FIRMWARE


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
