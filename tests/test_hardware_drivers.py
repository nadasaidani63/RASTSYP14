"""Hardware maths: LD06 decoding, tank drive and encoders, event placement, SUSPECT check, GPS."""
import math

import pytest

from living_map_executor.suspect import SuspectMonitor, beam_clear_through
from living_map_hardware.drive import (DEFAULT_CHANNELS, OdometryIntegrator, TrackEncoders, TrackSpeedPI,
                                       battery_percent, body_from_tracks, duty_with_deadband, mix, pins_for,
                                       track_targets, yaw_to_quaternion)
from living_map_hardware.events import (BlockedPathDetector, Cooldown, FrameVote, camera_bearing, point_ahead,
                                        posture_from_box, range_from_box, scan_range_at)
from living_map_hardware.gps_anchor_tool import heading_from_compass, nmea_checksum_ok, parse_gga
from living_map_hardware.ld06 import ScanAssembler, build_packet, crc8, parse_packet


# ---------------------------------------------------------------- LD06
def test_ld06_packet_roundtrip_and_crc():
    data = build_packet(10.0, 13.3, [1000 + i for i in range(12)])
    assert len(data) == 47 and crc8(data[:-1]) == data[-1]
    pkt = parse_packet(data)
    assert pkt.start_deg == pytest.approx(10.0) and pkt.points[0][1] == pytest.approx(1.0)
    assert pkt.points[-1][0] == pytest.approx(13.3)
    bad = bytearray(data)
    bad[10] ^= 0xFF
    with pytest.raises(ValueError):
        parse_packet(bytes(bad))


def test_ld06_clockwise_sensor_is_mirrored_to_ros_convention():
    asm = ScanAssembler(bins=360)
    # one revolution: a wall at 2 m dead ahead (sensor 0 deg), 1 m at sensor 90 deg (= robot RIGHT, clockwise)
    for start in range(0, 360, 12):
        d = [2000 if start == 0 else 1000 if start == 84 else 5000] * 12
        assert asm.add(parse_packet(build_packet(start, start + 11, d))) is None
    scan = asm.add(parse_packet(build_packet(0, 11, [3000] * 12)))
    assert scan is not None and len(scan.ranges) == 360
    ahead = scan_range_at(scan.ranges, scan.angle_min, scan.angle_increment, 0.0, half_width=math.radians(2))
    right = scan_range_at(scan.ranges, scan.angle_min, scan.angle_increment, -math.pi / 2, half_width=math.radians(4))
    left = scan_range_at(scan.ranges, scan.angle_min, scan.angle_increment, math.pi / 2, half_width=math.radians(4))
    assert ahead == pytest.approx(2.0) and right == pytest.approx(1.0) and left == pytest.approx(5.0)


def test_ld06_filters_weak_and_out_of_range_points():
    asm = ScanAssembler(bins=90, min_intensity=50)
    asm.add(parse_packet(build_packet(0, 11, [20] * 12)))                  # 2 cm: below range_min
    asm.add(parse_packet(build_packet(200, 211, [1500] * 12, intensity=5)))  # too weak
    scan = asm.add(parse_packet(build_packet(0, 11, [1000] * 12)))
    assert all(math.isinf(r) for r in scan.ranges)


# ---------------------------------------------------------------- drive
def test_default_channels_are_one_l298n_two_tracks():
    assert [(c.name, c.side, c.ena, c.in1, c.in2) for c in DEFAULT_CHANNELS] == [
        ("left_track", "left", 4, 17, 27), ("right_track", "right", 24, 22, 23)]
    pins = {p for c in DEFAULT_CHANNELS for p in (c.ena, c.in1, c.in2)}
    assert pins.isdisjoint({14, 15, 2, 3})   # UART + I2C stay free


def test_hardware_yaml_channels_match_defaults():
    import yaml
    from pathlib import Path
    from living_map_hardware.motor_test import parse_channel
    root = Path(__file__).resolve().parents[1]
    for robot in ("writer", "executor"):
        data = yaml.safe_load((root / f"config/hardware/{robot}.yaml").read_text(encoding="utf-8"))
        specs = data["base_driver"]["ros__parameters"]["channels"]
        assert tuple(parse_channel(t) for t in specs) == DEFAULT_CHANNELS


def test_mix_keeps_curvature_when_saturated():
    left, right = mix(1.0, 2.0, track_m=0.22, max_wheel_mps=0.45)
    assert max(abs(left), abs(right)) == pytest.approx(1.0)
    assert (1.0 - 2.0 * 0.11) / (1.0 + 2.0 * 0.11) == pytest.approx(left / right)
    assert mix(0.0, 0.0, 0.22, 0.45) == (0.0, 0.0)


def test_deadband_and_pins():
    assert duty_with_deadband(0.0, 0.35) == 0.0
    assert duty_with_deadband(0.01, 0.35) == pytest.approx(0.3565)
    assert duty_with_deadband(-1.0, 0.35) == -1.0
    assert pins_for(0.5, False) == (1, 0, 50.0)
    assert pins_for(0.5, True) == (0, 1, 50.0)
    assert pins_for(0.0, False) == (0, 0, 0.0)


def test_odometry_lag_and_gyro():
    odo = OdometryIntegrator(tau_s=0.25)
    for _ in range(100):
        odo.step(0.02, 0.2, 0.0, gyro_z=0.0)
    assert odo.x == pytest.approx(0.2 * 2.0 - 0.2 * 0.25, abs=0.02) and abs(odo.y) < 1e-9
    for _ in range(50):
        odo.step(0.02, 0.0, 0.0, gyro_z=math.pi / 2)   # gyro wins over the zero command
    assert odo.yaw == pytest.approx(math.pi / 2, abs=0.02)
    qx, qy, qz, qw = yaw_to_quaternion(math.pi)
    assert qz == pytest.approx(1.0) and qw == pytest.approx(0.0, abs=1e-9)


def test_odometry_prefers_measured_speed():
    odo = OdometryIntegrator(tau_s=0.25)
    for _ in range(50):
        odo.step(0.02, 0.3, 0.0, gyro_z=None, v_meas=0.1, w_meas=0.0)   # tracks slower than commanded
    assert odo.x == pytest.approx(0.1, abs=1e-6)
    odo.step(1.0, 0.0, 0.0, gyro_z=0.2, v_meas=0.0, w_meas=0.5)          # gyro beats the encoders
    assert odo.yaw == pytest.approx(0.2)


def test_track_encoders_quadrature():
    enc = TrackEncoders(counts_per_m=2000.0)
    assert enc.update(0, 0, 1000) is None
    vl, vr, dt = enc.update(40, -40, 1020)
    assert dt == pytest.approx(0.02) and vl == pytest.approx(1.0) and vr == pytest.approx(-1.0)
    assert enc.update(50, -30, 2020) is None             # 1 s gap: restart
    inv = TrackEncoders(counts_per_m=1000.0, invert_right=True)
    inv.update(0, 0, 0)
    assert inv.update(10, -10, 100)[:2] == pytest.approx((0.1, 0.1))
    wrap = TrackEncoders(counts_per_m=1000.0)
    wrap.update(0, 0, 0xFFFFFFF0)
    assert wrap.update(16, 16, 0x0000000C)[2] == pytest.approx(0.028)   # esp millis() wrap


def test_track_encoders_single_channel_uses_command_direction():
    enc = TrackEncoders(counts_per_m=500.0, quadrature=False)
    enc.update(100, 100, 0)
    vl, vr, _ = enc.update(110, 110, 100, dir_left=-1.0, dir_right=1.0)
    assert vl == pytest.approx(-0.2) and vr == pytest.approx(0.2)
    assert enc.update(5, 5, 200) is None                 # ESP32 reboot: counts went back


def test_track_targets_and_body_speed():
    left, right = track_targets(0.2, 1.0, 0.13, 0.3)
    assert (left, right) == pytest.approx((0.135, 0.265))
    v, w = body_from_tracks(left, right, 0.13)
    assert v == pytest.approx(0.2) and w == pytest.approx(1.0)
    assert track_targets(0.0, 10.0, 0.13, 0.3) == pytest.approx((-0.3, 0.3))   # saturated spin


def test_track_speed_pi_adds_duty_until_the_track_moves():
    pi = TrackSpeedPI(max_speed_mps=0.3, kp=1.5, ki=3.0)
    first = pi.step(0.15, 0.0, 0.02)
    assert first > 0.5                                   # feed-forward 0.5 + proportional
    for _ in range(100):
        out = pi.step(0.15, 0.0, 0.02)                   # stalled track (turning on carpet)
    assert out == pytest.approx(1.0) and pi.integral <= pi.integral_limit
    assert pi.step(0.15, 0.15, 0.02) < out               # moving at target: duty comes back down
    assert pi.step(0.0, 0.1, 0.02) == 0.0 and pi.integral == 0.0
    assert pi.step(-0.15, 0.0, 0.02) < -0.5


def test_battery_percent():
    assert battery_percent(12.6, 10.5, 12.6) == 100.0
    assert battery_percent(11.55, 10.5, 12.6) == pytest.approx(50.0)
    assert battery_percent(9.0, 10.5, 12.6) == 0.0
    assert battery_percent(11.0, 12.0, 12.0) == -1.0


# ---------------------------------------------------------------- events
def test_event_geometry():
    assert point_ahead(1.0, 1.0, math.pi / 2, 2.0) == pytest.approx((1.0, 3.0))
    assert camera_bearing(320, 640, math.radians(62)) == pytest.approx(0.0)
    assert camera_bearing(0, 640, math.radians(62)) == pytest.approx(math.radians(31))   # left edge = +
    assert range_from_box(240, 480, math.radians(48.8), person_height_m=0.9) == pytest.approx(1.98, abs=0.02)
    assert posture_from_box(200, 80) == "lying" and posture_from_box(60, 200) == "standing"


def test_scan_range_at_wraps_and_ignores_bad_returns():
    ranges = [math.inf] * 360
    ranges[0], ranges[359], ranges[180] = 2.0, 1.5, 0.0
    assert scan_range_at(ranges, -math.pi, math.radians(1), -math.pi, math.radians(2)) == 1.5
    assert scan_range_at([], 0.0, 0.1, 0.0) is None


def test_blocked_path_needs_hold_and_command():
    det = BlockedPathDetector(blocked_range_m=0.3, hold_s=3.0)
    assert det.update(0.0, 0.2, 0.1) is None
    assert det.update(2.0, 0.2, 0.1) is None
    assert det.update(3.1, 0.2, 0.1) == 0.2
    assert det.update(4.0, 0.2, 0.0) is None          # not told to advance: never blocked
    assert det.update(5.0, 0.5, 0.1) is None


def test_cooldown_and_frame_vote():
    cool = Cooldown(10.0)
    assert cool.ready(1, 0.0) and not cool.ready(1, 5.0) and cool.ready(2, 5.0) and cool.ready(1, 10.5)
    vote = FrameVote(3, 5)
    assert [vote.update(s) for s in (True, False, True, False, True, False, False)] == \
        [False, False, False, False, True, False, False]


# ---------------------------------------------------------------- SUSPECT check
def _scan_with(distance_ahead):
    ranges = [math.inf] * 360
    for k in range(-5, 6):
        ranges[(180 + k) % 360] = distance_ahead
    return ranges


def test_beam_clear_through():
    inc, amin = math.radians(1), -math.pi
    assert beam_clear_through(_scan_with(4.0), amin, inc, (0, 0), 0.0, (1.5, 0.0)) is True
    assert beam_clear_through(_scan_with(1.4), amin, inc, (0, 0), 0.0, (1.5, 0.0)) is False
    assert beam_clear_through(_scan_with(4.0), amin, inc, (0, 0), 0.0, (0.2, 0.0)) is None     # too close
    assert beam_clear_through(_scan_with(4.0), amin, inc, (0, 0), 0.0, (8.0, 0.0)) is None     # too far
    nan = [float("nan")] * 360
    assert beam_clear_through(nan, amin, inc, (0, 0), 0.0, (1.5, 0.0)) is None


def test_suspect_monitor_needs_consecutive_clear_views():
    mon = SuspectMonitor(needed=3)
    assert not mon.observe(5, True) and not mon.observe(5, True)
    assert not mon.observe(5, False)                     # an obstacle seen again resets the count
    assert not mon.observe(5, True) and not mon.observe(5, None) and not mon.observe(5, True)
    assert mon.observe(5, True) and not mon.observe(5, True)   # declared once only


# ---------------------------------------------------------------- GPS anchor
def _nmea(body):
    cs = 0
    for ch in body:
        cs ^= ord(ch)
    return f"${body}*{cs:02X}"


def test_gga_parsing():
    s = _nmea("GPGGA,123519,3648.390,N,01010.890,E,1,08,0.9,10.0,M,46.9,M,,")
    assert nmea_checksum_ok(s)
    lat, lon, alt = parse_gga(s)
    assert lat == pytest.approx(36.8065) and lon == pytest.approx(10.1815) and alt == 10.0
    assert parse_gga(_nmea("GPGGA,123519,3648.390,N,01010.890,W,0,00,,,M,,M,,")) is None   # no fix
    assert parse_gga(s[:-1] + "0") is None or nmea_checksum_ok(s[:-1] + "0")
    assert parse_gga(_nmea("GPRMC,1,A")) is None
    assert heading_from_compass(0.0) == 90.0 and heading_from_compass(90.0) == 0.0
    assert heading_from_compass(270.0) == -180.0
