"""Skid-steer (differential) maths, encoders and odometry (pure Python, no ROS, no GPIO).

Both robots use two gear motors (one per side), both on ONE L298N dual H-bridge driven
by the Raspberry Pi GPIO, and one optical fork encoder per side counted by the ESP32
(PCNT) and sent as "ENC <left> <right> <esp_ms>". ("track" below means one side.)

Odometry: side speeds come from the encoders; heading from the MPU-6050 gyro when the
robot has one (the Executor), otherwise from the encoders.
Without encoder data the driver falls back to dead reckoning (commanded speed through a
motor-lag model). SLAM Toolbox / AMCL correct the remaining drift (map -> odom).
"""
from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class MotorChannel:
    """One L298N channel: enable pin (PWM) + two direction pins (BCM numbering)."""
    name: str
    ena: int
    in1: int
    in2: int
    side: str          # "left" | "right"
    invert: bool = False


# One motor per side on the robot's L298N (channel A = left, channel B = right).
# Verify with `ros2 run living_map_hardware motor_test` and flip `invert` in the YAML if needed.
DEFAULT_CHANNELS = (
    MotorChannel("left_track", ena=4, in1=17, in2=27, side="left"),     # L298N ENA, IN1, IN2 -> OUT1/OUT2
    MotorChannel("right_track", ena=24, in1=22, in2=23, side="right"),  # L298N ENB, IN3, IN4 -> OUT3/OUT4
)


def track_targets(v: float, w: float, track_m: float, max_wheel_mps: float) -> tuple[float, float]:
    """Body twist -> left/right track speeds (m/s), scaled down together when one saturates
    so the curvature is kept."""
    left = v - w * track_m / 2.0
    right = v + w * track_m / 2.0
    peak = max(abs(left), abs(right), 1e-9)
    scale = min(1.0, max_wheel_mps / peak)
    return left * scale, right * scale


def mix(v: float, w: float, track_m: float, max_wheel_mps: float) -> tuple[float, float]:
    """Body twist -> left/right open-loop duty in [-1, 1]."""
    left, right = track_targets(v, w, track_m, max_wheel_mps)
    return left / max_wheel_mps, right / max_wheel_mps


def duty_with_deadband(duty: float, deadband: float) -> float:
    """Motors do not turn below ``deadband``: lift any non-zero command above it."""
    if abs(duty) < 1e-3:
        return 0.0
    sign = 1.0 if duty > 0 else -1.0
    return sign * (deadband + (1.0 - deadband) * min(1.0, abs(duty)))


def pins_for(duty: float, invert: bool) -> tuple[int, int, float]:
    """(IN1 level, IN2 level, PWM percent) for one channel."""
    if invert:
        duty = -duty
    if duty > 0:
        return 1, 0, 100.0 * min(1.0, duty)
    if duty < 0:
        return 0, 1, 100.0 * min(1.0, -duty)
    return 0, 0, 0.0


@dataclass
class OdometryIntegrator:
    """Planar pose from a (lagged) commanded speed and a gyro yaw rate."""
    tau_s: float = 0.25            # motor response time constant
    speed_scale: float = 1.0       # calibrate: measured distance / odom distance
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    v: float = 0.0
    w: float = 0.0

    def step(self, dt: float, v_cmd: float, w_cmd: float, gyro_z: float | None,
             v_meas: float | None = None, w_meas: float | None = None) -> None:
        """``v_meas``/``w_meas``: speeds measured by the track encoders (None = not available).
        Heading rate priority: gyro, then encoders, then the command model."""
        if dt <= 0.0:
            return
        alpha = min(1.0, dt / max(self.tau_s, 1e-3))
        if v_meas is not None:
            self.v = v_meas
        else:
            self.v += alpha * (v_cmd * self.speed_scale - self.v)
        model_w = self.w + alpha * (w_cmd - self.w)
        self.w = gyro_z if gyro_z is not None else w_meas if w_meas is not None else model_w
        mid = self.yaw + 0.5 * self.w * dt
        self.x += self.v * math.cos(mid) * dt
        self.y += self.v * math.sin(mid) * dt
        self.yaw = (self.yaw + self.w * dt + math.pi) % (2.0 * math.pi) - math.pi


def yaw_to_quaternion(yaw: float) -> tuple[float, float, float, float]:
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def battery_percent(volts: float, empty_v: float, full_v: float) -> float:
    if full_v <= empty_v:
        return -1.0
    return max(0.0, min(100.0, 100.0 * (volts - empty_v) / (full_v - empty_v)))


@dataclass
class TrackEncoders:
    """Cumulative ESP32 counts -> track speeds (m/s).

    ``counts_per_m``: counts for 1 m of track travel (calibrate: push the robot 1 m in a
    straight line and read the change of /<robot>/wheel_ticks). ``quadrature`` False means
    single-channel sensors: counts only grow, so the direction comes from the command.
    """
    counts_per_m: float
    quadrature: bool = True
    invert_left: bool = False
    invert_right: bool = False
    max_gap_s: float = 0.5
    _last: tuple | None = None

    def update(self, left: int, right: int, esp_ms: int, dir_left: float = 1.0,
               dir_right: float = 1.0) -> tuple[float, float, float] | None:
        """Returns (v_left, v_right, dt) or None for the first sample / after a gap or reset."""
        last, self._last = self._last, (int(left), int(right), int(esp_ms))
        if last is None or self.counts_per_m <= 0.0:
            return None
        dt = ((int(esp_ms) - last[2]) & 0xFFFFFFFF) / 1000.0
        if not 0.0 < dt <= self.max_gap_s:
            return None
        d_left, d_right = int(left) - last[0], int(right) - last[1]
        if not self.quadrature:
            if d_left < 0 or d_right < 0:
                return None     # ESP32 reboot: counters restarted
            d_left *= 1 if dir_left >= 0 else -1
            d_right *= 1 if dir_right >= 0 else -1
        if self.invert_left:
            d_left = -d_left
        if self.invert_right:
            d_right = -d_right
        return d_left / self.counts_per_m / dt, d_right / self.counts_per_m / dt, dt

    def reset(self) -> None:
        self._last = None


def body_from_tracks(v_left: float, v_right: float, track_m: float) -> tuple[float, float]:
    """(v, w) of the chassis from the two track speeds."""
    return (v_left + v_right) / 2.0, (v_right - v_left) / max(track_m, 1e-3)


@dataclass
class TrackSpeedPI:
    """Closed-loop speed of one track: feed-forward duty + PI on the encoder speed.

    Tracks need much more torque to turn than to roll, so the open-loop duty that drives
    straight stalls in a spin; the integral term finds the extra duty. Output is a duty in
    [-1, 1] (the motor deadband is applied after it by ``duty_with_deadband``).
    """
    max_speed_mps: float
    kp: float = 1.5
    ki: float = 3.0
    integral_limit: float = 0.6
    integral: float = 0.0

    def step(self, target_mps: float, measured_mps: float, dt: float) -> float:
        if abs(target_mps) < 1e-3:
            self.integral = 0.0
            return 0.0
        error = (target_mps - measured_mps) / self.max_speed_mps
        feed_forward = target_mps / self.max_speed_mps
        unclamped = feed_forward + self.kp * error + self.integral
        if -1.0 < unclamped < 1.0 or (unclamped >= 1.0) != (error > 0):   # anti-windup
            self.integral = max(-self.integral_limit, min(self.integral_limit, self.integral + self.ki * error * dt))
        return max(-1.0, min(1.0, feed_forward + self.kp * error + self.integral))

    def reset(self) -> None:
        self.integral = 0.0


def front_limit(v: float, front_m: float | None, stop_m: float, slow_m: float) -> float:
    """Last-resort front safety from the ultrasonic sensor (pure function, unit-tested).

    Forward speed is cut to zero closer than ``stop_m`` and scaled down linearly between
    ``stop_m`` and ``slow_m``. Reversing and turning in place are never limited, so Nav2's
    recoveries can still back away. ``front_m`` None (no echo, stale or disabled) = no limit.
    """
    if v <= 0.0 or front_m is None or front_m < 0.0:
        return v
    if front_m <= stop_m:
        return 0.0
    if front_m >= slow_m or slow_m <= stop_m:
        return v
    return v * (front_m - stop_m) / (slow_m - stop_m)
