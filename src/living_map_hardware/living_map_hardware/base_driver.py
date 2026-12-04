"""Robot base driver (two-motor base, one motor per side): Nav2 velocity -> motors, odometry back to Nav2/SLAM.

Same ROS contract as the simulated robots:
  in   /<robot>/cmd_vel          geometry_msgs/Twist   (Nav2, Writer stop commands, E-STOP)
  in   /<robot>/imu              sensor_msgs/Imu       (serial_hub, MPU6050 gyro for heading)
  in   /<robot>/wheel_ticks      std_msgs/Int64MultiArray (serial_hub, track encoders via the ESP32)
  in   /<robot>/ultrasonic       sensor_msgs/Range     (serial_hub, HC-SR04: last-resort front stop)
  in   /robot_estop              std_msgs/String JSON  (latched E-STOP from the gateway / LoRa)
  out  /<robot>/odom             nav_msgs/Odometry     frame <robot>/odom -> <robot>/base_link
  tf   <robot>/odom -> <robot>/base_link

With fresh encoder data each track runs a speed loop (feed-forward + PI), and the
odometry uses the measured track speed (heading still from the gyro). Without it the
driver falls back to open-loop PWM and dead reckoning, and says so in the log.

Safety: forward speed is cut when the ultrasonic sensor sees an obstacle closer than
``front_stop_m`` (reversing and turning stay allowed). A command older than ``cmd_timeout_s``
stops the motors (command lease), an
engaged E-STOP holds them at zero, and the optional hardware E-STOP button (GPIO input,
pulled up, pressed = LOW) does the same locally. The optional "destroyed" test switch
calls /living_map/writer/fail (FAILED for 3 s, then silence).

GPIO through ``lgpio`` (Raspberry Pi 4 or 5). With ``dry_run: true`` nothing is driven:
use it to test the whole stack on a laptop.
"""
from __future__ import annotations

import json
import math

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, Range
from std_msgs.msg import Int64MultiArray, String
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from .drive import (DEFAULT_CHANNELS, MotorChannel, OdometryIntegrator, TrackEncoders, TrackSpeedPI, body_from_tracks,
                    duty_with_deadband, front_limit, pins_for, track_targets, yaw_to_quaternion)


class GpioBackend:
    """Thin lgpio wrapper; ``dry_run`` keeps the last values for tests and logs."""

    def __init__(self, chips: list[int], dry_run: bool, pwm_hz: int, logger):
        self.dry_run = dry_run
        self.pwm_hz = pwm_hz
        self.log = logger
        self.state: dict[int, float] = {}
        self.h = None
        if dry_run:
            return
        import lgpio  # apt: python3-lgpio
        self.lg = lgpio
        last = None
        for chip in chips:   # Pi 4: gpiochip0. Pi 5: gpiochip4 on older kernels, 0 on newer
            try:
                self.h = lgpio.gpiochip_open(chip)
                self.log.info(f"lgpio opened gpiochip{chip}")
                break
            except Exception as exc:  # noqa: BLE001
                last = exc
        if self.h is None:
            raise RuntimeError(f"cannot open a GPIO chip {chips}: {last}")

    def output(self, pin: int) -> None:
        if not self.dry_run:
            self.lg.gpio_claim_output(self.h, pin, 0)

    def input_pullup(self, pin: int) -> None:
        if not self.dry_run:
            self.lg.gpio_claim_input(self.h, pin, self.lg.SET_PULL_UP)

    def read(self, pin: int) -> int:
        return 1 if self.dry_run else self.lg.gpio_read(self.h, pin)

    def write(self, pin: int, level: int) -> None:
        self.state[pin] = level
        if not self.dry_run:
            self.lg.gpio_write(self.h, pin, level)

    def pwm(self, pin: int, percent: float) -> None:
        self.state[pin] = percent
        if not self.dry_run:
            self.lg.tx_pwm(self.h, pin, self.pwm_hz, max(0.0, min(100.0, percent)))

    def close(self) -> None:
        if self.h is not None and not self.dry_run:
            self.lg.gpiochip_close(self.h)


class BaseDriver(Node):
    def __init__(self) -> None:
        super().__init__("base_driver")
        self.declare_parameter("robot_id", "writer")
        self.declare_parameter("dry_run", False)
        self.declare_parameter("gpio_chips", [4, 0])
        self.declare_parameter("pwm_hz", 1000)
        self.declare_parameter("track_width_m", 0.13)       # left-right wheel centre distance (measure it)
        self.declare_parameter("max_wheel_speed_mps", 0.45)  # wheel speed at 100 % PWM (measure it)
        self.declare_parameter("deadband", 0.35)             # minimum PWM that turns the wheels
        self.declare_parameter("cmd_timeout_s", 0.5)
        self.declare_parameter("speed_scale", 1.0)           # odometry calibration factor
        self.declare_parameter("motor_tau_s", 0.25)
        self.declare_parameter("use_imu_yaw", True)
        self.declare_parameter("imu_timeout_s", 0.3)
        self.declare_parameter("publish_tf", True)           # false if another odometry source owns the TF
        self.declare_parameter("rate_hz", 30.0)
        # Track encoders (ESP32 PCNT): quadrature | single | none
        self.declare_parameter("encoder_mode", "quadrature")
        self.declare_parameter("encoder_counts_per_m", 0.0)  # CALIBRATE; 0 = not calibrated -> dead reckoning
        self.declare_parameter("encoder_invert_left", False)
        self.declare_parameter("encoder_invert_right", False)
        self.declare_parameter("encoder_timeout_s", 0.2)
        self.declare_parameter("speed_control", True)        # PI per track when encoders are fresh
        self.declare_parameter("speed_kp", 1.5)
        self.declare_parameter("speed_ki", 3.0)
        # Motor channels: "name,ena,in1,in2,side,invert" (BCM pins); default = one L298N, one motor per track.
        self.declare_parameter("channels", [
            f"{c.name},{c.ena},{c.in1},{c.in2},{c.side},{int(c.invert)}" for c in DEFAULT_CHANNELS])
        self.declare_parameter("front_stop_m", 0.15)        # ultrasonic: no forward motion closer than this
        self.declare_parameter("front_slow_m", 0.35)        # ... and slower below this
        self.declare_parameter("front_timeout_s", 0.5)      # older readings are ignored (sensor unplugged = no limit)
        self.declare_parameter("estop_button_gpio", -1)      # e.g. 8 ; -1 = not fitted
        self.declare_parameter("destroy_switch_gpio", -1)    # e.g. 7 ; Writer test switch

        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.robot = str(p("robot_id"))
        self.channels = [self._channel(s) for s in p("channels")]
        self.gpio = GpioBackend(list(p("gpio_chips")), bool(p("dry_run")), int(p("pwm_hz")), self.get_logger())
        for c in self.channels:
            for pin in (c.ena, c.in1, c.in2):
                self.gpio.output(pin)
        self.estop_pin = int(p("estop_button_gpio"))
        self.destroy_pin = int(p("destroy_switch_gpio"))
        for pin in (self.estop_pin, self.destroy_pin):
            if pin >= 0:
                self.gpio.input_pullup(pin)

        self.odom = OdometryIntegrator(tau_s=float(p("motor_tau_s")), speed_scale=float(p("speed_scale")))
        self.v_cmd = self.w_cmd = 0.0
        self.last_cmd = None
        self.gyro_z = None
        self.last_imu = None
        self.estopped_remote = False
        self.destroy_sent = False
        self.last_tick = None
        self.encoder_mode = str(p("encoder_mode")).lower()
        if self.encoder_mode not in {"quadrature", "single", "none"}:
            raise ValueError("encoder_mode must be quadrature, single or none")
        self.encoders = TrackEncoders(float(p("encoder_counts_per_m")), quadrature=self.encoder_mode == "quadrature",
                                      invert_left=bool(p("encoder_invert_left")),
                                      invert_right=bool(p("encoder_invert_right")))
        self.track_speed = None          # (left, right) m/s from the encoders
        self.last_enc = None
        self.direction = {"left": 1.0, "right": 1.0}   # last commanded direction (single-channel sensors)
        max_speed = float(p("max_wheel_speed_mps"))
        self.speed_pi = {side: TrackSpeedPI(max_speed, float(p("speed_kp")), float(p("speed_ki")))
                         for side in ("left", "right")}
        self.encoder_warned = False
        self.front_m = None
        self.last_front = None

        ns = f"/{self.robot}"
        self.odom_pub = self.create_publisher(Odometry, f"{ns}/odom", 20)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Twist, f"{ns}/cmd_vel", self.on_cmd, 20)
        self.create_subscription(Imu, f"{ns}/imu", self.on_imu, 50)
        self.create_subscription(Int64MultiArray, f"{ns}/wheel_ticks", self.on_ticks, 50)
        self.create_subscription(Range, f"{ns}/ultrasonic", self.on_range, 20)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, "/robot_estop", self.on_estop, latched)
        self.fail_client = self.create_client(Trigger, "/living_map/writer/fail")
        self.create_timer(1.0 / float(p("rate_hz")), self.tick)
        self.get_logger().info(
            f"base driver {self.robot}: {len(self.channels)} motors, "
            f"{'DRY RUN (no GPIO)' if self.gpio.dry_run else 'GPIO live'}")

    @staticmethod
    def _channel(spec: str) -> MotorChannel:
        name, ena, in1, in2, side, invert = [s.strip() for s in spec.split(",")]
        if side not in {"left", "right"}:
            raise ValueError(f"channel {name}: side must be left or right")
        return MotorChannel(name, int(ena), int(in1), int(in2), side, invert in {"1", "true", "True"})

    # -- inputs -----------------------------------------------------------
    def on_cmd(self, msg: Twist) -> None:
        self.v_cmd, self.w_cmd = float(msg.linear.x), float(msg.angular.z)
        self.last_cmd = self.get_clock().now()

    def on_imu(self, msg: Imu) -> None:
        self.gyro_z = float(msg.angular_velocity.z)
        self.last_imu = self.get_clock().now()

    def on_ticks(self, msg: Int64MultiArray) -> None:
        if self.encoder_mode == "none" or len(msg.data) < 3:
            return
        result = self.encoders.update(msg.data[0], msg.data[1], msg.data[2],
                                      self.direction["left"], self.direction["right"])
        if result is not None:
            self.track_speed = (result[0], result[1])
            self.last_enc = self.get_clock().now()

    def on_range(self, msg: Range) -> None:
        r = float(msg.range)
        self.front_m = r if math.isfinite(r) else None
        self.last_front = self.get_clock().now()

    def front_distance(self):
        fresh = self._age(self.last_front) < float(self.get_parameter("front_timeout_s").value)
        return self.front_m if fresh else None

    def encoders_fresh(self) -> bool:
        if self.encoder_mode == "none" or self.encoders.counts_per_m <= 0.0:
            return False
        fresh = self.track_speed is not None and \
            self._age(self.last_enc) < float(self.get_parameter("encoder_timeout_s").value)
        if not fresh and not self.encoder_warned:
            self.encoder_warned = True
            self.get_logger().warning("no fresh encoder data (check ENC lines / encoder_counts_per_m): "
                                      "open-loop PWM and dead reckoning until it returns")
        if fresh:
            self.encoder_warned = False
        return fresh

    def on_estop(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except (TypeError, ValueError):
            return
        # Same rule as living_map_gateway.estop.applies_to: obey only if this robot is named.
        if isinstance(data, dict) and self.robot in (data.get("robots") or []):
            self.estopped_remote = bool(data.get("engaged"))
            if self.estopped_remote:
                self.get_logger().error("E-STOP engaged: motors held at zero")

    # -- output -----------------------------------------------------------
    def _age(self, stamp) -> float:
        return math.inf if stamp is None else (self.get_clock().now() - stamp).nanoseconds / 1e9

    def _drive(self, v: float, w: float, dt: float) -> None:
        max_speed = float(self.get_parameter("max_wheel_speed_mps").value)
        targets = dict(zip(("left", "right"), track_targets(v, w, float(self.get_parameter("track_width_m").value),
                                                             max_speed)))
        closed_loop = bool(self.get_parameter("speed_control").value) and self.encoders_fresh()
        duties = {}
        for side, target in targets.items():
            if closed_loop:
                measured = self.track_speed[0 if side == "left" else 1]
                duties[side] = self.speed_pi[side].step(target, measured, dt)
            else:
                duties[side] = target / max_speed
            if abs(target) > 1e-3:
                self.direction[side] = 1.0 if target > 0 else -1.0
        deadband = float(self.get_parameter("deadband").value)
        for c in self.channels:
            duty = duty_with_deadband(duties[c.side], deadband)
            a, b, pct = pins_for(duty, c.invert)
            self.gpio.write(c.in1, a)
            self.gpio.write(c.in2, b)
            self.gpio.pwm(c.ena, pct)

    def stop(self) -> None:
        for pi in self.speed_pi.values():
            pi.reset()
        for c in self.channels:
            self.gpio.pwm(c.ena, 0.0)
            self.gpio.write(c.in1, 0)
            self.gpio.write(c.in2, 0)

    def tick(self) -> None:
        now = self.get_clock().now()
        dt = 0.0 if self.last_tick is None else (now - self.last_tick).nanoseconds / 1e9
        self.last_tick = now

        button = self.estop_pin >= 0 and self.gpio.read(self.estop_pin) == 0
        stale = self._age(self.last_cmd) > float(self.get_parameter("cmd_timeout_s").value)
        v, w = (0.0, 0.0) if (stale or button or self.estopped_remote) else (self.v_cmd, self.w_cmd)
        v = front_limit(v, self.front_distance(), float(self.get_parameter("front_stop_m").value),
                        float(self.get_parameter("front_slow_m").value))
        if v == 0.0 and w == 0.0:
            self.stop()
        else:
            self._drive(v, w, dt)

        if self.destroy_pin >= 0 and not self.destroy_sent and self.gpio.read(self.destroy_pin) == 0:
            self.destroy_sent = True
            if self.fail_client.service_is_ready():
                self.fail_client.call_async(Trigger.Request())
            self.get_logger().error("DESTROYED test switch pressed: Writer FAILED (3 s dying gasp, then silence)")

        fresh_imu = bool(self.get_parameter("use_imu_yaw").value) and \
            self._age(self.last_imu) < float(self.get_parameter("imu_timeout_s").value)
        measured = body_from_tracks(*self.track_speed, float(self.get_parameter("track_width_m").value)) \
            if self.encoders_fresh() else (None, None)
        self.odom.step(dt, v, w, self.gyro_z if fresh_imu else None, *measured)
        self._publish_odom(now, measured[0] is not None)

    def _publish_odom(self, now, measured: bool) -> None:
        qx, qy, qz, qw = yaw_to_quaternion(self.odom.yaw)
        msg = Odometry()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = f"{self.robot}/odom"
        msg.child_frame_id = f"{self.robot}/base_link"
        msg.pose.pose.position.x, msg.pose.pose.position.y = self.odom.x, self.odom.y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = qz, qw
        msg.twist.twist.linear.x = self.odom.v
        msg.twist.twist.angular.z = self.odom.w
        # Encoders: tracks still slip, so moderate covariances; dead reckoning: large ones.
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.01 if measured else 0.05
        msg.pose.covariance[35] = 0.02
        msg.twist.covariance[0] = 0.005 if measured else 0.05
        msg.twist.covariance[35] = 0.01
        self.odom_pub.publish(msg)
        if bool(self.get_parameter("publish_tf").value):
            t = TransformStamped()
            t.header = msg.header
            t.child_frame_id = msg.child_frame_id
            t.transform.translation.x, t.transform.translation.y = self.odom.x, self.odom.y
            t.transform.rotation.z, t.transform.rotation.w = qz, qw
            self.tf.sendTransform(t)

    def destroy_node(self) -> None:
        self.stop()
        self.gpio.close()
        super().destroy_node()


def main() -> None:
    rclpy.init()
    node = BaseDriver()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
