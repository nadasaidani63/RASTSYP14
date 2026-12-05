"""The one process that owns a LoRa board's serial port and turns its lines into ROS topics.

Runs on every machine:
  Writer / Executor Pi : robot ESP32 on the Pi UART (/dev/ttyAMA0, 921600 baud)
  Gateway laptop       : LoRa USB dongle (/dev/ttyUSB0, 115200 baud) - LoRa lines (+ GPS lines, ignored)

Topics (``ns`` = /writer, /executor or /gateway):
  out  <ns>/lora/rx           std_msgs/String   "RX <rssi> <snr> <hex>" lines, unchanged
  out  <ns>/lora/tx_result    std_msgs/String   OK / ERR ... / PONG / STATUS ...
  out  <ns>/imu               sensor_msgs/Imu   MPU6050 (frame <robot>/base_link)
  out  <ns>/scan              sensor_msgs/LaserScan  LD06 revolutions ("L") or ToF scanner sweeps ("S") (frame <robot>/laser)
  out  <ns>/ultrasonic        sensor_msgs/Range  HC-SR04 front distance (frame <robot>/base_link)
  out  <ns>/battery           sensor_msgs/BatteryState  (only if the ESP32 measures it)
  out  <ns>/wheel_ticks       std_msgs/Int64MultiArray  [left, right, esp_ms] cumulative track encoder counts
  out  <ns>/payload/events    std_msgs/String   payload JSON lines (gas, fire, env, drop_result ...)
  in   <ns>/serial/tx         std_msgs/String   a line to send (TX ..., DROP ..., PSTATUS ...)
"""
from __future__ import annotations

import threading
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import BatteryState, Imu, LaserScan, Range
from std_msgs.msg import Int64MultiArray, String

from living_map_lora.dongle_line import parse_line

from .drive import battery_percent
from .ld06 import ScanAssembler, parse_packet
from .tof_scan import TofSweepAssembler


class SerialHub(Node):
    def __init__(self) -> None:
        super().__init__("serial_hub")
        self.declare_parameter("robot_id", "writer")        # writer | executor | gateway
        self.declare_parameter("port", "/dev/ttyAMA0")
        self.declare_parameter("baud", 921600)
        self.declare_parameter("reconnect_s", 2.0)
        self.declare_parameter("lidar_yaw_offset_deg", 0.0)
        self.declare_parameter("lidar_bins", 450)
        self.declare_parameter("lidar_range_max_m", 12.0)
        self.declare_parameter("lidar_min_intensity", 10)
        # ToF scanner (firmware/scanner_esp32): where each sensor points, see tof_scan.py
        self.declare_parameter("tof_servo_start_deg", 30.0)
        self.declare_parameter("tof_mount_deg", [0.0, 120.0, 240.0])
        self.declare_parameter("tof_sweep_sign", 1)
        self.declare_parameter("battery_empty_v", 10.5)     # 3S Li-ion/LiPo
        self.declare_parameter("battery_full_v", 12.6)
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.robot = str(p("robot_id"))
        ns = f"/{self.robot}"
        self.rx_pub = self.create_publisher(String, f"{ns}/lora/rx", 50)
        self.result_pub = self.create_publisher(String, f"{ns}/lora/tx_result", 20)
        self.imu_pub = self.create_publisher(Imu, f"{ns}/imu", 50)
        self.scan_pub = self.create_publisher(LaserScan, f"{ns}/scan", 10)
        self.battery_pub = self.create_publisher(BatteryState, f"{ns}/battery", 5)
        self.range_pub = self.create_publisher(Range, f"{ns}/ultrasonic", 20)
        self.ticks_pub = self.create_publisher(Int64MultiArray, f"{ns}/wheel_ticks", 50)
        self.payload_pub = self.create_publisher(String, f"{ns}/payload/events", 20)
        self.create_subscription(String, f"{ns}/serial/tx", self.on_tx, 50)
        self.assembler = ScanAssembler(
            bins=int(p("lidar_bins")), range_max=float(p("lidar_range_max_m")),
            min_intensity=int(p("lidar_min_intensity")),
            yaw_offset_rad=float(p("lidar_yaw_offset_deg")) * 3.141592653589793 / 180.0)
        self.tof = TofSweepAssembler(
            bins=int(p("lidar_bins")), range_max=float(p("lidar_range_max_m")),
            yaw_offset_rad=float(p("lidar_yaw_offset_deg")) * 3.141592653589793 / 180.0,
            servo_start_deg=float(p("tof_servo_start_deg")),
            mount_deg=[float(m) for m in p("tof_mount_deg")], sweep_sign=int(p("tof_sweep_sign")))
        self._ser = None
        self._lock = threading.Lock()
        self._stop = False
        self.counts = {"lines": 0, "rx": 0, "imu": 0, "lidar": 0, "bad": 0}
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()
        self.create_timer(10.0, self._report)
        self.get_logger().info(f"serial hub for {self.robot}: {p('port')} @ {p('baud')}")

    # -- serial ----------------------------------------------------------
    def _open(self):
        import serial  # pyserial
        return serial.Serial(str(self.get_parameter("port").value), int(self.get_parameter("baud").value),
                             timeout=0.2)

    def _reader(self) -> None:
        buf = b""
        while not self._stop:
            if self._ser is None:
                try:
                    with self._lock:
                        self._ser = self._open()
                    buf = b""
                    self.get_logger().info("serial port open")
                except Exception as exc:  # noqa: BLE001
                    self.get_logger().warning(f"serial port unavailable: {exc}", throttle_duration_sec=10.0)
                    time.sleep(float(self.get_parameter("reconnect_s").value))
                    continue
            try:
                chunk = self._ser.read(self._ser.in_waiting or 1)
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(f"serial port lost: {exc}")
                with self._lock:
                    try:
                        self._ser.close()
                    except Exception:  # noqa: BLE001
                        pass
                    self._ser = None
                continue
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                self._handle(raw.decode("ascii", errors="replace"))
            if len(buf) > 4096:
                buf = b""

    def on_tx(self, msg: String) -> None:
        line = msg.data.strip()
        if not line:
            return
        with self._lock:
            if self._ser is None:
                self.result_pub.publish(String(data="ERR port_closed"))
                return
            try:
                self._ser.write((line + "\n").encode("ascii"))
            except Exception as exc:  # noqa: BLE001
                self.result_pub.publish(String(data=f"ERR write_failed {exc}"))

    # -- dispatch --------------------------------------------------------
    def _handle(self, text: str) -> None:
        self.counts["lines"] += 1
        line = parse_line(text)
        if line.kind == "rx":
            self.counts["rx"] += 1
            self.rx_pub.publish(String(data=line.text))
        elif line.kind in {"ok", "err", "pong", "status"}:
            self.result_pub.publish(String(data=line.text))
            if line.kind == "err":
                self.get_logger().warning(f"board: {line.text}")
        elif line.kind == "imu":
            self.counts["imu"] += 1
            self._publish_imu(line.values)
        elif line.kind == "lidar":
            self.counts["lidar"] += 1
            try:
                scan = self.assembler.add(parse_packet(line.data))
            except ValueError:
                self.counts["bad"] += 1
                return
            if scan is not None:
                self._publish_scan(scan)
        elif line.kind == "tof":
            self.counts["tof"] = self.counts.get("tof", 0) + 1
            scan = self.tof.add(line.values[0], line.values[1:], time.monotonic())
            if scan is not None:
                self._publish_scan(scan)
        elif line.kind == "encoder":
            self.counts["enc"] = self.counts.get("enc", 0) + 1
            self.ticks_pub.publish(Int64MultiArray(data=list(line.values)))
        elif line.kind == "battery":
            self._publish_battery(line.values[0])
        elif line.kind == "range":
            self._publish_range(line.values[0])
        elif line.kind == "nmea":
            pass                                        # GPS on the gateway dongle: read by gps_anchor_tool
        elif line.kind == "json":
            self.payload_pub.publish(String(data=line.text))
        elif line.kind == "comment":
            self.get_logger().info(f"board {line.text}", throttle_duration_sec=1.0)
        else:
            self.counts["bad"] += 1

    def _publish_imu(self, v) -> None:
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = f"{self.robot}/base_link"
        msg.orientation_covariance[0] = -1.0           # no orientation estimate
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = v[0], v[1], v[2]
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = v[3], v[4], v[5]
        msg.angular_velocity_covariance[8] = 0.0004
        msg.linear_acceleration_covariance[0] = msg.linear_acceleration_covariance[4] = 0.04
        self.imu_pub.publish(msg)

    def _publish_scan(self, scan) -> None:
        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = f"{self.robot}/laser"
        msg.angle_min = scan.angle_min
        msg.angle_increment = scan.angle_increment
        msg.angle_max = scan.angle_min + scan.angle_increment * (len(scan.ranges) - 1)
        msg.scan_time = float(scan.scan_time)
        msg.time_increment = float(scan.scan_time) / max(1, len(scan.ranges))
        msg.range_min = 0.05
        msg.range_max = float(self.get_parameter("lidar_range_max_m").value)
        msg.ranges = [float(r) for r in scan.ranges]
        msg.intensities = [float(i) for i in scan.intensities]
        self.scan_pub.publish(msg)

    def _publish_range(self, metres: float) -> None:
        msg = Range()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = f"{self.robot}/base_link"
        msg.radiation_type = Range.ULTRASOUND
        msg.field_of_view = 0.26                       # HC-SR04: about 15 degrees
        msg.min_range = 0.02
        msg.max_range = 2.0
        msg.range = float(metres) if metres >= 0.0 else float("inf")   # -1 = no echo
        self.range_pub.publish(msg)

    def _publish_battery(self, volts: float) -> None:
        msg = BatteryState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.voltage = float(volts)
        pct = battery_percent(volts, float(self.get_parameter("battery_empty_v").value),
                              float(self.get_parameter("battery_full_v").value))
        msg.percentage = pct / 100.0 if pct >= 0 else float("nan")
        msg.present = True
        self.battery_pub.publish(msg)

    def _report(self) -> None:
        self.get_logger().info(f"serial hub counters {self.counts}", throttle_duration_sec=30.0)

    def destroy_node(self) -> None:
        self._stop = True
        with self._lock:
            if self._ser is not None:
                try:
                    self._ser.close()
                except Exception:  # noqa: BLE001
                    pass
        super().destroy_node()


def main() -> None:
    rclpy.init()
    node = SerialHub()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
