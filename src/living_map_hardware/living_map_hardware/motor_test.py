"""Wiring check for the two track motors and their encoders, run on the robot's Pi with
the tracks OFF the ground (robot on a box). Stop serial_hub / the launch first.

    ros2 run living_map_hardware motor_test --config config/hardware/writer.yaml
    ros2 run living_map_hardware motor_test --only left_track --duty 0.6
    ros2 run living_map_hardware motor_test --encoder-port /dev/ttyAMA0   # also show encoder counts
    ros2 run living_map_hardware motor_test --dry-run                     # print pin levels only

Each track must move so that the robot would go FORWARD. If one runs backwards, set its
``invert`` to 1 in ``channels``; if the wrong track moves, swap the pins or ``side``.
With --encoder-port, each track's encoder count must INCREASE while it runs forward;
if it decreases, set encoder_invert_left/right. If the other side's count moves, the
encoder cables are swapped. No ROS graph needed (Ctrl-C = stop).
"""
from __future__ import annotations

import argparse
import threading
import time

from .drive import DEFAULT_CHANNELS, MotorChannel, pins_for


def parse_channel(text: str) -> MotorChannel:
    name, ena, in1, in2, side, invert = [t.strip() for t in text.split(",")]
    return MotorChannel(name, int(ena), int(in1), int(in2), side, invert in {"1", "true", "True"})


def load_channels(path: str) -> list[MotorChannel]:
    import yaml  # noqa: PLC0415
    with open(path, encoding="utf-8") as f:
        data = yaml.safe_load(f)
    for node in data.values():
        params = (node or {}).get("ros__parameters", {})
        if "channels" in params:
            return [parse_channel(t) for t in params["channels"]]
    return list(DEFAULT_CHANNELS)


class EncoderReader:
    """Reads "ENC <left> <right> <ms>" lines from the robot ESP32 in the background."""

    def __init__(self, port: str, baud: int):
        import serial  # noqa: PLC0415
        self.port = serial.Serial(port, baud, timeout=0.2)
        self.counts = None
        self.running = True
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self) -> None:
        while self.running:
            text = self.port.readline().decode("ascii", errors="ignore").split()
            if len(text) == 4 and text[0] == "ENC":
                try:
                    self.counts = (int(text[1]), int(text[2]))
                except ValueError:
                    pass

    def close(self) -> None:
        self.running = False
        self.port.close()


class _Log:
    def info(self, text: str) -> None:
        print(text, flush=True)


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--duty", type=float, default=0.5, help="0..1 (default 0.5)")
    ap.add_argument("--seconds", type=float, default=1.5)
    ap.add_argument("--only", default="", help="channel name, e.g. front_left")
    ap.add_argument("--reverse", action="store_true")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--chips", default="4,0")
    ap.add_argument("--config", default="", help="hardware YAML: test its base_driver channels instead of the defaults")
    ap.add_argument("--encoder-port", default="", help="ESP32 serial port, e.g. /dev/ttyAMA0: report encoder counts")
    ap.add_argument("--baud", type=int, default=921600)
    args = ap.parse_args(argv)
    from .base_driver import GpioBackend  # noqa: PLC0415  (imports rclpy: keep parse_channel ROS-free)
    gpio = GpioBackend([int(c) for c in args.chips.split(",")], args.dry_run, 1000, _Log())
    all_channels = load_channels(args.config) if args.config else list(DEFAULT_CHANNELS)
    channels = [c for c in all_channels if not args.only or c.name == args.only]
    if not channels:
        raise SystemExit(f"unknown channel {args.only!r}: {[c.name for c in all_channels]}")
    for c in channels:
        for pin in (c.ena, c.in1, c.in2):
            gpio.output(pin)
    duty = -args.duty if args.reverse else args.duty
    encoders = EncoderReader(args.encoder_port, args.baud) if args.encoder_port else None
    if encoders is not None:
        time.sleep(0.5)
        if encoders.counts is None:
            print("no ENC lines from the ESP32: check the port, the baud and ENCODERS_ENABLED", flush=True)
    try:
        for c in channels:
            in1, in2, pwm = pins_for(duty, c.invert)
            way = "BACKWARD" if args.reverse else "FORWARD"
            print(f"{c.name:12s} ({c.side}) ENA={c.ena} IN1={c.in1}:{in1} IN2={c.in2}:{in2} PWM {pwm:.0f}%"
                  f" -> should turn {way}", flush=True)
            gpio.write(c.in1, in1)
            gpio.write(c.in2, in2)
            gpio.pwm(c.ena, pwm)
            before = encoders.counts if encoders else None
            time.sleep(args.seconds)
            if encoders is not None and before is not None and encoders.counts is not None:
                dl, dr = encoders.counts[0] - before[0], encoders.counts[1] - before[1]
                own = dl if c.side == "left" else dr
                other = dr if c.side == "left" else dl
                verdict = "OK" if (own > 0) != args.reverse and abs(other) < max(5, abs(own) // 10) else "CHECK"
                print(f"    encoder counts: left {dl:+d}  right {dr:+d}  -> {verdict}", flush=True)
            gpio.pwm(c.ena, 0.0)
            gpio.write(c.in1, 0)
            gpio.write(c.in2, 0)
            time.sleep(0.4)
    finally:
        for c in channels:
            gpio.pwm(c.ena, 0.0)
            gpio.write(c.in1, 0)
            gpio.write(c.in2, 0)
        gpio.close()
        if encoders is not None:
            encoders.close()
        print("all motors stopped")


if __name__ == "__main__":
    main()
