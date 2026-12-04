#!/usr/bin/env python3
"""Print and validate raw 33-byte beacon frames from a USB radio receiver.

Usage: python3 tools/test_serial_radio.py --port /dev/ttyUSB0 --baud 115200
The receiver must emit the project's raw beacon protocol frames back-to-back.
"""
from __future__ import annotations

import argparse
import serial

from living_map_beacons.protocol import FRAME_SIZE, decode, validate_crc


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--timeout", type=float, default=1.0)
    args = parser.parse_args()
    buffer = bytearray()
    with serial.Serial(args.port, args.baud, timeout=args.timeout) as radio:
        print(f"Listening on {args.port} @ {args.baud}; expecting {FRAME_SIZE}-byte frames")
        while True:
            chunk = radio.read(max(1, radio.in_waiting))
            if not chunk:
                continue
            buffer.extend(chunk)
            while len(buffer) >= FRAME_SIZE:
                frame = bytes(buffer[:FRAME_SIZE])
                del buffer[:FRAME_SIZE]
                ok = validate_crc(frame)
                print(f"Raw Frame: {frame.hex()} crc_ok={ok}")
                if ok:
                    packet = decode(frame)
                    print(f"  mission={packet.mission_id} beacon={packet.beacon_id} "
                          f"sequence={packet.sequence} event_type={packet.event_type}")


if __name__ == "__main__":
    main()
