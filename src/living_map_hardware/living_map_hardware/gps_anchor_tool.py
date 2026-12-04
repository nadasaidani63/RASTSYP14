"""Survey the gateway position with a GPS (NMEA) and write config/hardware/gps_anchor.yaml.

The GY-NEO6MV2 is wired to the LoRa dongle, which forwards its $..GGA lines over USB
(stop the gateway launch first, it holds the port):

    ros2 run living_map_hardware gps_anchor_tool --port /dev/ttyUSB0 --baud 115200 --seconds 120 \
        --out ~/RASTSYP14/config/hardware/gps_anchor.yaml --compass-bearing 75

Averages every GGA fix with quality >= 1 for ``--seconds``. ``--compass-bearing`` is the
compass direction the Writer faces at its start (its map +X axis); it is converted to the
ENU ``heading_deg`` the gateway expects (90 - bearing). map_x/map_y are kept from the
existing file (the gateway's place in the Writer map, measured with a tape).
No GPS? Type the coordinates from a phone app into the YAML instead.
"""
from __future__ import annotations

import argparse
import os
import time
from typing import Optional


def nmea_checksum_ok(sentence: str) -> bool:
    if not sentence.startswith("$") or "*" not in sentence:
        return False
    body, _, given = sentence[1:].partition("*")
    value = 0
    for ch in body:
        value ^= ord(ch)
    try:
        return value == int(given[:2], 16)
    except ValueError:
        return False


def _degrees(value: str, hemi: str, width: int) -> float:
    deg = float(value[:width]) + float(value[width:]) / 60.0
    return -deg if hemi in {"S", "W"} else deg


def parse_gga(sentence: str) -> Optional[tuple[float, float, float]]:
    """(lat, lon, alt) of a valid $..GGA fix, else None."""
    sentence = sentence.strip()
    if not nmea_checksum_ok(sentence):
        return None
    fields = sentence.split("*")[0].split(",")
    if not fields[0].endswith("GGA") or len(fields) < 10:
        return None
    if not fields[6] or int(fields[6]) < 1 or not fields[2] or not fields[4]:
        return None
    return _degrees(fields[2], fields[3], 2), _degrees(fields[4], fields[5], 3), float(fields[9] or 0.0)


def heading_from_compass(bearing_deg: float) -> float:
    return (90.0 - bearing_deg + 180.0) % 360.0 - 180.0


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=9600)
    ap.add_argument("--seconds", type=float, default=120.0)
    ap.add_argument("--out", required=True)
    ap.add_argument("--compass-bearing", type=float, default=None)
    args = ap.parse_args(argv)
    import serial  # noqa: PLC0415
    import yaml  # noqa: PLC0415

    fixes = []
    end = time.monotonic() + args.seconds
    with serial.Serial(args.port, args.baud, timeout=1.0) as port:
        while time.monotonic() < end:
            fix = parse_gga(port.readline().decode("ascii", errors="ignore"))
            if fix:
                fixes.append(fix)
                print(f"\r{len(fixes)} fixes  last {fix[0]:.6f}, {fix[1]:.6f}", end="", flush=True)
    print()
    if not fixes:
        raise SystemExit("no GPS fix: go outside / wait for the receiver LED, or type the values by hand")
    data = {}
    if os.path.exists(args.out):
        with open(args.out, encoding="utf-8") as f:
            data = yaml.safe_load(f) or {}
    n = len(fixes)
    data.update({"latitude": round(sum(f[0] for f in fixes) / n, 7), "longitude": round(sum(f[1] for f in fixes) / n, 7),
                 "altitude": round(sum(f[2] for f in fixes) / n, 1)})
    if args.compass_bearing is not None:
        data["heading_deg"] = round(heading_from_compass(args.compass_bearing), 1)
    data.setdefault("map_x", -0.5)
    data.setdefault("map_y", 0.0)
    data.setdefault("frame", "gateway_enu")
    with open(args.out, "w", encoding="utf-8") as f:
        yaml.safe_dump(data, f, sort_keys=False)
    print(f"wrote {args.out}: {data}")


if __name__ == "__main__":
    main()
