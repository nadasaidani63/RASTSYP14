"""Play the Raspberry Pi: build one beacon frame with the project's protocol.py.

Run from the root of the tsyp_RAS_ph1 repository (it only READS that repo):
    python3 -B /path/to/livingmap-lora-firmware/tools/make_frame.py --event fire --x 2 --y 3 \
        --bearing 90 --range 4 --confidence 0.7 --flags standoff

It prints the 33-byte frame as hex. With --type advert|write|resolve it prints the 34-byte
MESSAGE (type byte + frame), ready for the dongle ("TX <hex>") or the beacon's SIMULATE_RX.
Units are the same as in protocol.py's BeaconPacket: metres, degrees (converted
to radians for you), confidence from 0.0 to 1.0.
"""
import argparse
import math
import sys
import time

sys.path.insert(0, "src/living_map_beacons")
try:
    from living_map_beacons import protocol as P
except ImportError:
    sys.exit("protocol.py not found: run this from the root of the tsyp_RAS_ph1 repository")

EVENTS = {"nav": 0, "victim": 1, "gas": 2, "blocked": 3, "fire": 4}
FLAGS = {"junction": P.FLAG_JUNCTION, "relay": P.FLAG_RELAY, "standoff": P.FLAG_STANDOFF,
         "entrance": P.FLAG_ENTRANCE, "spacing": P.FLAG_SPACING, "resolved": P.FLAG_RESOLVED,
         "corridor": P.FLAG_CORRIDOR, "dead_end": P.FLAG_DEAD_END}

a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
a.add_argument("--event", choices=EVENTS, default="nav")
a.add_argument("--flags", nargs="*", choices=FLAGS, default=[], help="role names, e.g. standoff junction")
a.add_argument("--mission", type=int, default=1)
a.add_argument("--beacon", type=int, default=7)
a.add_argument("--seq", type=int, default=1)
a.add_argument("--time", type=int, default=int(time.time()), help="Unix seconds (default: now)")
a.add_argument("--x", type=float, default=0.0, help="metres")
a.add_argument("--y", type=float, default=0.0, help="metres")
a.add_argument("--bearing", type=float, default=0.0, help="degrees, counter-clockwise from +X")
a.add_argument("--range", type=float, default=0.0, help="metres")
a.add_argument("--severity", type=int, default=0)
a.add_argument("--confidence", type=float, default=1.0, help="0.0 to 1.0")
a.add_argument("--prev", type=int, default=0)
a.add_argument("--next", type=int, default=0)
a.add_argument("--ttl", type=int, default=1800, help="seconds")
a.add_argument("--type", choices=["advert", "write", "resolve"],
               help="print a 34-byte message (1 advert, 2 write, 3 resolve)")
args = a.parse_args()

flags = 0
for name in args.flags:
    flags |= FLAGS[name]

packet = P.BeaconPacket(
    flags=flags, mission_id=args.mission, beacon_id=args.beacon, sequence=args.seq,
    timestamp_sec=args.time, x_m=args.x, y_m=args.y, bearing_rad=math.radians(args.bearing),
    range_m=args.range, event_type=EVENTS[args.event], severity=args.severity,
    confidence=args.confidence, previous_beacon_id=args.prev, next_beacon_id=args.next,
    ttl_sec=args.ttl)

try:
    frame = P.encode(packet)  # protocol.py refuses values that do not fit the frame
except ValueError as e:
    sys.exit(f"protocol.py refused this frame: {e}")
if args.type:
    frame = bytes([{"advert": 1, "write": 2, "resolve": 3}[args.type]]) + frame
print(frame.hex(" ").upper())
