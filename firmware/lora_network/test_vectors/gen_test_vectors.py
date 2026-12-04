"""Generate the beacon-frame test vectors from the project's protocol.py.

Run from the root of the tsyp_RAS_ph1 repository:
    python3 gen_test_vectors.py
It prints each example frame as hexadecimal. The C++ code on the ESP32 must
produce exactly the same bytes for the same field values.
"""
import math
import sys

sys.path.insert(0, "src/living_map_beacons")
from living_map_beacons import protocol as P  # noqa: E402

VECTORS = {
    "V1 entrance (navigation)": P.BeaconPacket(
        flags=P.FLAG_ENTRANCE | P.FLAG_CORRIDOR, mission_id=1, beacon_id=1, sequence=1,
        timestamp_sec=1795000000, x_m=0.50, y_m=0.00, bearing_rad=0.0, range_m=1.20,
        event_type=0, severity=0, confidence=1.0, previous_beacon_id=0, next_beacon_id=0, ttl_sec=1800),
    "V2 victim (standoff)": P.BeaconPacket(
        flags=P.FLAG_STANDOFF, mission_id=1, beacon_id=2, sequence=1,
        timestamp_sec=1795000060, x_m=3.25, y_m=1.40, bearing_rad=math.radians(45), range_m=2.0,
        event_type=1, severity=3, confidence=0.9, previous_beacon_id=1, next_beacon_id=0, ttl_sec=3600),
    "V3 gas (negative y and bearing)": P.BeaconPacket(
        flags=P.FLAG_STANDOFF, mission_id=1, beacon_id=3, sequence=1,
        timestamp_sec=1795000120, x_m=5.10, y_m=-1.50, bearing_rad=math.radians(-90), range_m=3.0,
        event_type=2, severity=2, confidence=0.75, previous_beacon_id=2, next_beacon_id=0, ttl_sec=1800),
    "V4 fire": P.BeaconPacket(
        flags=P.FLAG_STANDOFF, mission_id=1, beacon_id=4, sequence=1,
        timestamp_sec=1795000180, x_m=7.80, y_m=0.60, bearing_rad=math.radians(-157.5), range_m=2.5,
        event_type=4, severity=4, confidence=0.8, previous_beacon_id=3, next_beacon_id=0, ttl_sec=900),
}
VECTORS["V5 victim RESOLVED (write-back)"] = P.resolve_update(VECTORS["V2 victim (standoff)"], 1795000600)

for name, packet in VECTORS.items():
    frame = P.encode(packet)
    assert len(frame) == P.FRAME_SIZE == 33 and P.validate_crc(frame)
    print(f"{name}\n  {frame.hex(' ').upper()}\n  decoded: {P.decode(frame)}\n")
