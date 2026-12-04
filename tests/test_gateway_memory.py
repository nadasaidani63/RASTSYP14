"""The gateway's frame -> memory translation, shared by the ROS node and the standalone simulator."""
import math

from living_map_beacons.protocol import FLAG_STANDOFF, BeaconPacket, decode, encode, guidance
from living_map_gateway.memory import DEFAULT_ANCHOR, memory_from_packet


def test_standoff_memory_locates_the_event_and_its_gps():
    bearing, distance = guidance((4.0, -2.0), (6.0, -2.0))
    packet = decode(encode(BeaconPacket(flags=FLAG_STANDOFF, beacon_id=7, sequence=3, timestamp_sec=1000,
                                        x_m=4.0, y_m=-2.0, bearing_rad=bearing, range_m=distance,
                                        event_type=1, severity=4, confidence=0.9, ttl_sec=3600)))
    memory = memory_from_packet(packet, DEFAULT_ANCHOR, now=1030.0)
    assert memory["roles"] == ["STANDOFF"]
    assert math.isclose(memory["target_x"], 6.0, abs_tol=0.02) and math.isclose(memory["target_y"], -2.0, abs_tol=0.02)
    assert memory["guidance"]["to"] == "victim" and memory["guidance"]["range_m"] == 2.0
    assert memory["age_s"] == 30.0 and memory["freshness"] == "FRESH"
    assert memory["gps"] != memory["beacon_gps"]  # GPS of the WHAT, not of the beacon


def test_navigation_memory_points_to_the_next_beacon():
    bearing, distance = guidance((0.0, 0.0), (3.0, 0.0))
    packet = decode(encode(BeaconPacket(beacon_id=1, next_beacon_id=2, bearing_rad=bearing, range_m=distance)))
    memory = memory_from_packet(packet, DEFAULT_ANCHOR, now=0.0)
    assert memory["guidance"]["to"] == "B002"
    assert "target_x" not in memory
