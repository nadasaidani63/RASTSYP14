"""Translate a decoded beacon frame into the command post's memory record.

This is the gateway's TRANSLATE role, kept free of ROS so the same code runs in
the ROS gateway node, in the standalone simulator and in the tests.
"""
from __future__ import annotations

import math
import time

from living_map_beacons.protocol import FLAG_STANDOFF, BeaconPacket, roles, target_position

from .coordinate import map_bearing_to_compass, map_to_wgs84

EVENT_NAMES = {1: "VICTIM", 2: "GAS_HAZARD", 3: "BLOCKED_PATH", 4: "FIRE"}

DEFAULT_ANCHOR = {
    "latitude": 36.8065,
    "longitude": 10.1815,
    "altitude": 10.0,
    "heading_deg": 0.0,
    "map_x": 4.4,      # simulated gateway in the arena home room (config/gps_anchor.yaml)
    "map_y": -5.2,
}


def gps(anchor: dict, x: float, y: float) -> dict:
    lat, lon = map_to_wgs84(x, y, anchor["latitude"], anchor["longitude"], anchor.get("heading_deg", 0.0),
                            anchor.get("map_x", 0.0), anchor.get("map_y", 0.0))
    return {"lat": round(lat, 7), "lon": round(lon, 7)}


def memory_from_packet(packet: BeaconPacket, anchor: dict, now: float | None = None) -> dict:
    """Build the JSON memory the gateway forwards for one CRC-valid frame."""
    now = time.time() if now is None else now
    target_x, target_y = target_position(packet)
    compass, point = map_bearing_to_compass(packet.bearing_rad, anchor.get("heading_deg", 0.0))
    guidance = None
    if packet.range_m > 0:
        to = (EVENT_NAMES.get(packet.event_type, "EVENT").replace("_", " ").lower()
              if packet.flags & FLAG_STANDOFF else
              (f"B{packet.next_beacon_id:03d}" if packet.next_beacon_id else "next beacon"))
        guidance = {"bearing_deg": round(math.degrees(packet.bearing_rad), 1),
                    "compass_deg": round(compass, 1), "compass": point,
                    "range_m": round(packet.range_m, 2), "to": to}
    memory = {
        "beacon_id": packet.beacon_id,
        "mission_id": packet.mission_id,
        "sequence": packet.sequence,
        "roles": roles(packet.flags),
        "x": round(packet.x_m, 2),
        "y": round(packet.y_m, 2),
        "event_type": packet.event_type,
        "severity": packet.severity,
        "previous_beacon_id": packet.previous_beacon_id,
        "next_beacon_id": packet.next_beacon_id,
        "guidance": guidance,
        "confidence": packet.confidence,
        "written_at": packet.timestamp_sec,
        "ttl_sec": packet.ttl_sec,
        "age_s": round(max(0.0, now - packet.timestamp_sec), 1),
        "freshness": "FRESH",
        # GPS of the WHAT: the event itself for standoff beacons.
        "gps": gps(anchor, target_x, target_y),
    }
    if (target_x, target_y) != (packet.x_m, packet.y_m):
        memory.update(target_x=round(target_x, 2), target_y=round(target_y, 2),
                      beacon_gps=gps(anchor, packet.x_m, packet.y_m))
    return memory
