// beacon_rules.h - the beacon's update rules, the same rules as the Python protocol (plain C++).
//
//   applyResolve : protocol.py apply_resolve   (+ node.py: "already resolved -> re-advertise")
//                  + SUSPECT (docs/beacon_protocol.md section 6):
//                  same write-back path, request with confidence 0 -> own confidence set to 0
//   linkNext     : node.py _link_predecessor   (with protocol.py guidance)
//   guidance     : protocol.py guidance, rounded exactly like protocol.py encode
// Checked byte for byte against Python by test/beacon/test_beacon.cpp (rule_vectors.h).
#pragma once
#include <stdint.h>
#include "beacon_frame.h"

// Is sequence number `candidate` newer than `current`? Sequence numbers wrap around
// (65535 -> 0), so "newer" means "less than half the circle ahead" (serial-number rule).
bool sequenceIsNewer(uint16_t candidate, uint16_t current);

enum ResolveResult {
  RESOLVE_DONE = 0,          // memory updated: flags |= RESOLVED, new sequence, newest timestamp
  RESOLVE_ALREADY_DONE,      // already resolved: memory unchanged (re-advertise it as the confirmation)
  RESOLVE_REFUSED_NAVIGATION,// navigation beacons (event type 0) have no event to resolve
  RESOLVE_REFUSED_MISMATCH,  // mission, beacon, event type or position (cm) differ
  RESOLVE_REFUSED_NO_FLAG,   // neither the RESOLVED flag nor confidence 0 (SUSPECT)
  RESOLVE_SUSPECT_DONE,      // memory updated: confidence = 0 (SUSPECT), new sequence, newest timestamp
  RESOLVE_ALREADY_SUSPECT    // already SUSPECT: memory unchanged (re-advertise it as the confirmation)
};

// stored = this beacon's memory, request = the frame of a write-back (type 3) message.
//   request carries RESOLVED      -> RESOLVE (the event was dealt with)
//   request has confidence 0      -> SUSPECT (a robot's sensors contradict the memory)
// Both use the same identity checks. On RESOLVE_DONE or RESOLVE_SUSPECT_DONE, `updated`
// holds the new memory (encode it to get its new CRC).
ResolveResult applyResolve(const BeaconFrame& stored, const BeaconFrame& request, BeaconFrame& updated);

// A newcomer beacon names us as its "previous": record it as our "next".
// Navigation beacons also point their guidance vector (bearing, range) at the newcomer;
// standoff (event) beacons keep pointing at their event. Returns false if nothing changes
// (we already point to this newcomer).
bool linkNext(const BeaconFrame& stored, const BeaconFrame& newcomer, BeaconFrame& updated);

// Bearing (centi-degrees, -18000..18000) and range (cm, max 65535) from one point to
// another, both in cm: protocol.py guidance() followed by encode()'s rounding.
void guidance(int16_t fromX, int16_t fromY, int16_t toX, int16_t toY,
              int16_t& bearingCdeg, uint16_t& rangeCm);

const char* resolveResultName(ResolveResult r);
