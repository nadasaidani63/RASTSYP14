// beacon_rules.cpp - see beacon_rules.h. Plain C++ (no Arduino calls).
#include "beacon_rules.h"
#include <math.h>

static const double PI_PYTHON = 3.141592653589793238462643383279502884;  // CPython's Py_MATH_PI

bool sequenceIsNewer(uint16_t candidate, uint16_t current) {
  // Example: candidate 1, current 65535 -> difference 2 (newer); candidate 5, current 9 -> -4 (older).
  return (int16_t)(uint16_t)(candidate - current) > 0;
}

ResolveResult applyResolve(const BeaconFrame& stored, const BeaconFrame& request, BeaconFrame& updated) {
  updated = stored;
  // node.py on_beacon_write: an already resolved memory is not changed again.
  if (stored.flags & FLAG_RESOLVED) return RESOLVE_ALREADY_DONE;
  // protocol.py apply_resolve: the same checks, in the same order.
  if (stored.event_type == 0) return RESOLVE_REFUSED_NAVIGATION;
  bool sameMemory = request.mission_id == stored.mission_id &&
                    request.beacon_id == stored.beacon_id &&
                    request.event_type == stored.event_type &&
                    request.x_cm == stored.x_cm &&       // "position at wire precision":
                    request.y_cm == stored.y_cm;         // our frames already hold centimetres
  if (!sameMemory) return RESOLVE_REFUSED_MISMATCH;

  // New sequence = max(stored, request) + 1, like node.py (a plain max, as in Python),
  // and the newest of the two timestamps. Used by RESOLVE and SUSPECT alike.
  uint16_t highest = (request.sequence > stored.sequence) ? request.sequence : stored.sequence;
  uint16_t newSequence = (uint16_t)(highest + 1);            // wraps 65535 -> 0
  uint32_t newTimestamp = (request.timestamp > stored.timestamp) ? request.timestamp : stored.timestamp;

  if (request.flags & FLAG_RESOLVED) {
    // The beacon marks ITS OWN copy: a robot can never move, re-type or truncate a memory.
    updated.flags = (uint8_t)(stored.flags | FLAG_RESOLVED);
    updated.sequence = newSequence;
    updated.timestamp = newTimestamp;
    return RESOLVE_DONE;
  }

  if (request.confidence_pct == 0) {
    // SUSPECT (docs/beacon_protocol.md, section 6): a robot's own sensors contradict this
    // memory. It sends the memory with confidence 0 under a new sequence number; the beacon
    // applies it with the same identity checks as RESOLVED and changes only ITS OWN
    // confidence. Every reader treats confidence 0 as SUSPECT.
    if (stored.confidence_pct == 0) return RESOLVE_ALREADY_SUSPECT;
    updated.confidence_pct = 0;
    updated.sequence = newSequence;
    updated.timestamp = newTimestamp;
    return RESOLVE_SUSPECT_DONE;
  }

  return RESOLVE_REFUSED_NO_FLAG;
}

// Python's  a % b  for decimals (the result takes the sign of b). C's fmod() takes the
// sign of a, which would put negative bearings in the wrong place. CPython's own algorithm.
static double pythonMod(double a, double b) {
  double m = fmod(a, b);
  if (m != 0.0) {
    if ((b < 0.0) != (m < 0.0)) m += b;
  } else {
    m = copysign(0.0, b);
  }
  return m;
}

void guidance(int16_t fromX, int16_t fromY, int16_t toX, int16_t toY,
              int16_t& bearingCdeg, uint16_t& rangeCm) {
  // protocol.py decodes cm into metres (x / 100.0) and computes in metres: we do the same,
  // so the floating-point steps (and therefore the rounding) are identical.
  double dx = toX / 100.0 - fromX / 100.0;
  double dy = toY / 100.0 - fromY / 100.0;
  double bearingRad = atan2(dy, dx);
  double rangeM = hypot(dx, dy);
  if (rangeM > 655.35) rangeM = 655.35;                      // MAX_RANGE_M in protocol.py

  // encode(): bearing_deg = ((degrees(b) + 180) % 360) - 180, then round(x * 100).
  double degrees = bearingRad * (180.0 / PI_PYTHON);  // math.degrees()
  double bearingDeg = pythonMod(degrees + 180.0, 360.0) - 180.0;
  bearingCdeg = (int16_t)lrint(bearingDeg * 100.0);         // lrint = round half to even, like Python
  rangeCm = (uint16_t)lrint(rangeM * 100.0);
}

bool linkNext(const BeaconFrame& stored, const BeaconFrame& newcomer, BeaconFrame& updated) {
  updated = stored;
  if (stored.next_id == newcomer.beacon_id) return false;   // already linked: nothing to do
  updated.next_id = newcomer.beacon_id;
  if (!(stored.flags & FLAG_STANDOFF)) {                      // navigation: point the way on
    guidance(stored.x_cm, stored.y_cm, newcomer.x_cm, newcomer.y_cm,
             updated.bearing_cdeg, updated.range_cm);
  }
  updated.sequence = (uint16_t)(stored.sequence + 1);         // wraps 65535 -> 0
  return true;
}

const char* resolveResultName(ResolveResult r) {
  switch (r) {
    case RESOLVE_DONE:               return "resolved";
    case RESOLVE_ALREADY_DONE:       return "already resolved";
    case RESOLVE_REFUSED_NAVIGATION: return "refused: navigation beacon has no event";
    case RESOLVE_REFUSED_MISMATCH:   return "refused: not the same memory (mission/event/position)";
    case RESOLVE_REFUSED_NO_FLAG:    return "refused: request has neither the RESOLVED flag nor confidence 0";
    case RESOLVE_SUSPECT_DONE:       return "marked SUSPECT";
    case RESOLVE_ALREADY_SUSPECT:    return "already SUSPECT";
  }
  return "unknown";
}
