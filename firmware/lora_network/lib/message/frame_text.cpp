// frame_text.cpp - see frame_text.h
#include "frame_text.h"
#include <stdio.h>

// 325 -> "3.25", -150 -> "-1.50", -5 -> "-0.05" (hundredths printed as a decimal number)
static void centi(long v, char* out, size_t outSize) {
  const char* sign = (v < 0) ? "-" : "";
  if (v < 0) v = -v;
  snprintf(out, outSize, "%s%ld.%02ld", sign, v / 100, v % 100);
}

void describeFrame(const BeaconFrame& f, char* out, size_t outSize) {
  static const char* ROLE_NAMES[8] = {"JUNCTION", "RELAY", "STANDOFF", "ENTRANCE",
                                      "BREADCRUMB", "RESOLVED", "CORRIDOR", "DEAD_END"};
  char range[12], x[12], y[12], bearing[12], roles[90] = "";
  centi(f.range_cm, range, sizeof(range));
  centi(f.x_cm, x, sizeof(x));
  centi(f.y_cm, y, sizeof(y));
  centi(f.bearing_cdeg, bearing, sizeof(bearing));
  size_t used = 0;
  for (int bit = 0; bit < 8; bit++) {               // flag bit 0 = JUNCTION ... bit 7 = DEAD_END
    if (f.flags & (1 << bit)) {
      int n = snprintf(roles + used, sizeof(roles) - used, "%s%s", used ? "+" : " ", ROLE_NAMES[bit]);
      if (n > 0 && used + (size_t)n < sizeof(roles)) used += (size_t)n;
    }
  }
  snprintf(out, outSize,
           "B%03u %s%s, %s m away, %u %% sure | at (%s, %s) m, bearing %s deg | "
           "seq %u, prev B%03u, next B%03u, ttl %u s, flags 0x%02X%s",
           (unsigned)f.beacon_id, eventTypeName(f.event_type),
           (f.flags & FLAG_RESOLVED) ? " (RESOLVED)" : "", range, (unsigned)f.confidence_pct,
           x, y, bearing, (unsigned)f.sequence, (unsigned)f.previous_id, (unsigned)f.next_id,
           (unsigned)f.ttl_sec, (unsigned)f.flags, roles);
}
