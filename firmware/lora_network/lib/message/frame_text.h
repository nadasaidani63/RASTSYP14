// frame_text.h - a frame in words, for debug output. Plain C++.
//   "B002 VICTIM (RESOLVED), 2.00 m away, 90 % sure | at (3.25, 1.40) m, bearing 45.00 deg |
//    seq 2, prev B001, next B000, ttl 3600 s, flags 0x24 STANDOFF+RESOLVED"
#pragma once
#include <stddef.h>
#include "beacon_frame.h"

void describeFrame(const BeaconFrame& f, char* out, size_t outSize);
