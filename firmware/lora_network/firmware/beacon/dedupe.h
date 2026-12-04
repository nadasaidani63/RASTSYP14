// dedupe.h - "have I already seen this (beacon ID, sequence) recently?" (from zip 1's dedupe.cpp).
//
// Flooding rule (same as the simulation, mesh.py): relay each (beacon ID, sequence) only ONCE.
// The cache forgets a pair DEDUPE_EXPIRY_MS after it was FIRST seen (hearing it again does
// not extend it), so a beacon that keeps advertising the same memory is relayed again
// about once a minute: the gateway gets a refresh, and no frame loops forever.
#pragma once
#include <stdint.h>
#include "livingmap_config.h"

class DedupeCache {
 public:
  void clear();
  bool seen(uint16_t beaconId, uint16_t sequence, unsigned long nowMs);  // true = duplicate
  void remember(uint16_t beaconId, uint16_t sequence, unsigned long nowMs);
  int count(unsigned long nowMs) const;   // pairs still remembered (for STATUS)

 private:
  struct Entry {
    uint16_t beaconId;
    uint16_t sequence;
    unsigned long firstSeenMs;
    bool used;
  };
  Entry entries_[DEDUPE_CAPACITY] = {};
  bool expired(const Entry& e, unsigned long nowMs) const {
    return nowMs - e.firstSeenMs >= DEDUPE_EXPIRY_MS;   // unsigned maths: safe when millis() wraps
  }
};
