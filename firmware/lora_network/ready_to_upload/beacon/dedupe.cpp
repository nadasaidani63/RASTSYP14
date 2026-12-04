// dedupe.cpp - see dedupe.h. Plain C++.
#include "dedupe.h"

void DedupeCache::clear() {
  for (int i = 0; i < DEDUPE_CAPACITY; i++) entries_[i].used = false;
}

bool DedupeCache::seen(uint16_t beaconId, uint16_t sequence, unsigned long nowMs) {
  for (int i = 0; i < DEDUPE_CAPACITY; i++) {
    Entry& e = entries_[i];
    if (!e.used) continue;
    if (expired(e, nowMs)) {      // too old: forget it
      e.used = false;
      continue;
    }
    if (e.beaconId == beaconId && e.sequence == sequence) return true;
  }
  return false;
}

void DedupeCache::remember(uint16_t beaconId, uint16_t sequence, unsigned long nowMs) {
  // Use a free (or expired) slot; if the cache is full, replace the OLDEST entry.
  int target = 0;
  unsigned long oldestAge = 0;
  for (int i = 0; i < DEDUPE_CAPACITY; i++) {
    Entry& e = entries_[i];
    if (!e.used || expired(e, nowMs)) {
      target = i;
      break;
    }
    unsigned long age = nowMs - e.firstSeenMs;
    if (age >= oldestAge) {
      oldestAge = age;
      target = i;
    }
  }
  entries_[target] = {beaconId, sequence, nowMs, true};
}

int DedupeCache::count(unsigned long nowMs) const {
  int n = 0;
  for (int i = 0; i < DEDUPE_CAPACITY; i++) {
    if (entries_[i].used && !expired(entries_[i], nowMs)) n++;
  }
  return n;
}
