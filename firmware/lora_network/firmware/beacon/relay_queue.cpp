// relay_queue.cpp - see relay_queue.h. Plain C++.
#include "relay_queue.h"

// "Is time `a` at or after time `b`?" Safe when millis() wraps around (after ~49 days).
static bool reached(unsigned long nowMs, unsigned long atMs) { return (long)(nowMs - atMs) >= 0; }

void RelayQueue::clear() {
  for (int i = 0; i < RELAY_CAPACITY; i++) jobs_[i].pending = false;
}

bool RelayQueue::schedule(const uint8_t* data, size_t length, unsigned long sendAtMs) {
  if (length == 0 || length > RADIO_MAX_PACKET) return false;
  for (int i = 0; i < RELAY_CAPACITY; i++) {
    Job& j = jobs_[i];
    if (j.pending) continue;
    for (size_t k = 0; k < length; k++) j.data[k] = data[k];   // an exact copy: relayed unchanged
    j.length = length;
    j.sendAtMs = sendAtMs;
    j.pending = true;
    return true;
  }
  return false;   // full: the caller counts it
}

size_t RelayQueue::popDue(unsigned long nowMs, uint8_t* out, size_t outSize) {
  int best = -1;
  for (int i = 0; i < RELAY_CAPACITY; i++) {
    const Job& j = jobs_[i];
    if (!j.pending || !reached(nowMs, j.sendAtMs)) continue;
    if (best < 0 || reached(jobs_[best].sendAtMs, j.sendAtMs)) best = i;   // earliest due first
  }
  if (best < 0) return 0;
  Job& j = jobs_[best];
  j.pending = false;
  if (j.length > outSize) return 0;
  for (size_t k = 0; k < j.length; k++) out[k] = j.data[k];
  return j.length;
}

int RelayQueue::pending() const {
  int n = 0;
  for (int i = 0; i < RELAY_CAPACITY; i++) {
    if (jobs_[i].pending) n++;
  }
  return n;
}
