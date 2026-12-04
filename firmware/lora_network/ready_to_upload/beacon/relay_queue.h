// relay_queue.h - messages waiting for their (random) relay time (from zip 1's relay.cpp).
//
// A beacon that hears a new ADVERT does not re-send it at once: it waits a random
// 50-500 ms, so two beacons that heard the same packet rarely transmit at the same instant.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include "livingmap_config.h"

class RelayQueue {
 public:
  void clear();
  // Keep a copy of the message, to send at sendAtMs. Returns false if the queue is full.
  bool schedule(const uint8_t* data, size_t length, unsigned long sendAtMs);
  // If a message is due, copy it to out and return its length (the earliest due first).
  size_t popDue(unsigned long nowMs, uint8_t* out, size_t outSize);
  int pending() const;

 private:
  struct Job {
    uint8_t data[RADIO_MAX_PACKET];
    size_t length;
    unsigned long sendAtMs;
    bool pending;
  };
  Job jobs_[RELAY_CAPACITY] = {};
};
