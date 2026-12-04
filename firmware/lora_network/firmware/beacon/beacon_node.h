// beacon_node.h - the beacon's brain (from zip 1's beacon_logic.cpp + beacon_memory.cpp,
// with the fixes listed in docs/beacon_firmware.md). Plain C++: no Arduino calls, so the
// same code runs on the ESP32, in the PC tests and in the multi-beacon PC simulation.
//
// What it does with a received 34-byte message (type byte + 33-byte frame):
//   BLANK beacon (just dropped):  WRITE -> becomes its memory. Anything else -> ignored.
//   CONFIGURED beacon, about ITSELF:
//     ADVERT  -> its own frame relayed back by a neighbour: ignored
//     WRITE   -> a newer sequence replaces the memory (the Writer rewrites it);
//                the same bytes again -> re-advertise as the confirmation; older -> ignored
//     RESOLVE -> protocol.py apply_resolve rules; already resolved -> re-advertise unchanged
//   CONFIGURED beacon, about ANOTHER beacon:
//     its "previous" is us (ADVERT or WRITE) -> record it as our "next" (node.py rule)
//     ADVERT  -> relay it once, unchanged, after a random 50-500 ms (duplicate cache 60 s)
//     WRITE / RESOLVE -> not relayed: they are one-hop messages
// Every DEFAULT advertising period (+ random jitter) it advertises its memory.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include "beacon_frame.h"
#include "dedupe.h"
#include "livingmap_config.h"
#include "message.h"
#include "radio.h"
#include "relay_queue.h"
#include "storage.h"

// Counters for STATUS and for the tests.
struct BeaconCounters {
  unsigned long advertised = 0;     // own memory sent
  unsigned long relayed = 0;        // other beacons' ADVERTs re-sent
  unsigned long relayDropped = 0;   // relay queue full
  unsigned long written = 0;        // WRITE accepted while blank
  unsigned long rewritten = 0;      // WRITE with a newer sequence accepted
  unsigned long resolved = 0;       // RESOLVE applied
  unsigned long suspected = 0;      // SUSPECT applied (write-back with confidence 0)
  unsigned long linked = 0;         // "next" beacon recorded
  unsigned long confirmations = 0;  // repeated WRITE / RESOLVE answered by re-advertising
  unsigned long refused = 0;        // WRITE / RESOLVE refused by the rules
  unsigned long duplicates = 0;     // ADVERT already relayed (duplicate cache)
  unsigned long ignored = 0;        // valid but nothing to do (own echo, blank, one-hop)
  unsigned long invalid = 0;        // bad length, bad type, bad CRC, bad version
};

// The beacon writes one line of text per event; the Arduino part prints it on Serial.
typedef void (*BeaconLogFunction)(const char* line, void* context);

class BeaconNode {
 public:
  BeaconNode(Radio& radio, Storage& storage, uint32_t randomSeed);

  void setLog(BeaconLogFunction fn, void* context) { logFn_ = fn; logContext_ = context; }

  void begin(unsigned long nowMs);   // load the memory from storage (if any)
  // One received packet (from the radio). info = RSSI/SNR (only logged).
  void onPacket(const uint8_t* data, size_t length, const RxInfo& info, unsigned long nowMs);
  void tick(unsigned long nowMs);    // send due relays and the due advertisement
  void poll(unsigned long nowMs);    // = read the radio (all waiting packets) + tick()
  void erase();                      // forget the memory: blank again (debug command)

  bool isBlank() const { return !hasMemory_; }
  const BeaconFrame& memory() const { return memory_; }
  const uint8_t* memoryBytes() const { return memoryBytes_; }   // the 33 frame bytes
  unsigned long nextAdvertMs() const { return nextAdvertMs_; }
  int pendingRelays() const { return relays_.pending(); }
  int rememberedPairs(unsigned long nowMs) const { return dedupe_.count(nowMs); }

  BeaconCounters counters;

 private:
  void handleOwn(uint8_t type, const BeaconFrame& frame, const uint8_t* frameBytes, unsigned long nowMs);
  void handleOther(uint8_t type, const BeaconFrame& frame, const uint8_t* message, unsigned long nowMs);
  void adopt(const uint8_t* frameBytes, const BeaconFrame& frame, unsigned long nowMs);
  bool replaceMemory(const BeaconFrame& updated, unsigned long nowMs);  // encode + save + advertise
  void advertiseSoon(unsigned long nowMs);
  void scheduleNextAdvert(unsigned long nowMs);
  void advertiseNow(unsigned long nowMs);
  uint32_t randomBelow(uint32_t limit);   // 0 .. limit-1
  void log(const char* format, ...) __attribute__((format(printf, 2, 3)));

  Radio& radio_;
  Storage& storage_;
  DedupeCache dedupe_;
  RelayQueue relays_;
  bool hasMemory_ = false;
  BeaconFrame memory_ = {};
  uint8_t memoryBytes_[FRAME_SIZE] = {};
  unsigned long nextAdvertMs_ = 0;
  uint32_t random_;
  BeaconLogFunction logFn_ = nullptr;
  void* logContext_ = nullptr;
};
