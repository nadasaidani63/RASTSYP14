// radio.h - the radio "interface": what ANY radio must be able to do.
//
// The rest of the firmware only talks to a Radio. It does not know whether it is
// the fake one (Wokwi, PC) or the real Ra-02. USE_FAKE_RADIO in livingmap_config.h
// decides which one theRadio() gives you.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include "livingmap_config.h"

// How a received packet was heard.
struct RxInfo {
  int rssi;    // signal strength in dBm (negative; closer to 0 = stronger)
  float snr;   // signal-to-noise ratio in dB (higher = cleaner)
};

// Counters every radio keeps (for STATUS commands and debugging).
struct RadioStats {
  unsigned long sent = 0;            // packets transmitted
  unsigned long received = 0;        // packets handed to the firmware
  unsigned long sendRefused = 0;     // send() said no (empty, too long, radio busy)
  unsigned long droppedTooLong = 0;  // received packets longer than the caller's buffer
};

// The interface. "virtual ... = 0" means: every kind of radio MUST write its own version.
class Radio {
 public:
  virtual ~Radio() {}

  // Start the radio. Returns true if it is ready.
  virtual bool begin() = 0;

  // Transmit length bytes. Returns true if they were sent.
  virtual bool send(const uint8_t* data, size_t length) = 0;

  // If a packet has arrived: copy it into buffer, fill info, return its length.
  // If nothing arrived: return 0. Never waits. Call it often (every loop()).
  virtual size_t receive(uint8_t* buffer, size_t bufferSize, RxInfo& info) = 0;

  // A short name for messages: "FAKE" or "Ra-02".
  virtual const char* name() const = 0;

  RadioStats stats;
};

// ---------- The fake radio (plain C++: works in Wokwi and on a PC) ----------
// RECEIVE side: a small queue of packets waiting to be received. Packets get in by
//   - loopback (if on): what this board sends, it hears back itself;
//   - inject(): a test or a debug command pretends another board sent something.
// SEND side: every sent packet is also kept in a small "sent log" so tests can check it.
class FakeRadio : public Radio {
 public:
  FakeRadio(int lossPercent, int rssi, float snr, uint32_t seed);
  bool begin() override;
  bool send(const uint8_t* data, size_t length) override;
  size_t receive(uint8_t* buffer, size_t bufferSize, RxInfo& info) override;
  const char* name() const override { return "FAKE"; }

  void setLossPercent(int lossPercent) { lossPercent_ = lossPercent; }
  void setLoopback(bool on) { loopback_ = on; }   // on by default

  // Pretend a packet arrived from another board. Returns false if the queue is full.
  bool inject(const uint8_t* data, size_t length, int rssi, float snr);

  // Take the oldest packet from the sent log (0 = nothing was sent).
  size_t popSent(uint8_t* buffer, size_t bufferSize);

  void clear();                 // empty both queues (tests start clean)
  unsigned long lostInAir = 0;  // looped-back packets "lost" on purpose or for lack of room

 private:
  static const int QUEUE_SIZE = 8;
  struct Packet {
    uint8_t data[RADIO_MAX_PACKET];
    size_t length;
    int rssi;
    float snr;
  };
  // A tiny first-in-first-out queue, used twice (received packets, sent log).
  struct Queue {
    Packet slots[QUEUE_SIZE];
    int start = 0;   // oldest packet
    int count = 0;   // how many are waiting
    bool push(const uint8_t* data, size_t length, int rssi, float snr);
    bool pop(Packet& out);
  };
  Queue rx_;
  Queue sentLog_;
  bool loopback_ = true;
  int lossPercent_;
  int rssi_;
  float snr_;
  uint32_t random_;   // state of the random number generator
  uint32_t nextRandom();
};

// ---------- The real radio: Ai-Thinker Ra-02 (SX1278) via the "LoRa" library ----------
// Its code (radio_lora.cpp) is only compiled when USE_FAKE_RADIO is 0.
class LoRaRadio : public Radio {
 public:
  bool begin() override;
  bool send(const uint8_t* data, size_t length) override;
  size_t receive(uint8_t* buffer, size_t bufferSize, RxInfo& info) override;
  const char* name() const override { return "Ra-02"; }
};

// The radio chosen by USE_FAKE_RADIO. Use this in sketches: theRadio().send(...)
Radio& theRadio();

// The fake radio, for fake-only features (inject, loopback). nullptr with the real radio.
FakeRadio* theFakeRadio();
