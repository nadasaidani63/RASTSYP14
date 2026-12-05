// radio_fake.cpp - the FAKE radio: no hardware, plain C++ (no Arduino calls).
#include "radio.h"

// ---------- the small first-in-first-out queue ----------
bool FakeRadio::Queue::push(const uint8_t* data, size_t length, int rssi, float snr) {
  if (count == QUEUE_SIZE) return false;      // full
  Packet& p = slots[(start + count) % QUEUE_SIZE];
  for (size_t i = 0; i < length; i++) p.data[i] = data[i];
  p.length = length;
  p.rssi = rssi;
  p.snr = snr;
  count++;
  return true;
}

bool FakeRadio::Queue::pop(Packet& out) {
  if (count == 0) return false;               // empty
  out = slots[start];
  start = (start + 1) % QUEUE_SIZE;
  count--;
  return true;
}

// ---------- the fake radio ----------
FakeRadio::FakeRadio(int lossPercent, int rssi, float snr, uint32_t seed)
    : lossPercent_(lossPercent), rssi_(rssi), snr_(snr), random_(seed ? seed : 1) {}

bool FakeRadio::begin() {
  return true;  // a fake radio is always "found"
}

void FakeRadio::clear() {
  rx_.count = 0;
  sentLog_.count = 0;
}

// Simple pseudo-random numbers (xorshift32). Same seed -> same sequence, so tests repeat exactly.
uint32_t FakeRadio::nextRandom() {
  random_ ^= random_ << 13;
  random_ ^= random_ >> 17;
  random_ ^= random_ << 5;
  return random_;
}

bool FakeRadio::send(const uint8_t* data, size_t length) {
  if (length == 0 || length > RADIO_MAX_PACKET) {
    stats.sendRefused++;
    return false;
  }
  stats.sent++;
  if (!sentLog_.push(data, length, 0, 0.0f)) {  // log full: forget the oldest, keep the newest
    Packet dropped;
    sentLog_.pop(dropped);
    sentLog_.push(data, length, 0, 0.0f);
  }

  if (!loopback_) return true;

  // Loopback: lost "in the air"? (a number 0..99 below lossPercent_ means lost)
  if ((int)(nextRandom() % 100) < lossPercent_) {
    lostInAir++;
    return true;  // the sender cannot know: a real radio also reports "sent"
  }
  // Signal quality that wobbles a little, like a real one: RSSI +-3 dB, SNR +-0.5 dB.
  int rssi = rssi_ + (int)(nextRandom() % 7) - 3;
  float snr = snr_ + ((int)(nextRandom() % 11) - 5) / 10.0f;
  if (!rx_.push(data, length, rssi, snr)) lostInAir++;  // nobody read the queue in time
  return true;
}

bool FakeRadio::inject(const uint8_t* data, size_t length, int rssi, float snr) {
  if (length == 0 || length > RADIO_MAX_PACKET) return false;
  return rx_.push(data, length, rssi, snr);
}

size_t FakeRadio::receive(uint8_t* buffer, size_t bufferSize, RxInfo& info) {
  Packet p;
  if (!rx_.pop(p)) return 0;                  // nothing arrived
  if (p.length > bufferSize) {                // the caller's buffer is too small: drop it
    stats.droppedTooLong++;
    return 0;
  }
  for (size_t i = 0; i < p.length; i++) buffer[i] = p.data[i];
  info.rssi = p.rssi;
  info.snr = p.snr;
  stats.received++;
  return p.length;
}

size_t FakeRadio::popSent(uint8_t* buffer, size_t bufferSize) {
  Packet p;
  if (!sentLog_.pop(p) || p.length > bufferSize) return 0;
  for (size_t i = 0; i < p.length; i++) buffer[i] = p.data[i];
  return p.length;
}

#if USE_FAKE_RADIO
// The switch says FAKE: theRadio() is a FakeRadio built from livingmap_config.h.
static FakeRadio fakeRadio(FAKE_LOSS_PERCENT, FAKE_RSSI_DBM, FAKE_SNR_DB, FAKE_RANDOM_SEED);
Radio& theRadio() { return fakeRadio; }
FakeRadio* theFakeRadio() { return &fakeRadio; }
#endif
