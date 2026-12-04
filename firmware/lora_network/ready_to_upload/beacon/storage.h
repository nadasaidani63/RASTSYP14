// storage.h - where the beacon keeps its 33-byte memory so it survives a reset.
//
// The beacon logic only knows this small interface:
//   - on the ESP32: PreferencesStorage (flash, in beacon.ino), from zip 1's beacon_memory.cpp;
//   - on the PC (tests, simulation): MemoryStorage below.
#pragma once
#include <stdint.h>
#include "beacon_frame.h"

class Storage {
 public:
  virtual ~Storage() {}
  virtual bool load(uint8_t frame[FRAME_SIZE]) = 0;        // false = nothing stored
  virtual void save(const uint8_t frame[FRAME_SIZE]) = 0;
  virtual void erase() = 0;
};

// Storage in RAM, for PC tests and the multi-beacon simulation.
class MemoryStorage : public Storage {
 public:
  bool load(uint8_t frame[FRAME_SIZE]) override {
    if (!has_) return false;
    for (size_t i = 0; i < FRAME_SIZE; i++) frame[i] = data_[i];
    return true;
  }
  void save(const uint8_t frame[FRAME_SIZE]) override {
    for (size_t i = 0; i < FRAME_SIZE; i++) data_[i] = frame[i];
    has_ = true;
    saves++;
  }
  void erase() override { has_ = false; }
  uint8_t* raw() { return data_; }   // tests use this to damage the stored bytes
  unsigned long saves = 0;

 private:
  uint8_t data_[FRAME_SIZE] = {};
  bool has_ = false;
};
