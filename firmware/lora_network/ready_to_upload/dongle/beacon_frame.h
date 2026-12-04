// beacon_frame.h - LivingMap beacon frame v2 (33 bytes), C++ port of protocol.py
//
// Wire layout (big-endian, "!BBHHHIhhhHBBBHHHI" in Python):
//  byte  0      version          uint8   (always 2)
//  byte  1      flags            uint8   (role bits)
//  bytes 2-3    mission_id       uint16
//  bytes 4-5    beacon_id        uint16
//  bytes 6-7    sequence         uint16
//  bytes 8-11   timestamp        uint32  (Unix seconds)
//  bytes 12-13  x_cm             int16   (centimetres)
//  bytes 14-15  y_cm             int16   (centimetres)
//  bytes 16-17  bearing_cdeg     int16   (centi-degrees, -18000..18000)
//  bytes 18-19  range_cm         uint16  (centimetres)
//  byte  20     event_type       uint8   (0 NAV,1 VICTIM,2 GAS,3 BLOCKED PATH,4 FIRE)
//  byte  21     severity         uint8
//  byte  22     confidence_pct   uint8   (0..100)
//  bytes 23-24  previous_id      uint16
//  bytes 25-26  next_id          uint16
//  bytes 27-28  ttl_sec          uint16
//  bytes 29-32  crc32            uint32  (zlib CRC32 of bytes 0-28)
#pragma once
#include <stdint.h>
#include <stddef.h>

const uint8_t PROTOCOL_VERSION = 2;
const size_t FRAME_SIZE = 33;
const size_t CRC_OFFSET = 29;  // the CRC covers bytes 0..28 and sits in 29..32

// Role flags (same bits as protocol.py)
const uint8_t FLAG_JUNCTION = 0x01;
const uint8_t FLAG_RELAY    = 0x02;
const uint8_t FLAG_STANDOFF = 0x04;
const uint8_t FLAG_ENTRANCE = 0x08;
const uint8_t FLAG_SPACING  = 0x10;
const uint8_t FLAG_RESOLVED = 0x20;
const uint8_t FLAG_CORRIDOR = 0x40;
const uint8_t FLAG_DEAD_END = 0x80;

// One beacon memory, stored exactly as the integers that travel on the wire.
// (Python's encode() turns metres -> cm, radians -> centi-degrees,
//  0.0-1.0 -> percent; here the caller already holds those integers.)
struct BeaconFrame {
  uint8_t  version;
  uint8_t  flags;
  uint16_t mission_id;
  uint16_t beacon_id;
  uint16_t sequence;
  uint32_t timestamp;
  int16_t  x_cm;
  int16_t  y_cm;
  int16_t  bearing_cdeg;
  uint16_t range_cm;
  uint8_t  event_type;
  uint8_t  severity;
  uint8_t  confidence_pct;
  uint16_t previous_id;
  uint16_t next_id;
  uint16_t ttl_sec;
  uint32_t crc32;   // filled in by decodeFrame; ignored by encodeFrame
};

enum FrameStatus {
  FRAME_OK = 0,
  FRAME_BAD_LENGTH,   // not exactly 33 bytes
  FRAME_BAD_CRC,      // bytes 29-32 do not match the CRC of bytes 0-28
  FRAME_BAD_VERSION,  // CRC fine but version is not 2
  FRAME_BAD_VALUE     // encode only: bearing or confidence out of range
};

// CRC-32 identical to Python's zlib.crc32(data) & 0xFFFFFFFF
uint32_t crc32(const uint8_t* data, size_t len);

// Writes 33 bytes into out[]. Returns FRAME_OK, or an error and writes nothing.
FrameStatus encodeFrame(const BeaconFrame& frame, uint8_t out[FRAME_SIZE]);

// Reads len bytes into frame. Returns FRAME_OK, or an error.
FrameStatus decodeFrame(const uint8_t* data, size_t len, BeaconFrame& frame);

// Short text for a status ("OK", "bad length", ...)
const char* frameStatusName(FrameStatus s);

// Event type name ("NAV", "VICTIM", ...)
const char* eventTypeName(uint8_t eventType);
