// beacon_frame.cpp - encode / decode / CRC32 for the LivingMap 33-byte frame
#include "beacon_frame.h"

// ---------- CRC32 (same as Python zlib.crc32) ----------
// Reflected polynomial 0xEDB88320, start value 0xFFFFFFFF, final XOR 0xFFFFFFFF.
uint32_t crc32(const uint8_t* data, size_t len) {
  uint32_t crc = 0xFFFFFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; bit++) {
      if (crc & 1) {
        crc = (crc >> 1) ^ 0xEDB88320;
      } else {
        crc = crc >> 1;
      }
    }
  }
  return crc ^ 0xFFFFFFFF;
}

// ---------- Writing big-endian numbers, one byte at a time ----------
static void put8(uint8_t* buf, size_t& pos, uint8_t v) {
  buf[pos++] = v;
}

static void put16(uint8_t* buf, size_t& pos, uint16_t v) {
  buf[pos++] = (uint8_t)(v >> 8);    // high byte first (big-endian)
  buf[pos++] = (uint8_t)(v & 0xFF);  // then low byte
}

static void put32(uint8_t* buf, size_t& pos, uint32_t v) {
  buf[pos++] = (uint8_t)(v >> 24);
  buf[pos++] = (uint8_t)(v >> 16);
  buf[pos++] = (uint8_t)(v >> 8);
  buf[pos++] = (uint8_t)(v & 0xFF);
}

// ---------- Reading big-endian numbers, one byte at a time ----------
static uint8_t get8(const uint8_t* buf, size_t& pos) {
  return buf[pos++];
}

static uint16_t get16(const uint8_t* buf, size_t& pos) {
  uint16_t v = (uint16_t)((uint16_t)buf[pos] << 8 | buf[pos + 1]);
  pos += 2;
  return v;
}

static uint32_t get32(const uint8_t* buf, size_t& pos) {
  uint32_t v = (uint32_t)buf[pos] << 24 | (uint32_t)buf[pos + 1] << 16 |
               (uint32_t)buf[pos + 2] << 8 | (uint32_t)buf[pos + 3];
  pos += 4;
  return v;
}

// ---------- encode ----------
FrameStatus encodeFrame(const BeaconFrame& f, uint8_t out[FRAME_SIZE]) {
  // Same checks as protocol.py; the other limits are guaranteed by the C++ types.
  if (f.version != PROTOCOL_VERSION) return FRAME_BAD_VERSION;
  if (f.bearing_cdeg < -18000 || f.bearing_cdeg > 18000) return FRAME_BAD_VALUE;
  if (f.confidence_pct > 100) return FRAME_BAD_VALUE;

  size_t pos = 0;
  put8(out, pos, f.version);
  put8(out, pos, f.flags);
  put16(out, pos, f.mission_id);
  put16(out, pos, f.beacon_id);
  put16(out, pos, f.sequence);
  put32(out, pos, f.timestamp);
  put16(out, pos, (uint16_t)f.x_cm);          // signed -> same 16 bits (two's complement)
  put16(out, pos, (uint16_t)f.y_cm);
  put16(out, pos, (uint16_t)f.bearing_cdeg);
  put16(out, pos, f.range_cm);
  put8(out, pos, f.event_type);
  put8(out, pos, f.severity);
  put8(out, pos, f.confidence_pct);
  put16(out, pos, f.previous_id);
  put16(out, pos, f.next_id);
  put16(out, pos, f.ttl_sec);
  // pos is now 29 (CRC_OFFSET): append the CRC of everything written so far
  put32(out, pos, crc32(out, CRC_OFFSET));
  return FRAME_OK;
}

// ---------- decode ----------
FrameStatus decodeFrame(const uint8_t* data, size_t len, BeaconFrame& f) {
  if (len != FRAME_SIZE) return FRAME_BAD_LENGTH;

  size_t pos = CRC_OFFSET;
  uint32_t storedCrc = get32(data, pos);
  if (crc32(data, CRC_OFFSET) != storedCrc) return FRAME_BAD_CRC;

  pos = 0;
  f.version        = get8(data, pos);
  f.flags          = get8(data, pos);
  f.mission_id     = get16(data, pos);
  f.beacon_id      = get16(data, pos);
  f.sequence       = get16(data, pos);
  f.timestamp      = get32(data, pos);
  f.x_cm           = (int16_t)get16(data, pos);  // same 16 bits -> signed again
  f.y_cm           = (int16_t)get16(data, pos);
  f.bearing_cdeg   = (int16_t)get16(data, pos);
  f.range_cm       = get16(data, pos);
  f.event_type     = get8(data, pos);
  f.severity       = get8(data, pos);
  f.confidence_pct = get8(data, pos);
  f.previous_id    = get16(data, pos);
  f.next_id        = get16(data, pos);
  f.ttl_sec        = get16(data, pos);
  f.crc32          = storedCrc;

  if (f.version != PROTOCOL_VERSION) return FRAME_BAD_VERSION;
  return FRAME_OK;
}

// ---------- names for printing ----------
const char* frameStatusName(FrameStatus s) {
  switch (s) {
    case FRAME_OK:          return "OK";
    case FRAME_BAD_LENGTH:  return "rejected: bad length";
    case FRAME_BAD_CRC:     return "rejected: CRC mismatch";
    case FRAME_BAD_VERSION: return "rejected: wrong version";
    case FRAME_BAD_VALUE:   return "rejected: value out of range";
  }
  return "unknown";
}

const char* eventTypeName(uint8_t eventType) {
  switch (eventType) {
    case 0: return "NAV";
    case 1: return "VICTIM";
    case 2: return "GAS";
    case 3: return "BLOCKED PATH";
    case 4: return "FIRE";
  }
  return "UNKNOWN";
}
