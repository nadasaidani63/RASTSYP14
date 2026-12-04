// message.h - what travels on air: 1 message-type byte + the unchanged 33-byte frame.
//
//   byte 0      message type (below)
//   bytes 1-33  the 33-byte LivingMap frame v2, exactly as protocol.py encodes it
//
// The type values live ONLY here (and in living_map_lora/messages.py, which must match).
#pragma once
#include <stdint.h>
#include <stddef.h>
#include "beacon_frame.h"

const uint8_t MSG_ADVERT  = 1;  // a beacon repeats its memory (relayed by other beacons)
const uint8_t MSG_WRITE   = 2;  // the Writer gives a beacon its memory (blank beacon, or a rewrite)
const uint8_t MSG_RESOLVE = 3;  // an Executor asks a beacon to mark its event RESOLVED

const size_t MESSAGE_SIZE = 1 + FRAME_SIZE;  // 34 bytes on air

enum MessageStatus {
  MSG_OK = 0,
  MSG_BAD_LENGTH,  // not exactly 34 bytes
  MSG_BAD_TYPE,    // byte 0 is not 1, 2 or 3
  MSG_BAD_FRAME    // the 33-byte frame failed decodeFrame (CRC or version): see frameStatus
};

// Checks and splits a received packet. On MSG_OK, type and frame are filled and
// frameBytes points to the 33 frame bytes inside data.
MessageStatus parseMessage(const uint8_t* data, size_t length, uint8_t& type,
                           BeaconFrame& frame, const uint8_t*& frameBytes,
                           FrameStatus& frameStatus);

// Builds a 34-byte message from a type and 33 frame bytes (copied unchanged).
void buildMessage(uint8_t type, const uint8_t frameBytes[FRAME_SIZE], uint8_t out[MESSAGE_SIZE]);

const char* messageTypeName(uint8_t type);        // "ADVERT", "WRITE", "RESOLVE", "?"
const char* messageStatusName(MessageStatus s);   // "bad_length", ...
