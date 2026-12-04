// message.cpp - split / build the 34-byte message (type byte + frame). Plain C++.
#include "message.h"

MessageStatus parseMessage(const uint8_t* data, size_t length, uint8_t& type,
                           BeaconFrame& frame, const uint8_t*& frameBytes,
                           FrameStatus& frameStatus) {
  frameStatus = FRAME_OK;
  if (length != MESSAGE_SIZE) return MSG_BAD_LENGTH;
  if (data[0] != MSG_ADVERT && data[0] != MSG_WRITE && data[0] != MSG_RESOLVE) return MSG_BAD_TYPE;
  frameStatus = decodeFrame(data + 1, FRAME_SIZE, frame);  // the frame starts at byte 1
  if (frameStatus != FRAME_OK) return MSG_BAD_FRAME;
  type = data[0];
  frameBytes = data + 1;
  return MSG_OK;
}

void buildMessage(uint8_t type, const uint8_t frameBytes[FRAME_SIZE], uint8_t out[MESSAGE_SIZE]) {
  out[0] = type;
  for (size_t i = 0; i < FRAME_SIZE; i++) out[1 + i] = frameBytes[i];
}

const char* messageTypeName(uint8_t type) {
  switch (type) {
    case MSG_ADVERT:  return "ADVERT";
    case MSG_WRITE:   return "WRITE";
    case MSG_RESOLVE: return "RESOLVE";
  }
  return "?";
}

const char* messageStatusName(MessageStatus s) {
  switch (s) {
    case MSG_OK:         return "ok";
    case MSG_BAD_LENGTH: return "bad_length";
    case MSG_BAD_TYPE:   return "bad_type";
    case MSG_BAD_FRAME:  return "bad_frame";
  }
  return "unknown";
}
