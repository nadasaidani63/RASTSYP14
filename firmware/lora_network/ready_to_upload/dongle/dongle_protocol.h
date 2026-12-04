// dongle_protocol.h - the USB line protocol of the dongle (plain C++, no Arduino calls).
//
// The Raspberry Pi (or a laptop) and the dongle exchange TEXT LINES over USB, one per line:
//   Pi -> dongle:  "TX <hex>"   send these bytes by radio
//                  "PING"       are you alive?
//                  "STATUS"     settings and counters
//   dongle -> Pi:  "OK" | "ERR <reason>" | "PONG" | "STATUS ..." |
//                  "RX <rssi> <snr> <hex>"   (a packet heard by the radio)
//                  "# ..."      comment for humans: programs must ignore these lines
// Full description: docs/dongle_protocol.md
#pragma once
#include <stddef.h>
#include <stdint.h>
#include "radio.h"

const size_t DONGLE_LINE_MAX = 256;  // longest line in or out (with the end marker)

struct DongleCounters {
  unsigned long txOk = 0;   // TX lines sent by radio
  unsigned long txErr = 0;  // TX lines refused (bad hex, length, CRC, ...)
  unsigned long rx = 0;     // RX lines sent to the Pi
};

// Handle one line from the Pi. Writes the answer (without newline) into reply.
//   radioReady: false if the radio did not start (TX is then refused).
//   uptimeSeconds: only used by STATUS.
void dongleHandleLine(const char* line, Radio& radio, bool radioReady, DongleCounters& counters,
                      unsigned long uptimeSeconds, char* reply, size_t replySize);

// Build the line "RX <rssi> <snr> <hex>" for a packet the radio received.
void dongleFormatRx(const uint8_t* data, size_t length, const RxInfo& info,
                    char* out, size_t outSize);
