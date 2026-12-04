// dongle_protocol.cpp - the dongle's rules (serial line rules),
// on the shared frame / message / radio libraries. Plain C++: tested with g++ on a PC.
//
// The dongle NEVER changes a packet: it checks it, then sends exactly the bytes it was given.
#include "dongle_protocol.h"
#include <stdio.h>
#include "beacon_frame.h"
#include "hex_text.h"
#include "livingmap_config.h"
#include "message.h"

static char upper(char c) { return (c >= 'a' && c <= 'z') ? (char)(c - 'a' + 'A') : c; }

// True if line starts with the command word (any letter case) followed by end or space.
static bool isCommand(const char* line, const char* word) {
  size_t i = 0;
  for (; word[i] != '\0'; i++) {
    if (upper(line[i]) != word[i]) return false;
  }
  return line[i] == '\0' || line[i] == ' ' || line[i] == '\t';
}

// TX <hex>: the hex must be one 34-byte message = type byte (1, 2 or 3) + valid frame.
static void handleTx(const char* args, Radio& radio, bool radioReady, DongleCounters& c,
                     char* reply, size_t replySize) {
  uint8_t packet[RADIO_MAX_PACKET];
  int n = hexToBytes(args, packet, sizeof(packet));
  const char* error = nullptr;

  if (n < 0) {
    error = "bad_hex";
  } else {
    uint8_t type;
    BeaconFrame frame;               // decoded only to CHECK it; we send the original bytes
    const uint8_t* frameBytes;
    FrameStatus fs;
    MessageStatus ms = parseMessage(packet, (size_t)n, type, frame, frameBytes, fs);
    if (ms == MSG_BAD_LENGTH) error = "bad_length";                     // not 34 bytes
    else if (ms == MSG_BAD_TYPE) error = "bad_type";                    // byte 0 not 1, 2, 3
    else if (ms == MSG_BAD_FRAME) error = (fs == FRAME_BAD_CRC) ? "bad_crc" : "bad_version";
    else if (!radioReady) error = "radio_not_ready";
    else if (!radio.send(packet, (size_t)n)) error = "send_failed";
  }

  if (error) {
    c.txErr++;
    snprintf(reply, replySize, "ERR %s", error);
  } else {
    c.txOk++;
    snprintf(reply, replySize, "OK");
  }
}

static void handleStatus(Radio& radio, bool radioReady, const DongleCounters& c,
                         unsigned long uptimeSeconds, char* reply, size_t replySize) {
  snprintf(reply, replySize,
           "STATUS radio=%s ready=%d freq=%ld sf=%d bw=%ld cr=4/%d sw=0x%02X power=%d "
           "tx=%lu tx_err=%lu rx=%lu uptime=%lus",
           radio.name(), radioReady ? 1 : 0, LORA_FREQUENCY_HZ, LORA_SPREADING_FACTOR,
           LORA_BANDWIDTH_HZ, LORA_CODING_RATE_4_X, LORA_SYNC_WORD, LORA_TX_POWER_DBM,
           c.txOk, c.txErr, c.rx, uptimeSeconds);
}

void dongleHandleLine(const char* line, Radio& radio, bool radioReady, DongleCounters& counters,
                      unsigned long uptimeSeconds, char* reply, size_t replySize) {
  reply[0] = '\0';
  while (*line == ' ' || *line == '\t') line++;   // ignore spaces at the start
  if (*line == '\0') return;                       // empty line: no answer

  if (isCommand(line, "TX")) {
    handleTx(line + 2, radio, radioReady, counters, reply, replySize);
  } else if (isCommand(line, "PING")) {
    snprintf(reply, replySize, "PONG");
  } else if (isCommand(line, "STATUS")) {
    handleStatus(radio, radioReady, counters, uptimeSeconds, reply, replySize);
  } else {
    snprintf(reply, replySize, "ERR unknown_command");
  }
}

void dongleFormatRx(const uint8_t* data, size_t length, const RxInfo& info,
                    char* out, size_t outSize) {
  int pos = snprintf(out, outSize, "RX %d %.2f ", info.rssi, info.snr);
  if (pos < 0 || (size_t)pos >= outSize) return;
  bytesToHex(data, length, out + pos, outSize - pos);
}
