// beacon_commands.cpp - see beacon_commands.h. Plain C++.
#include "beacon_commands.h"
#include <stdio.h>
#include "frame_text.h"
#include "hex_text.h"
#include "livingmap_config.h"

static char upperCase(char c) { return (c >= 'a' && c <= 'z') ? (char)(c - 'a' + 'A') : c; }

// True if line starts with the command word (any letter case) followed by end or space.
static bool commandIs(const char* line, const char* word) {
  size_t i = 0;
  for (; word[i] != '\0'; i++) {
    if (upperCase(line[i]) != word[i]) return false;
  }
  return line[i] == '\0' || line[i] == ' ' || line[i] == '\t';
}

void beaconHandleCommand(const char* line, BeaconNode& node, FakeRadio* fakeRadio,
                         unsigned long nowMs, PrintLineFunction print, void* context) {
  char out[300];
  while (*line == ' ' || *line == '\t') line++;
  if (*line == '\0') return;

  if (commandIs(line, "HELP")) {
    print("commands: HELP | SHOW | STATUS | ERASE | SIMULATE_RX <hex> (fake radio only)", context);

  } else if (commandIs(line, "SHOW")) {
    if (node.isBlank()) {
      print("memory: BLANK (waiting for a WRITE)", context);
      return;
    }
    describeFrame(node.memory(), out, sizeof(out));
    print(out, context);
    char hex[2 * FRAME_SIZE + 1];
    bytesToHex(node.memoryBytes(), FRAME_SIZE, hex, sizeof(hex));
    snprintf(out, sizeof(out), "frame bytes: %s", hex);
    print(out, context);

  } else if (commandIs(line, "STATUS")) {
    const BeaconCounters& c = node.counters;
    snprintf(out, sizeof(out),
             "STATUS beacon=%u blank=%d adv=%lu relay=%lu relay_dropped=%lu write=%lu rewrite=%lu "
             "resolve=%lu suspect=%lu link=%lu confirm=%lu refused=%lu duplicate=%lu ignored=%lu invalid=%lu",
             node.isBlank() ? 0u : (unsigned)node.memory().beacon_id, node.isBlank() ? 1 : 0,
             c.advertised, c.relayed, c.relayDropped, c.written, c.rewritten, c.resolved, c.suspected, c.linked,
             c.confirmations, c.refused, c.duplicates, c.ignored, c.invalid);
    print(out, context);
    long nextIn = node.isBlank() ? -1 : (long)(node.nextAdvertMs() - nowMs) / 1000;
    snprintf(out, sizeof(out),
             "STATUS radio=%s freq=%ld sf=%d power=%d advert_period=%lus pending_relays=%d remembered=%d next_advert_in=%lds",
             fakeRadio ? "FAKE" : "Ra-02", LORA_FREQUENCY_HZ, LORA_SPREADING_FACTOR, LORA_TX_POWER_DBM,
             BEACON_ADVERT_PERIOD_MS / 1000, node.pendingRelays(), node.rememberedPairs(nowMs), nextIn);
    print(out, context);

  } else if (commandIs(line, "ERASE")) {
    node.erase();
    print("memory erased: the beacon is blank", context);

  } else if (commandIs(line, "SIMULATE_RX")) {
    if (!fakeRadio) {
      print("SIMULATE_RX only works with the FAKE radio (USE_FAKE_RADIO 1)", context);
      return;
    }
    uint8_t packet[RADIO_MAX_PACKET];
    int n = hexToBytes(line + 11, packet, sizeof(packet));
    if (n <= 0) {
      print("SIMULATE_RX: bad hex", context);
      return;
    }
    fakeRadio->inject(packet, (size_t)n, -70, 9.5f);
    snprintf(out, sizeof(out), "injected %d bytes into the fake radio", n);
    print(out, context);

  } else {
    snprintf(out, sizeof(out), "unknown command: %s (type HELP)", line);
    print(out, context);
  }
}
