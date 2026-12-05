// writer_test.ino - LivingMap: a WRITER test board (stand-in for the Writer robot, no Pi or ROS needed).
//
// Upload this to the ONE ESP32 that plays the Writer. The 4 beacons get beacon.ino.
// Open the Serial Monitor (115200 baud, "New Line") and type:
//
//   LIST          show the 4 beacon memories stored below (MAP table)
//   WRITE 2       give beacon 2's memory to the blank beacon next to you, wait for its
//                 confirmation (its first ADVERT), resend up to 5 times if needed
//   RESOLVE 2     Executor write-back: ask beacon 2 to mark its event RESOLVED
//   SUSPECT 2     Executor write-back: ask beacon 2 to set its confidence to 0
//   HELP          this list
//
// It also prints every packet it hears, in words, so it doubles as a "gateway" screen.
// And it still understands the dongle lines (TX <hex>, PING, STATUS): the real Writer
// Raspberry Pi can use this same board later without a new upload.
//
// Files: writer.ino + dongle_protocol, message, hex_text, frame_text, beacon_frame,
//        radio, livingmap_config (gathered by tools/bundle_sketch.py writer_test)
#include <Arduino.h>
#include "livingmap_config.h"
#include "radio.h"
#include "message.h"
#include "hex_text.h"
#include "frame_text.h"
#include "dongle_protocol.h"

// ======================= THE MAP: EDIT THIS TABLE FOR YOUR ARENA =============================
// One line per beacon, in the order the Writer drops them. Positions in CENTIMETRES from
// the arena entrance. Event: 0 NAV, 1 VICTIM, 2 GAS, 3 BLOCKED PATH, 4 FIRE.
// "prev" = the beacon dropped just before (0 for the first one): that is how the chain
// B1 -> B2 -> B3 -> B4 is built (each beacon learns its "next" by itself).
struct MapEntry {
  uint16_t id; uint8_t flags; int16_t x_cm; int16_t y_cm; int16_t bearing_cdeg; uint16_t range_cm;
  uint8_t event; uint8_t severity; uint8_t confidence; uint16_t prev; uint16_t ttl_sec;
  const char* name;
};
const uint16_t MISSION_ID = 1;
MapEntry MAP[] = {
  // id  flags                         x     y    bearing range event sev conf prev  ttl   name
  {  1, FLAG_ENTRANCE | FLAG_CORRIDOR,  50,    0,      0,  120,   0,   0, 100,   0, 1800, "entrance (navigation)" },
  {  2, FLAG_STANDOFF,                 325,  140,   4500,  200,   1,   3,  90,   1, 3600, "victim" },
  {  3, FLAG_STANDOFF,                 510, -150,  -9000,  300,   2,   2,  75,   2, 1800, "gas" },
  {  4, FLAG_STANDOFF,                 780,   60, -15750,  250,   4,   4,  80,   3,  900, "fire" },
};
const int MAP_COUNT = sizeof(MAP) / sizeof(MAP[0]);
const uint32_t BASE_TIME = 1795000000UL;   // no clock on the ESP32: fixed time + seconds since start
// ==============================================================================================

const int TRIES = 5;                       // how many times WRITE / RESOLVE is sent
const unsigned long WAIT_MS = 2000;        // how long to wait for the confirmation each time

char line[DONGLE_LINE_MAX];
size_t lineLength = 0;
DongleCounters counters;
bool radioReady = false;
unsigned long startMs = 0;

const MapEntry* findEntry(int id) {
  for (int i = 0; i < MAP_COUNT; i++) if (MAP[i].id == id) return &MAP[i];
  return nullptr;
}

BeaconFrame frameFor(const MapEntry& e) {
  BeaconFrame f = {};
  f.version = PROTOCOL_VERSION;  f.flags = e.flags;        f.mission_id = MISSION_ID;
  f.beacon_id = e.id;            f.sequence = 1;
  f.timestamp = BASE_TIME + (millis() - startMs) / 1000UL;
  f.x_cm = e.x_cm;  f.y_cm = e.y_cm;  f.bearing_cdeg = e.bearing_cdeg;  f.range_cm = e.range_cm;
  f.event_type = e.event;  f.severity = e.severity;  f.confidence_pct = e.confidence;
  f.previous_id = e.prev;  f.next_id = 0;  f.ttl_sec = e.ttl_sec;
  return f;
}

// Print one received packet: the machine line (RX ...) and a line in words for humans.
// Returns true (and fills `heard`) if it is a valid ADVERT.
bool showPacket(const uint8_t* data, size_t length, const RxInfo& info, BeaconFrame& heard) {
  char out[DONGLE_LINE_MAX];
  dongleFormatRx(data, length, info, out, sizeof(out));
  Serial.println(out);
  counters.rx++;
  uint8_t type; const uint8_t* frameBytes; FrameStatus fs;
  MessageStatus ms = parseMessage(data, length, type, heard, frameBytes, fs);
  if (ms != MSG_OK) {
    Serial.printf("#   (not a LivingMap message: %s)\n", messageStatusName(ms));
    return false;
  }
  char text[240];
  describeFrame(heard, text, sizeof(text));
  Serial.printf("#   %s  %s\n", messageTypeName(type), text);
  return type == MSG_ADVERT;
}

void pollRadio() {
  if (!radioReady) return;
  uint8_t packet[RADIO_MAX_PACKET]; RxInfo info; BeaconFrame f;
  size_t n = theRadio().receive(packet, sizeof(packet), info);
  if (n > 0) showPacket(packet, n, info, f);
}

// Send `type` + frame, then wait for an ADVERT of the same beacon that passes `ok`.
// Resend up to TRIES times. Everything heard meanwhile is printed.
bool sendAndConfirm(uint8_t type, const BeaconFrame& request, bool (*ok)(const BeaconFrame&, const BeaconFrame&)) {
  uint8_t frameBytes[FRAME_SIZE], message[MESSAGE_SIZE];
  if (encodeFrame(request, frameBytes) != FRAME_OK) { Serial.println("# ERROR: bad values in the MAP table"); return false; }
  buildMessage(type, frameBytes, message);
  for (int attempt = 1; attempt <= TRIES; attempt++) {
    bool sent = theRadio().send(message, MESSAGE_SIZE);
    Serial.printf("# %s B%03u sent (try %d/%d)%s\n", messageTypeName(type), (unsigned)request.beacon_id,
                  attempt, TRIES, sent ? "" : "  -- radio refused, retrying");
    unsigned long until = millis() + WAIT_MS;
    while ((long)(until - millis()) > 0) {
      uint8_t packet[RADIO_MAX_PACKET]; RxInfo info; BeaconFrame heard;
      size_t n = theRadio().receive(packet, sizeof(packet), info);
      if (n > 0 && showPacket(packet, n, info, heard) &&
          heard.beacon_id == request.beacon_id && ok(request, heard)) {
        Serial.printf("# >>> CONFIRMED: beacon B%03u answered (RSSI %d dBm, SNR %.1f dB)\n",
                      (unsigned)heard.beacon_id, info.rssi, info.snr);
        return true;
      }
    }
  }
  Serial.printf("# >>> NO ANSWER from B%03u. Is it switched on, blank (for WRITE), close enough?\n",
                (unsigned)request.beacon_id);
  return false;
}

bool sameMemory(const BeaconFrame& req, const BeaconFrame& got) {      // WRITE confirmation
  return got.event_type == req.event_type && got.x_cm == req.x_cm && got.y_cm == req.y_cm;
}
bool isResolved(const BeaconFrame&, const BeaconFrame& got) { return got.flags & FLAG_RESOLVED; }
bool isSuspect(const BeaconFrame&, const BeaconFrame& got) { return got.confidence_pct == 0; }

void listMap() {
  Serial.println("# The map (edit the MAP table in writer.ino to change it):");
  for (int i = 0; i < MAP_COUNT; i++) {
    char text[240];
    describeFrame(frameFor(MAP[i]), text, sizeof(text));
    Serial.printf("#   %d = %-22s %s\n", MAP[i].id, MAP[i].name, text);
  }
}

void help() {
  Serial.println("# Commands: LIST | WRITE <n> | RESOLVE <n> | SUSPECT <n> | HELP");
  Serial.println("#           (dongle lines also work: TX <hex> | PING | STATUS)");
}

void handleLine(char* text) {
  char word[12] = {0}; int id = -1;
  sscanf(text, "%11s %d", word, &id);
  for (char* p = word; *p; p++) *p = toupper(*p);

  if (!strcmp(word, "HELP")) { help(); return; }
  if (!strcmp(word, "LIST")) { listMap(); return; }
  if (!strcmp(word, "WRITE") || !strcmp(word, "RESOLVE") || !strcmp(word, "SUSPECT")) {
    const MapEntry* e = findEntry(id);
    if (!e) { Serial.printf("# unknown beacon %d: type LIST to see the numbers\n", id); return; }
    if (!radioReady) { Serial.println("# radio not ready: check the wiring, then press EN"); return; }
    BeaconFrame f = frameFor(*e);
    if (word[0] == 'W') {
      Serial.printf("# writing beacon %d (%s). Only ONE blank beacon must be switched on nearby!\n", e->id, e->name);
      sendAndConfirm(MSG_WRITE, f, sameMemory);
    } else if (word[0] == 'R') {
      if (e->event == 0) { Serial.println("# a navigation beacon cannot be resolved"); return; }
      f.flags |= FLAG_RESOLVED; f.sequence = 2;
      sendAndConfirm(MSG_RESOLVE, f, isResolved);
    } else {
      if (e->event == 0) { Serial.println("# a navigation beacon cannot be marked suspect"); return; }
      f.confidence_pct = 0; f.sequence = 2;
      sendAndConfirm(MSG_RESOLVE, f, isSuspect);
    }
    return;
  }
  // Anything else: the dongle protocol (TX / PING / STATUS), for the Raspberry Pi.
  char reply[DONGLE_LINE_MAX];
  dongleHandleLine(text, theRadio(), radioReady, counters, (millis() - startMs) / 1000UL, reply, sizeof(reply));
  if (reply[0]) Serial.println(reply);
  if (!strncmp(reply, "ERR unknown_command", 19)) help();
}

void readSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (lineLength > 0) { line[lineLength] = '\0'; handleLine(line); }
      lineLength = 0;
    } else if (lineLength + 1 < DONGLE_LINE_MAX) {
      line[lineLength++] = c;
    }
  }
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(500);
  startMs = millis();
  Serial.println("# LivingMap WRITER");
  Serial.printf("# radio: %s\n", theRadio().name());
  radioReady = theRadio().begin();
  Serial.println(radioReady ? "# radio ready" : "ERR radio_init_failed (check the wiring)");
  help();
  listMap();
}

void loop() {
  readSerial();
  pollRadio();
}
