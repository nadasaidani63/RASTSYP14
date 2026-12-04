// beacon.ino - LivingMap: beacon firmware (ESP32 + Ra-02 on a battery).
//
// The Arduino layer only: Serial, time, flash, LED, radio choice. All the rules are in
// beacon_node.cpp (plain C++, tested on a PC). Settings: livingmap_config.h.
//
// Serial Monitor (115200): lines starting with "#" are the beacon's log.
// Commands: HELP | SHOW | STATUS | ERASE | SIMULATE_RX <hex> (fake radio only)
//
// LED (PIN_LED): blank = short blink every 2 s | configured = slow blink (1 s on, 1 s off)
//                every transmission (advertise or relay) = a quick 150 ms flicker
#include <Arduino.h>
#include <Preferences.h>   // ESP32 flash storage (part of the ESP32 Arduino core)
#include "livingmap_config.h"
#include "radio.h"
#include "beacon_node.h"
#include "beacon_commands.h"

// ---------- flash storage (behind the Storage interface) ----------
class PreferencesStorage : public Storage {
 public:
  void begin() { prefs_.begin("beacon", false); }   // "beacon" = our space in flash
  bool load(uint8_t frame[FRAME_SIZE]) override {
    if (prefs_.getBytesLength("frame") != FRAME_SIZE) return false;
    return prefs_.getBytes("frame", frame, FRAME_SIZE) == FRAME_SIZE;
  }
  void save(const uint8_t frame[FRAME_SIZE]) override { prefs_.putBytes("frame", frame, FRAME_SIZE); }
  void erase() override { prefs_.remove("frame"); }

 private:
  Preferences prefs_;
};

PreferencesStorage storage;
BeaconNode* node = nullptr;   // created in setup(), once the random seed is known
bool radioReady = false;

char line[256];               // the command being typed
size_t lineLength = 0;

unsigned long lastTxMs = 0;   // for the LED flicker
unsigned long lastTxCount = 0;

void printLine(const char* text, void*) { Serial.println(text); }
void logLine(const char* text, void*) { Serial.printf("# [%lu ms] %s\n", millis(), text); }

void readCommands() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (lineLength > 0) {
        line[lineLength] = '\0';
        beaconHandleCommand(line, *node, theFakeRadio(), millis(), printLine, nullptr);
      }
      lineLength = 0;
    } else if (lineLength + 1 < sizeof(line)) {
      line[lineLength++] = c;
    }
  }
}

void updateLed(unsigned long now) {
  unsigned long txCount = node->counters.advertised + node->counters.relayed;
  if (txCount != lastTxCount) {           // something was just transmitted
    lastTxCount = txCount;
    lastTxMs = now;
  }
  bool on;
  if (node->isBlank()) on = (now % 2000) < 100;   // blank: short blink every 2 s
  else on = (now % 2000) < 1000;                  // configured: slow blink
  if (now - lastTxMs < 150) on = !on;             // transmission: quick flicker
  digitalWrite(PIN_LED, on ? HIGH : LOW);
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(500);
  pinMode(PIN_LED, OUTPUT);
  Serial.println("# LivingMap beacon");
  Serial.printf("# radio: %s\n", theRadio().name());

  // Each beacon needs different random delays: seed from the ESP32's random generator.
  uint32_t seed = (uint32_t)random(1, 2147483647L) ^ (uint32_t)micros();
  static BeaconNode beacon(theRadio(), storage, seed);
  node = &beacon;
  node->setLog(logLine, nullptr);

  if (theFakeRadio()) theFakeRadio()->setLoopback(false);   // a beacon must not hear itself
  radioReady = theRadio().begin();
  if (!radioReady) Serial.println("# ERROR: radio not found (run radio_check). The beacon is idle.");

  storage.begin();
  node->begin(millis());
  Serial.println("# commands: HELP | SHOW | STATUS | ERASE | SIMULATE_RX <hex>");
}

void loop() {
  unsigned long now = millis();
  readCommands();
  if (radioReady) node->poll(now);   // receive, relay, advertise
  updateLed(now);
}
