// dongle.ino - LivingMap: the USB-to-LoRa dongle.
//
// Plugged into a Raspberry Pi (Writer, Executor, gateway) or a laptop. It passes frames
// between the USB serial line and the radio, one text line per message (see
// dongle_protocol.h and docs/dongle_protocol.md). It never changes a frame.
// With the FAKE radio (livingmap_config.h) it hears its own packets: type a TX line in
// the Serial Monitor and an RX line comes back.
//
// Files: dongle.ino, dongle_protocol.h/.cpp, beacon_frame.h/.cpp, radio.h,
//        radio_fake.cpp, radio_lora.cpp, livingmap_config.h
#include <Arduino.h>
#include "livingmap_config.h"
#include "radio.h"
#include "dongle_protocol.h"

char line[DONGLE_LINE_MAX];   // the line being received from the Pi
size_t lineLength = 0;
bool lineTooLong = false;

DongleCounters counters;
bool radioReady = false;
unsigned long startMs = 0;

// Take the characters that have arrived over USB; act when a whole line is complete.
void readSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {                 // end of a line
      if (lineTooLong) {
        Serial.println("ERR line_too_long");
      } else if (lineLength > 0) {
        line[lineLength] = '\0';
        char reply[DONGLE_LINE_MAX];
        dongleHandleLine(line, theRadio(), radioReady, counters,
                         (millis() - startMs) / 1000UL, reply, sizeof(reply));
        if (reply[0] != '\0') Serial.println(reply);
      }
      lineLength = 0;
      lineTooLong = false;
    } else if (lineLength + 1 < DONGLE_LINE_MAX) {
      line[lineLength++] = c;
    } else {
      lineTooLong = true;                         // keep reading until the end of the line
    }
  }
}

// If the radio heard a packet, pass it to the Pi as an RX line.
void readRadio() {
  if (!radioReady) return;
  uint8_t packet[RADIO_MAX_PACKET];
  RxInfo info;
  size_t length = theRadio().receive(packet, sizeof(packet), info);
  if (length == 0) return;
  char out[DONGLE_LINE_MAX];
  dongleFormatRx(packet, length, info, out, sizeof(out));
  Serial.println(out);
  counters.rx++;
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(500);
  startMs = millis();
  Serial.println("# LivingMap dongle");
  Serial.printf("# radio: %s%s\n", theRadio().name(), USE_FAKE_RADIO ? " (loopback: you hear your own TX)" : "");
  radioReady = theRadio().begin();
  if (radioReady) {
    Serial.println("# ready. Commands: TX <hex> | PING | STATUS");
  } else {
    Serial.println("ERR radio_init_failed");
  }
}

void loop() {
  readSerial();   // commands from the Pi
  readRadio();    // packets from the air
}
