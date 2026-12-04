// dongle.ino - LivingMap: the USB-to-LoRa dongle.
//
// Plugged into the gateway computer (a laptop) by USB. It passes frames
// between the USB serial line and the radio, one text line per message (see
// dongle_protocol.h and docs/dongle_protocol.md). It never changes a frame.
// With the FAKE radio (livingmap_config.h) it hears its own packets: type a TX line in
// the Serial Monitor and an RX line comes back.
//
// Optional GPS (GY-NEO6MV2, u-blox NEO-6M): GPS TX -> GPIO16, GPS RX -> GPIO17, VCC 3V3 or 5V,
// GND. Its position sentences ($GPGGA / $GNGGA, once per second) are copied to USB unchanged,
// so `gps_anchor_tool --port <dongle port> --baud 115200` can survey the gateway position.
// The gateway software ignores these lines.
//
// Files: dongle.ino, dongle_protocol.h/.cpp, beacon_frame.h/.cpp, radio.h,
//        radio_fake.cpp, radio_lora.cpp, livingmap_config.h
#include <Arduino.h>
#include "livingmap_config.h"
#include "radio.h"
#include "dongle_protocol.h"

#define GPS_ENABLED 1
const int  PIN_GPS_RX = 16;    // ESP32 RX2 <- GPS TX
const int  PIN_GPS_TX = 17;    // ESP32 TX2 -> GPS RX (not needed, but wired for completeness)
const long GPS_BAUD = 9600;    // NEO-6M default

#if GPS_ENABLED
HardwareSerial GpsSerial(2);
char gpsLine[100];
size_t gpsLength = 0;

// Copy each complete $..GGA sentence to USB (the other NMEA sentences are dropped).
void readGps() {
  while (GpsSerial.available() > 0) {
    char c = (char)GpsSerial.read();
    if (c == '$') gpsLength = 0;
    if (c == '\n' || c == '\r') {
      if (gpsLength > 6 && gpsLine[0] == '$' && strncmp(gpsLine + 3, "GGA", 3) == 0) {
        gpsLine[gpsLength] = '\0';
        Serial.println(gpsLine);
      }
      gpsLength = 0;
    } else if (gpsLength + 1 < sizeof(gpsLine)) {
      gpsLine[gpsLength++] = c;
    } else {
      gpsLength = 0;
    }
  }
}
#endif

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
#if GPS_ENABLED
  GpsSerial.begin(GPS_BAUD, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
  Serial.println("# gps on UART2 (GGA sentences are copied to USB)");
#endif
  if (radioReady) {
    Serial.println("# ready. Commands: TX <hex> | PING | STATUS");
  } else {
    Serial.println("ERR radio_init_failed");
  }
}

void loop() {
  readSerial();   // commands from the Pi
  readRadio();    // packets from the air
#if GPS_ENABLED
  readGps();      // gateway position (optional)
#endif
}
