// radio_lora.cpp - the REAL radio: Ai-Thinker Ra-02 (SX1278) through Sandeep Mistry's
// Arduino "LoRa" library (v0.8.0). Compiled only when USE_FAKE_RADIO is 0.
//
// Facts used here come from the library's source (src/LoRa.cpp, LoRa.h):
//  - LoRa.begin(Hz) resets the chip, reads register 0x42 and returns 0 unless it reads 0x12.
//  - LoRa.begin() sets the TX power to 17 dBm, so we MUST call setTxPower() after it.
//  - LoRa.parsePacket() polls the chip over SPI (no interrupt, DIO0 not needed). If no packet
//    is waiting, it (re)starts "single receive" mode. Packets with a bad radio CRC are dropped.
//  - LoRa.endPacket() waits (blocking, no timeout) until the chip says "transmit done".
#include "radio.h"

#if !USE_FAKE_RADIO
#include <Arduino.h>
#include <SPI.h>
#include <LoRa.h>

bool LoRaRadio::begin() {
  // Start SPI on our pins (they are also the ESP32 VSPI defaults the library would use).
  SPI.begin(PIN_LORA_SCK, PIN_LORA_MISO, PIN_LORA_MOSI, PIN_LORA_NSS);
  LoRa.setPins(PIN_LORA_NSS, PIN_LORA_RESET, PIN_LORA_DIO0);  // must be before begin()

  if (!LoRa.begin(LORA_FREQUENCY_HZ)) {
    return false;  // the chip did not answer 0x12: wiring or power problem
  }

  // Apply OUR settings (the same on every board).
  LoRa.setSpreadingFactor(LORA_SPREADING_FACTOR);
  LoRa.setSignalBandwidth(LORA_BANDWIDTH_HZ);
  LoRa.setCodingRate4(LORA_CODING_RATE_4_X);
  LoRa.setPreambleLength(LORA_PREAMBLE_LENGTH);
  LoRa.setSyncWord(LORA_SYNC_WORD);
  if (LORA_CRC_ON) LoRa.enableCrc(); else LoRa.disableCrc();
  LoRa.setTxPower(LORA_TX_POWER_DBM, PA_OUTPUT_PA_BOOST_PIN);  // Ra-02: PA_BOOST output (to verify)
  return true;
}

bool LoRaRadio::send(const uint8_t* data, size_t length) {
  if (length == 0 || length > RADIO_MAX_PACKET) {
    stats.sendRefused++;
    return false;
  }
  if (!LoRa.beginPacket()) {   // 0 = still busy transmitting
    stats.sendRefused++;
    return false;
  }
  LoRa.write(data, length);
  LoRa.endPacket();            // waits until the packet has left the antenna
  stats.sent++;
  return true;
}

size_t LoRaRadio::receive(uint8_t* buffer, size_t bufferSize, RxInfo& info) {
  int length = LoRa.parsePacket();   // 0 = nothing arrived
  if (length <= 0) return 0;

  info.rssi = LoRa.packetRssi();
  info.snr = LoRa.packetSnr();

  // Read every byte out of the chip, even if it does not fit, to empty it.
  size_t count = 0;
  while (LoRa.available()) {
    int b = LoRa.read();
    if (count < bufferSize) buffer[count] = (uint8_t)b;
    count++;
  }
  if (count > bufferSize) {          // longer than our biggest packet: not ours
    stats.droppedTooLong++;
    return 0;
  }
  stats.received++;
  return count;
}

// The switch says REAL: theRadio() is the Ra-02, and there is no fake radio.
Radio& theRadio() {
  static LoRaRadio radio;
  return radio;
}
FakeRadio* theFakeRadio() { return nullptr; }
#endif
