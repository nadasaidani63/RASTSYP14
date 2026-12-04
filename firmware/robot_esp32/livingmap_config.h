// livingmap_config.h - THE ONE SETTINGS FILE of the LoRa firmware.
//
// Every program (dongle, beacon, test sketches) reads its settings from here.
// All 8 boards of the project must be built with the SAME radio values (section 3),
// or they will not hear each other. See docs/radio_settings.md.
#pragma once
#include <stdint.h>
#include <stddef.h>

// ======================================================================
// 1. THE SWITCH: fake radio or real radio?
// ======================================================================
//   1 = FAKE radio: no hardware needed (the board hears its own packets; for PC tests).
//   0 = REAL radio: Ai-Thinker Ra-02 (SX1278) through the Arduino "LoRa" library.
#ifndef USE_FAKE_RADIO   // (lets the PC tests choose with -DUSE_FAKE_RADIO=0)
#define USE_FAKE_RADIO 0
#endif

// ======================================================================
// 2. Wiring: ESP32 DevKit pins (identical on all 8 boards)
// ======================================================================
const int PIN_LORA_SCK   = 18;  // SCK/MISO/MOSI/NSS = the ESP32's usual "VSPI" pins
const int PIN_LORA_MISO  = 19;
const int PIN_LORA_MOSI  = 23;
const int PIN_LORA_NSS   = 5;   // chip select: LOW = talking to the Ra-02
const int PIN_LORA_RESET = 14;  // LOW = reset the Ra-02
const int PIN_LORA_DIO0  = 26;  // "packet done" signal; not used by our polling code
const int PIN_LED        = 2;   // built-in LED on most ESP32 DevKits (check yours)

// ======================================================================
// 3. LoRa settings (must be identical on every board)
// ======================================================================
// 433.5 MHz: with a 125 kHz channel the signal spans 433.4375-433.5625 MHz, fully
// inside the 433.05-434.79 MHz band. (433.0 MHz would put half the channel BELOW 433.05.)
const long LORA_FREQUENCY_HZ     = 433500000;
const int  LORA_SPREADING_FACTOR = 7;          // SF7: shortest airtime (library range 6-12)
const long LORA_BANDWIDTH_HZ     = 125000;     // 125 kHz
const int  LORA_CODING_RATE_4_X  = 5;          // coding rate 4/5 (library range 5-8)
const int  LORA_SYNC_WORD        = 0x12;       // library/chip default; change on ALL boards or none
const long LORA_PREAMBLE_LENGTH  = 8;          // library default
const bool LORA_CRC_ON           = true;       // the chip drops damaged packets itself
// Explicit header mode is always used (the library default: beginPacket() with no argument).
const int  LORA_TX_POWER_DBM     = 2;          // LOW for the tabletop demo (library range 2-20)

// ======================================================================
// 4. Packets
// ======================================================================
// Our packets on air: 1 message-type byte + the 33-byte frame = 34 bytes.
// Anything longer than RADIO_MAX_PACKET is refused or dropped.
const size_t RADIO_MAX_PACKET = 64;

// ======================================================================
// 5. Beacon behaviour (tune in stage 5 with the real duty-cycle rule)
// ======================================================================
// Advertising period: 10 s by default. With 5 beacons each sending its own frame and
// relaying the 4 others, one beacon transmits 5 x ~72 ms per period = 3.6 % of the time
// at 10 s (under a 10 % rule; a 1 % rule would need about 36 s).
const unsigned long BEACON_ADVERT_PERIOD_MS = 10000;
const unsigned long BEACON_ADVERT_JITTER_MS = 1000;   // + random 0..1 s so beacons drift apart
const unsigned long BEACON_ACK_DELAY_MS     = 300;    // advertise this soon after a change
const unsigned long RELAY_MIN_DELAY_MS      = 50;     // random wait before relaying...
const unsigned long RELAY_MAX_DELAY_MS      = 500;    // ...so two relays rarely talk at once
const unsigned long DEDUPE_EXPIRY_MS        = 60000;  // forget a seen (beacon, sequence) after 60 s
const int           DEDUPE_CAPACITY         = 32;     // remembered (beacon, sequence) pairs
const int           RELAY_CAPACITY          = 16;     // frames waiting for their relay time

// ======================================================================
// 6. USB serial (dongle and debug output)
// ======================================================================
const long SERIAL_BAUD = 115200;

// ======================================================================
// 7. Fake radio behaviour (only used when USE_FAKE_RADIO is 1)
// ======================================================================
const int      FAKE_LOSS_PERCENT = 0;     // 0..100: share of sent packets lost "in the air"
const int      FAKE_RSSI_DBM     = -60;   // typical signal strength it reports
const float    FAKE_SNR_DB       = 9.5f;  // typical signal-to-noise ratio it reports
const uint32_t FAKE_RANDOM_SEED  = 12345; // same seed = same "random" losses every run
