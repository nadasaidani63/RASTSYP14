// radio_check.ino - Bring-up day: "is my Ra-02 alive and wired correctly?"
//
// Upload to ONE board (ESP32 + Ra-02, antenna connected), open the Serial Monitor at 115200.
// It always uses the REAL radio (it ignores USE_FAKE_RADIO) and it NEVER transmits.
//   Step 1: reset the Ra-02 and read its version register over SPI ourselves.
//           An SX1278 answers 0x12. Any other value = a wiring or power problem.
//   Step 2: start it with the LoRa library and apply our settings (livingmap_config.h).
//   Step 3: listen for 5 s and print the background noise level (RSSI).
// If something fails it explains the usual causes, then tries again every 5 s,
// so you can fix a wire and watch it turn OK.
//
// Files in this sketch: radio_check.ino + livingmap_config.h. Needs the "LoRa" library.
#include <Arduino.h>
#include <SPI.h>
#include <LoRa.h>
#include "livingmap_config.h"

const uint8_t REG_VERSION = 0x42;        // SX1278 register holding the chip version
const uint8_t SX1278_VERSION = 0x12;     // what a healthy SX1276/77/78/79 answers

bool radioOk = false;

// Read one register of the Ra-02 ourselves (same SPI recipe as the LoRa library:
// mode 0, most significant bit first, address with its top bit 0 = "read").
uint8_t readRegister(uint8_t address) {
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));  // 1 MHz: slow and safe
  digitalWrite(PIN_LORA_NSS, LOW);         // select the Ra-02
  SPI.transfer(address & 0x7F);            // send the address
  uint8_t value = SPI.transfer(0x00);      // clock out its answer
  digitalWrite(PIN_LORA_NSS, HIGH);        // release it
  SPI.endTransaction();
  return value;
}

void printSettings() {
  Serial.println("Settings (livingmap_config.h):");
  Serial.printf("  pins SCK %d, MISO %d, MOSI %d, NSS %d, RESET %d, DIO0 %d\n", PIN_LORA_SCK,
                PIN_LORA_MISO, PIN_LORA_MOSI, PIN_LORA_NSS, PIN_LORA_RESET, PIN_LORA_DIO0);
  Serial.printf("  %.3f MHz, SF%d, %ld kHz, CR 4/%d, sync word 0x%02X, CRC %s, preamble %ld, %d dBm\n",
                LORA_FREQUENCY_HZ / 1e6, LORA_SPREADING_FACTOR, LORA_BANDWIDTH_HZ / 1000,
                LORA_CODING_RATE_4_X, LORA_SYNC_WORD, LORA_CRC_ON ? "on" : "off",
                LORA_PREAMBLE_LENGTH, LORA_TX_POWER_DBM);
}

// Step 1: our own version check, with an explanation of the value read.
bool checkChip() {
  // Reset pulse (same timing as the LoRa library: 10 ms low, then 10 ms to wake up).
  pinMode(PIN_LORA_RESET, OUTPUT);
  digitalWrite(PIN_LORA_RESET, LOW);
  delay(10);
  digitalWrite(PIN_LORA_RESET, HIGH);
  delay(10);

  pinMode(PIN_LORA_NSS, OUTPUT);
  digitalWrite(PIN_LORA_NSS, HIGH);
  SPI.begin(PIN_LORA_SCK, PIN_LORA_MISO, PIN_LORA_MOSI, PIN_LORA_NSS);

  uint8_t version = readRegister(REG_VERSION);
  Serial.printf("Step 1: version register 0x42 = 0x%02X (expected 0x%02X)\n", version, SX1278_VERSION);
  if (version == SX1278_VERSION) {
    Serial.println("  OK: the Ra-02 answered over SPI.");
    return true;
  }

  Serial.println("  FAILED: the Ra-02 did not answer correctly. Check, in this order:");
  if (version == 0x00) {
    Serial.println("  (0x00 usually means: no answer at all, MISO stuck low or the module has no power)");
  } else if (version == 0xFF) {
    Serial.println("  (0xFF usually means: MISO not connected, or the module is not selected / not powered)");
  } else {
    Serial.println("  (another value usually means: a loose wire, SCK and MOSI swapped, or very long wires)");
  }
  Serial.println("   1. 3.3V and GND wired? NEVER 5V. Is the ESP32 powered by a data USB cable?");
  Serial.printf ("   2. MISO -> GPIO%d, MOSI -> GPIO%d, SCK -> GPIO%d (not swapped?)\n",
                 PIN_LORA_MISO, PIN_LORA_MOSI, PIN_LORA_SCK);
  Serial.printf ("   3. NSS -> GPIO%d and RESET -> GPIO%d (these two are often swapped)\n",
                 PIN_LORA_NSS, PIN_LORA_RESET);
  Serial.println("   4. Solder joints on the Ra-02 pads: shiny, no bridge between neighbours?");
  Serial.println("   5. Pin numbers in livingmap_config.h match your real wiring?");
  return false;
}

// Step 2: start with the LoRa library and apply our settings.
bool startLibrary() {
  LoRa.setPins(PIN_LORA_NSS, PIN_LORA_RESET, PIN_LORA_DIO0);
  if (!LoRa.begin(LORA_FREQUENCY_HZ)) {
    Serial.println("Step 2: FAILED: LoRa.begin() returned 0 (it also reads 0x42 and expects 0x12).");
    return false;
  }
  LoRa.setSpreadingFactor(LORA_SPREADING_FACTOR);
  LoRa.setSignalBandwidth(LORA_BANDWIDTH_HZ);
  LoRa.setCodingRate4(LORA_CODING_RATE_4_X);
  LoRa.setPreambleLength(LORA_PREAMBLE_LENGTH);
  LoRa.setSyncWord(LORA_SYNC_WORD);
  if (LORA_CRC_ON) LoRa.enableCrc(); else LoRa.disableCrc();
  LoRa.setTxPower(LORA_TX_POWER_DBM, PA_OUTPUT_PA_BOOST_PIN);
  Serial.println("Step 2: OK: LoRa library started and our settings applied.");
  return true;
}

// Step 3: put the radio in receive mode and sample the background noise.
void measureNoise() {
  LoRa.parsePacket();          // with nothing received, this starts receive mode
  delay(10);
  int lowest = 0, highest = -200;
  for (int i = 0; i < 50; i++) {         // 50 samples over 5 s
    LoRa.parsePacket();                   // keep it in receive mode
    int r = LoRa.rssi();                  // current signal level in dBm
    if (r < lowest) lowest = r;
    if (r > highest) highest = r;
    delay(100);
  }
  Serial.printf("Step 3: background RSSI between %d and %d dBm over 5 s.\n", lowest, highest);
  Serial.println("  A quiet room usually reads well below -90 dBm. Write the value in your notes.");
  Serial.println("  Much higher = something nearby transmits on this frequency.");
}

void runCheck() {
  Serial.println();
  Serial.println("=== LivingMap radio check (Ra-02 / SX1278) ===");
  printSettings();
  radioOk = checkChip() && startLibrary();
  if (radioOk) {
    measureNoise();
    Serial.println("RESULT: RADIO OK. This board is ready for the stage 1 tests.");
  } else {
    Serial.println("RESULT: RADIO NOT FOUND. Fix the wiring, the check repeats in 5 s.");
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);
  runCheck();
}

void loop() {
  if (!radioOk) {
    delay(5000);   // fine here: this sketch has nothing else to do
    runCheck();
  }
}
