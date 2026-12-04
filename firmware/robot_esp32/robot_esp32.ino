// robot_esp32.ino - LivingMap: the ESP32 inside the Writer and the Executor.
//
// One board, wired to the Raspberry Pi by UART, does these jobs:
//   1. LoRa dongle      same protocol as the gateway dongle: "TX <hex>" / "OK" / "RX <rssi> <snr> <hex>"
//   2. IMU              MPU6050 -> "IMU ax ay az gx gy gz" (m/s^2, rad/s), 50 Hz (if fitted)
//   3. Range scanner    LD06 LiDAR packets (CRC8 checked), or the ToF scanner (3 x VL53L0X on a
//                       servo) packed in the same LD06 format -> "L <hex>"
//   4. Encoders         two optical track encoders (PCNT) -> "ENC <left> <right> <esp_ms>"
//   5. Ultrasonic       HC-SR04 front distance -> "US <metres>"
//   6. Writer payload   gas (MQ2), DHT22 (temperature, humidity, fire from heat), optional
//                       flame sensor and beacon dispenser (only when ROBOT_IS_WRITER is 1)
//
// Every line it prints is one message. Lines starting with '#' are for humans.
// Pi -> ESP32 commands:
//   TX <hex> | PING | STATUS              (dongle commands, answered by the shared dongle code)
//   DROP <id> | PSTATUS | RESET <n>       (beacon dispenser; PSTATUS = payload status)
//   LIDAR ON | LIDAR OFF | IMU CAL | INFO
// ESP32 -> Pi:
//   OK | ERR <why> | PONG | STATUS ... | RX <rssi> <snr> <hex>        (dongle protocol)
//   IMU ... | L <hex> | LR <hex> | BAT <volts> | ENC <left> <right> <esp_ms> | US <metres>
//   {"type":"gas"|"fire"|"gas_ready"|"env"|"drop_result"|"status"|"error", ...}   (payload JSON)
//
// Files: robot_esp32.ino, robot_config.h + the shared LoRa files, identical to
// firmware/lora_network/ready_to_upload/dongle (beacon_frame, dongle_protocol, hex_text, livingmap_config,
// message, radio, radio_fake, radio_lora).
// Libraries: "LoRa" by Sandeep Mistry (0.8.0); "DHT sensor library" by Adafruit (Writer only);
//            "VL53L0X" by Pololu (only with the ToF scanner).
#include <Arduino.h>
#include <Wire.h>
#include "livingmap_config.h"
#include "robot_config.h"
#include "radio.h"
#include "dongle_protocol.h"
#include "hex_text.h"

#if ROBOT_IS_WRITER && USE_DHT22
#include <DHT.h>
DHT dht(PIN_DHT22, DHT22);
#endif
#if TOF_SCANNER_ENABLED
#include <VL53L0X.h>
#endif

// ------------------------------------------------------------------ link to the Pi
char line[DONGLE_LINE_MAX];
size_t lineLength = 0;
bool lineTooLong = false;
DongleCounters counters;
bool radioReady = false;
unsigned long startMs = 0;

static bool startsWithWord(const char* text, const char* word) {
  size_t i = 0;
  for (; word[i]; i++) {
    char c = text[i];
    if (c >= 'a' && c <= 'z') c -= 32;
    if (c != word[i]) return false;
  }
  return text[i] == '\0' || text[i] == ' ';
}

// ------------------------------------------------------------------ servo (dispenser gate or scanner)
static void servoAttach(int pin, int channel) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)channel;
  ledcAttach(pin, 50, 14);
#else
  ledcSetup(channel, 50, 14);
  ledcAttachPin(pin, channel);
#endif
}

static void servoWrite(int pin, int channel, int angle) {
  int pulseUs = 500 + (long)angle * 1900 / 180;            // 500..2400 us
  uint32_t duty = (uint32_t)pulseUs * (1UL << 14) / 20000UL;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)channel;
  ledcWrite(pin, duty);
#else
  (void)pin;
  ledcWrite(channel, duty);
#endif
}

// ------------------------------------------------------------------ LD06 packet CRC (LiDAR and ToF scanner)
uint8_t crcTable[256];
static void crcInit() {
  for (int i = 0; i < 256; i++) {               // CRC-8, polynomial 0x4D (LDROBOT)
    uint8_t c = (uint8_t)i;
    for (int b = 0; b < 8; b++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x4D) : (uint8_t)(c << 1);
    crcTable[i] = c;
  }
}
static uint8_t crc8(const uint8_t* data, size_t n) {
  uint8_t crc = 0;
  for (size_t i = 0; i < n; i++) crc = crcTable[(crc ^ data[i]) & 0xFF];
  return crc;
}

// ------------------------------------------------------------------ IMU (MPU6050, raw I2C)
bool imuReady = false;
float gyroBias[3] = {0, 0, 0};
unsigned long lastImuMs = 0;

static bool imuWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

static bool imuRead(int16_t raw[7]) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)IMU_ADDR, 14) != 14) return false;
  for (int i = 0; i < 7; i++) raw[i] = (int16_t)((Wire.read() << 8) | Wire.read());
  return true;
}

// raw[0..2] accel, raw[3] temperature, raw[4..6] gyro
const float ACCEL_SCALE = 9.80665f / 16384.0f;          // +-2 g
const float GYRO_SCALE = (PI / 180.0f) / 65.5f;          // +-500 deg/s

static void imuCalibrate() {
  if (!imuReady) return;
  double sum[3] = {0, 0, 0};
  int n = 0;
  unsigned long t0 = millis();
  int16_t raw[7];
  while (millis() - t0 < IMU_CALIBRATION_MS) {
    if (imuRead(raw)) {
      for (int i = 0; i < 3; i++) sum[i] += raw[4 + i] * GYRO_SCALE;
      n++;
    }
    delay(5);
  }
  if (n > 0) for (int i = 0; i < 3; i++) gyroBias[i] = sum[i] / n;
  Serial.printf("# imu gyro bias %.4f %.4f %.4f rad/s (%d samples)\n", gyroBias[0], gyroBias[1], gyroBias[2], n);
}

static void imuBegin() {
  imuReady = imuWrite(0x6B, 0x00)      // wake up, internal clock
          && imuWrite(0x1A, 0x03)      // DLPF 44 Hz
          && imuWrite(0x1B, 0x08)      // gyro +-500 deg/s
          && imuWrite(0x1C, 0x00);     // accel +-2 g
  Serial.println(imuReady ? "# imu MPU6050 ready (keep the robot still)" : "ERR imu_not_found");
  delay(100);
  imuCalibrate();
}

static void imuTick(unsigned long now) {
  if (!imuReady || now - lastImuMs < IMU_PERIOD_MS) return;
  lastImuMs = now;
  int16_t raw[7];
  if (!imuRead(raw)) return;
  Serial.printf("IMU %.3f %.3f %.3f %.5f %.5f %.5f\n",
                raw[0] * ACCEL_SCALE, raw[1] * ACCEL_SCALE, raw[2] * ACCEL_SCALE,
                raw[4] * GYRO_SCALE - gyroBias[0], raw[5] * GYRO_SCALE - gyroBias[1],
                raw[6] * GYRO_SCALE - gyroBias[2]);
}

// ------------------------------------------------------------------ LiDAR (LD06 / LD19)
#if LIDAR_ENABLED
HardwareSerial LidarSerial(2);
bool lidarOn = true;
const size_t LD_PACKET = 47;
uint8_t ldBuf[LD_PACKET];
size_t ldLen = 0;
unsigned long lidarPackets = 0, lidarCrcErrors = 0;

static void lidarBegin() {
  pinMode(PIN_LIDAR_MOTOR_EN, OUTPUT);
  digitalWrite(PIN_LIDAR_MOTOR_EN, LIDAR_MOTOR_ON_LEVEL ? HIGH : LOW);
  LidarSerial.setRxBufferSize(2048);
  LidarSerial.begin(LIDAR_BAUD, SERIAL_8N1, PIN_LIDAR_RX, -1);
  Serial.println("# lidar UART2 ready (LD06/LD19 parser)");
}

static void lidarSetOn(bool on) {
  lidarOn = on;
  int level = LIDAR_MOTOR_ON_LEVEL ? HIGH : LOW;
  digitalWrite(PIN_LIDAR_MOTOR_EN, on ? level : !level);
}

static void lidarTick() {
  char out[2 * LD_PACKET + 4];
  while (LidarSerial.available() > 0) {
    uint8_t b = (uint8_t)LidarSerial.read();
    if (!lidarOn) continue;
#if LIDAR_FORWARD_LD06
    if (ldLen == 0 && b != 0x54) continue;            // header
    if (ldLen == 1 && b != 0x2C) { ldLen = (b == 0x54) ? 1 : 0; continue; }  // ver/len
    ldBuf[ldLen++] = b;
    if (ldLen < LD_PACKET) continue;
    if (crc8(ldBuf, LD_PACKET - 1) == ldBuf[LD_PACKET - 1]) {
      out[0] = 'L'; out[1] = ' ';
      bytesToHex(ldBuf, LD_PACKET, out + 2, sizeof(out) - 2);
      Serial.println(out);
      lidarPackets++;
    } else {
      lidarCrcErrors++;
    }
    ldLen = 0;
#else
    ldBuf[ldLen++] = b;                               // raw pass-through in 32-byte chunks
    if (ldLen == 32) {
      out[0] = 'L'; out[1] = 'R'; out[2] = ' ';
      bytesToHex(ldBuf, ldLen, out + 3, sizeof(out) - 3);
      Serial.println(out);
      ldLen = 0;
    }
#endif
  }
}
#endif

// ------------------------------------------------------------------ ToF scanner (3 x VL53L0X on a servo)
#if TOF_SCANNER_ENABLED
VL53L0X tof[3];
bool tofReady[3] = {false, false, false};
int tofCount = 0;
uint16_t scanMm[3][SCAN_STEPS];
int scanStep = 0, scanDir = 1;
unsigned long scanStepMs = 0, sweepStartMs = 0, scanSweeps = 0;
const int SCAN_SERVO_CHANNEL = 1;

static void tofBegin() {
  for (int k = 0; k < 3; k++) { pinMode(PIN_TOF_XSHUT[k], OUTPUT); digitalWrite(PIN_TOF_XSHUT[k], LOW); }
  delay(10);
  for (int k = 0; k < 3; k++) {                 // wake one sensor at a time and give it its own address
    digitalWrite(PIN_TOF_XSHUT[k], HIGH);
    delay(10);
    tof[k].setTimeout(100);
    if (!tof[k].init()) { Serial.printf("ERR tof_%d_not_found\n", k); continue; }
    tof[k].setAddress(TOF_ADDR[k]);
#if TOF_LONG_RANGE
    tof[k].setSignalRateLimit(0.1);
    tof[k].setVcselPulsePeriod(VL53L0X::VcselPeriodPreRange, 18);
    tof[k].setVcselPulsePeriod(VL53L0X::VcselPeriodFinalRange, 14);
#endif
    tof[k].setMeasurementTimingBudget(33000);
    tof[k].startContinuous(0);
    tofReady[k] = true;
    tofCount++;
  }
  for (int k = 0; k < 3; k++) for (int i = 0; i < SCAN_STEPS; i++) scanMm[k][i] = 0;
  servoAttach(PIN_SCAN_SERVO, SCAN_SERVO_CHANNEL);
  servoWrite(PIN_SCAN_SERVO, SCAN_SERVO_CHANNEL, SCAN_SERVO_START);
  scanStepMs = sweepStartMs = millis() + 300;   // let the servo reach the start
  Serial.printf("# tof scanner: %d/3 sensors, %d steps of %d deg\n", tofCount, SCAN_STEPS, SCAN_STEP_DEG);
}

// Clockwise angle (degrees, LD06 convention) of sensor k at step i.
static int scanAngle(int k, int i) {
  int a = TOF_MOUNT_DEG[k] + SCAN_SWEEP_SIGN * SCAN_STEP_DEG * i;
  return ((a % 360) + 360) % 360;
}

// One sweep -> 6 LD06 packets of 12 points (2 per sensor), sent in increasing start angle so
// the Pi's scan assembler sees one revolution per sweep.
static void scanEmit(unsigned long now) {
  unsigned long sweepMs = now - sweepStartMs;
  sweepStartMs = now;
  uint16_t speed = sweepMs > 0 ? (uint16_t)min(65535UL, 360000UL / sweepMs) : 360;   // deg/s: 360 / speed = scan time
  const int PACKETS = 3 * SCAN_STEPS / 12;
  int startDeg[PACKETS], sensor[PACKETS], first[PACKETS];
  int n = 0;
  for (int k = 0; k < 3; k++) {
    for (int f = 0; f < SCAN_STEPS; f += 12) {
      int lo = SCAN_SWEEP_SIGN > 0 ? f : f + 11;   // the step with the smallest angle
      startDeg[n] = scanAngle(k, lo); sensor[n] = k; first[n] = f; n++;
    }
  }
  for (int a = 1; a < n; a++) {                   // sort by start angle
    for (int b = a; b > 0 && startDeg[b] < startDeg[b - 1]; b--) {
      int t;
      t = startDeg[b]; startDeg[b] = startDeg[b - 1]; startDeg[b - 1] = t;
      t = sensor[b]; sensor[b] = sensor[b - 1]; sensor[b - 1] = t;
      t = first[b]; first[b] = first[b - 1]; first[b - 1] = t;
    }
  }
  uint8_t pkt[47];
  char out[2 * 47 + 4];
  for (int p = 0; p < n; p++) {
    int k = sensor[p];
    uint16_t start = (uint16_t)(startDeg[p] * 100);
    uint16_t end = (uint16_t)(((startDeg[p] + 11 * SCAN_STEP_DEG) % 360) * 100);
    pkt[0] = 0x54; pkt[1] = 0x2C;
    pkt[2] = speed & 0xFF; pkt[3] = speed >> 8;
    pkt[4] = start & 0xFF; pkt[5] = start >> 8;
    for (int j = 0; j < 12; j++) {
      int step = SCAN_SWEEP_SIGN > 0 ? first[p] + j : first[p] + 11 - j;   // increasing angle
      uint16_t mm = scanMm[k][step];
      pkt[6 + 3 * j] = mm & 0xFF;
      pkt[7 + 3 * j] = mm >> 8;
      pkt[8 + 3 * j] = mm ? 200 : 0;
    }
    pkt[42] = end & 0xFF; pkt[43] = end >> 8;
    uint16_t stamp = (uint16_t)(now & 0xFFFF);
    pkt[44] = stamp & 0xFF; pkt[45] = stamp >> 8;
    pkt[46] = crc8(pkt, 46);
    out[0] = 'L'; out[1] = ' ';
    bytesToHex(pkt, 47, out + 2, sizeof(out) - 2);
    Serial.println(out);
  }
  scanSweeps++;
}

static void scanTick(unsigned long now) {
  if (tofCount == 0 || (long)(now - scanStepMs) < (long)SCAN_SETTLE_MS) return;
  for (int k = 0; k < 3; k++) {
    uint16_t mm = 0;
    if (tofReady[k]) {
      mm = tof[k].readRangeContinuousMillimeters();
      if (tof[k].timeoutOccurred() || mm >= TOF_MAX_MM || mm < 20) mm = 0;   // 0 = no return
    }
    scanMm[k][scanStep] = mm;
  }
  int next = scanStep + scanDir;
  if (next < 0 || next >= SCAN_STEPS) {           // end of a sweep: send it, then sweep back
    scanEmit(now);
    scanDir = -scanDir;
    next = scanStep + scanDir;
  }
  scanStep = next;
  servoWrite(PIN_SCAN_SERVO, SCAN_SERVO_CHANNEL, SCAN_SERVO_START + scanStep * SCAN_STEP_DEG);
  scanStepMs = now;
}
#endif

// ------------------------------------------------------------------ ultrasonic HC-SR04 (front)
#if ULTRASONIC_ENABLED
unsigned long lastUsMs = 0;
static void usBegin() {
  pinMode(PIN_US_TRIG, OUTPUT);
  digitalWrite(PIN_US_TRIG, LOW);
  pinMode(PIN_US_ECHO, INPUT);
}
static void usTick(unsigned long now) {
  if (now - lastUsMs < US_PERIOD_MS) return;
  lastUsMs = now;
  digitalWrite(PIN_US_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_US_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_US_TRIG, LOW);
  unsigned long echoUs = pulseIn(PIN_US_ECHO, HIGH, US_TIMEOUT_US);
  if (echoUs == 0) Serial.println("US -1");
  else Serial.printf("US %.3f\n", echoUs * 0.000343f / 2.0f);
}
#endif

// ------------------------------------------------------------------ battery (optional)
unsigned long lastBatteryMs = 0;
static void batteryTick(unsigned long now) {
  if (PIN_BATTERY_ADC < 0 || now - lastBatteryMs < BATTERY_PERIOD_MS) return;
  lastBatteryMs = now;
  uint32_t mv = 0;
  for (int i = 0; i < 8; i++) mv += analogReadMilliVolts(PIN_BATTERY_ADC);
  Serial.printf("BAT %.2f\n", (mv / 8.0f) / 1000.0f * BATTERY_DIVIDER_RATIO);
}

// ------------------------------------------------------------------ track encoders (PCNT)
#if ENCODERS_ENABLED
#include "driver/pulse_cnt.h"
pcnt_unit_handle_t encUnit[2] = {nullptr, nullptr};
bool encReady = false;
unsigned long lastEncMs = 0;

static bool encoderBegin(int index, int pinA, int pinB) {
  pcnt_unit_config_t unitCfg = {};
  unitCfg.low_limit = -30000;
  unitCfg.high_limit = 30000;
  unitCfg.flags.accum_count = 1;                 // keep counting past the 16-bit hardware limit
  if (pcnt_new_unit(&unitCfg, &encUnit[index]) != ESP_OK) return false;
  pcnt_glitch_filter_config_t filter = {};
  filter.max_glitch_ns = ENCODER_GLITCH_NS;
  pcnt_unit_set_glitch_filter(encUnit[index], &filter);
  pcnt_channel_handle_t chA = nullptr;
  pcnt_chan_config_t cfgA = {};
  cfgA.edge_gpio_num = pinA;
  cfgA.level_gpio_num = ENCODER_QUADRATURE ? pinB : -1;
  if (pcnt_new_channel(encUnit[index], &cfgA, &chA) != ESP_OK) return false;
#if ENCODER_QUADRATURE
  pcnt_channel_handle_t chB = nullptr;
  pcnt_chan_config_t cfgB = {};
  cfgB.edge_gpio_num = pinB;
  cfgB.level_gpio_num = pinA;
  if (pcnt_new_channel(encUnit[index], &cfgB, &chB) != ESP_OK) return false;
  // Standard x4 quadrature decoding (ESP-IDF rotary encoder example).
  pcnt_channel_set_edge_action(chA, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
  pcnt_channel_set_level_action(chA, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
  pcnt_channel_set_edge_action(chB, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
  pcnt_channel_set_level_action(chB, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
#else
  pcnt_channel_set_edge_action(chA, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_HOLD);
#endif
  pcnt_unit_add_watch_point(encUnit[index], unitCfg.low_limit);
  pcnt_unit_add_watch_point(encUnit[index], unitCfg.high_limit);
  return pcnt_unit_enable(encUnit[index]) == ESP_OK && pcnt_unit_clear_count(encUnit[index]) == ESP_OK &&
         pcnt_unit_start(encUnit[index]) == ESP_OK;
}

static void encodersBegin() {
  encReady = encoderBegin(0, PIN_ENC_LEFT_A, PIN_ENC_LEFT_B) && encoderBegin(1, PIN_ENC_RIGHT_A, PIN_ENC_RIGHT_B);
  Serial.println(encReady ? "# encoders ready" : "ERR encoder_init_failed");
}

static void encodersTick(unsigned long now) {
  if (!encReady || now - lastEncMs < ENCODER_PERIOD_MS) return;
  lastEncMs = now;
  int left = 0, right = 0;
  pcnt_unit_get_count(encUnit[0], &left);
  pcnt_unit_get_count(encUnit[1], &right);
  Serial.printf("ENC %d %d %lu\n", left, right, now);
}
#endif

// ------------------------------------------------------------------ Writer payload (sensors + dispenser)
#if ROBOT_IS_WRITER
int beaconsLeft = BEACONS_INIT;
unsigned long lastGasMs = 0, lastFireMs = 0, lastEnvMs = 0;
bool gasReady = false;
int gasBase = 0;
const int ID_HISTORY = 8;
String usedIds[ID_HISTORY];
int usedCount = 0, usedNext = 0;

float tempSum = 0;
int tempSamples = 0;
float tempBase = NAN;

static void servoMove(int angle, unsigned long holdMs) {
  servoWrite(PIN_SERVO, 0, angle);
  delay(holdMs);   // short (<1 s) and only on a DROP command
}

static bool idUsed(const String& id) {
  for (int i = 0; i < usedCount; i++) if (usedIds[i] == id) return true;
  return false;
}
static void rememberId(const String& id) {
  usedIds[usedNext] = id;
  usedNext = (usedNext + 1) % ID_HISTORY;
  if (usedCount < ID_HISTORY) usedCount++;
}
static bool validId(const String& id) {
  if (id.length() < 1 || id.length() > 32) return false;
  for (unsigned i = 0; i < id.length(); i++) { char c = id[i]; if (c == '"' || c == '\\' || c < 32) return false; }
  return true;
}
static void sendError(const char* reason) { Serial.printf("{\"type\":\"error\",\"reason\":\"%s\"}\n", reason); }

// One beacon per command; a repeated id never drops a second beacon (Pi retries are safe).
static void dropBeacon(const String& id) {
  if (!validId(id)) { sendError("bad_id"); return; }
  if (idUsed(id)) {
    Serial.printf("{\"type\":\"drop_result\",\"id\":\"%s\",\"ok\":true,\"duplicate\":true,\"left\":%d}\n", id.c_str(), beaconsLeft);
    return;
  }
#if !DISPENSER_ENABLED
  // No dispenser fitted: the Pi falls back to manual placement (an operator puts a beacon
  // at the map position shown on the dashboard, and the Writer writes it over LoRa).
  Serial.printf("{\"type\":\"drop_result\",\"id\":\"%s\",\"ok\":false,\"left\":%d,\"reason\":\"no_dispenser\"}\n", id.c_str(), beaconsLeft);
  rememberId(id);
  return;
#endif
  if (beaconsLeft <= 0) {
    Serial.printf("{\"type\":\"drop_result\",\"id\":\"%s\",\"ok\":false,\"left\":0,\"reason\":\"empty\"}\n", id.c_str());
    return;
  }
  servoMove(SERVO_OPEN, GATE_OPEN_MS);
  servoMove(SERVO_CLOSED, 300);
  beaconsLeft--;
  rememberId(id);
  Serial.printf("{\"type\":\"drop_result\",\"id\":\"%s\",\"ok\":true,\"left\":%d}\n", id.c_str(), beaconsLeft);
}

static int readGas() {
  long s = 0;
  for (int i = 0; i < 16; i++) s += analogRead(PIN_GAS_AO);
  return s / 16;
}

static void payloadBegin() {
#if FLAME_ENABLED
  pinMode(PIN_FLAME_DO, INPUT);
#endif
  pinMode(PIN_GAS_DO, INPUT);
  pinMode(PIN_GAS_AO, INPUT);
  analogSetPinAttenuation(PIN_GAS_AO, ADC_11db);
#if DISPENSER_ENABLED
  servoAttach(PIN_SERVO, 0);
  servoMove(SERVO_CLOSED, 500);
#endif
#if USE_DHT22
  dht.begin();
#endif
  Serial.println("# payload ready: MQ2 warming up (60 s)");
}

static void payloadTick(unsigned long now) {
  // Gas: warm-up, clean-air baseline, then threshold (analog) OR the module's DO comparator.
  if (!gasReady) {
    if (now - startMs >= GAS_WARMUP_MS) {
      long s = 0;
      for (int i = 0; i < 30; i++) { s += readGas(); delay(5); }
      gasBase = s / 30;
      gasReady = true;
      Serial.printf("{\"type\":\"gas_ready\",\"baseline\":%d}\n", gasBase);
    }
  } else if (now - lastGasMs > EVENT_COOLDOWN_MS) {
    int v = readGas();
    bool doHit = (digitalRead(PIN_GAS_DO) == (GAS_DO_ACTIVE_LOW ? LOW : HIGH));
    if (v - gasBase > GAS_DELTA || doHit) {
      lastGasMs = now;
      Serial.printf("{\"type\":\"gas\",\"value\":%d,\"baseline\":%d,\"do\":%s}\n", v, gasBase, doHit ? "true" : "false");
    }
  }
#if FLAME_ENABLED
  int raw = digitalRead(PIN_FLAME_DO);
  bool fire = FLAME_ACTIVE_LOW ? (raw == LOW) : (raw == HIGH);
  if (fire && now - lastFireMs > EVENT_COOLDOWN_MS) {
    lastFireMs = now;
    Serial.println("{\"type\":\"fire\",\"value\":1,\"source\":\"flame\"}");
  }
#endif
#if USE_DHT22
  if (now - lastEnvMs > ENV_PERIOD_MS) {
    lastEnvMs = now;
    float t = dht.readTemperature(), h = dht.readHumidity();
    if (!isnan(t) && !isnan(h)) {
      Serial.printf("{\"type\":\"env\",\"temp_c\":%.1f,\"humidity\":%.1f}\n", t, h);
#if FIRE_FROM_HEAT
      if (tempSamples < 5) {                       // first readings = ambient baseline
        tempSum += t;
        if (++tempSamples == 5) tempBase = tempSum / 5.0f;
      } else if ((t >= FIRE_TEMP_C || t - tempBase >= FIRE_RISE_C) && now - lastFireMs > EVENT_COOLDOWN_MS) {
        lastFireMs = now;
        Serial.printf("{\"type\":\"fire\",\"value\":1,\"source\":\"heat\",\"temp_c\":%.1f,\"baseline\":%.1f}\n", t, tempBase);
      }
#endif
    }
  }
#endif
}
#endif

// ------------------------------------------------------------------ command handling
static void handleLine(char* text) {
  while (*text == ' ') text++;
  if (*text == '\0') return;
#if ROBOT_IS_WRITER
  if (startsWithWord(text, "DROP")) {
    String id = String(text + 4); id.trim();
    if (id.length() == 0) sendError("missing_id"); else dropBeacon(id);
    return;
  }
  if (startsWithWord(text, "PSTATUS")) {
    Serial.printf("{\"type\":\"status\",\"left\":%d,\"gas_ready\":%s}\n", beaconsLeft, gasReady ? "true" : "false");
    return;
  }
  if (startsWithWord(text, "RESET")) {
    int n = atoi(text + 5);
    if (n < 0 || n > 20) { sendError("bad_value"); return; }
    beaconsLeft = n; usedCount = 0; usedNext = 0;
    Serial.printf("{\"type\":\"status\",\"reset\":true,\"left\":%d}\n", beaconsLeft);
    return;
  }
#endif
#if LIDAR_ENABLED
  if (startsWithWord(text, "LIDAR")) {
    bool on = strstr(text, "ON") || strstr(text, "on");
    lidarSetOn(on);
    Serial.println(on ? "# lidar on" : "# lidar off");
    return;
  }
#endif
  if (startsWithWord(text, "IMU")) { imuCalibrate(); return; }
#if TOF_SCANNER_ENABLED
  if (startsWithWord(text, "SCAN")) {               // SCAN OFF stops the servo sweep, SCAN ON restarts it
    bool on = strstr(text, "ON") || strstr(text, "on");
    tofCount = 0;
    for (int k = 0; k < 3; k++) if (tofReady[k] && on) tofCount++;
    Serial.println(on ? "# scanner on" : "# scanner off");
    return;
  }
#endif
  if (startsWithWord(text, "INFO")) {
    Serial.printf("# robot_esp32 role=%s radio=%d imu=%d", ROBOT_IS_WRITER ? "writer" : "executor", radioReady, imuReady);
#if ENCODERS_ENABLED
    Serial.printf(" encoders=%d quadrature=%d", encReady, ENCODER_QUADRATURE);
#endif
#if LIDAR_ENABLED
    Serial.printf(" lidar_packets=%lu lidar_crc_err=%lu", lidarPackets, lidarCrcErrors);
#endif
#if TOF_SCANNER_ENABLED
    Serial.printf(" tof_sensors=%d tof_sweeps=%lu", tofCount, scanSweeps);
#endif
#if ULTRASONIC_ENABLED
    Serial.print(" ultrasonic=1");
#endif
    Serial.println();
    return;
  }
  // Everything else is the dongle protocol (TX / PING / STATUS / errors).
  char reply[DONGLE_LINE_MAX];
  dongleHandleLine(text, theRadio(), radioReady, counters, (millis() - startMs) / 1000UL, reply, sizeof(reply));
  if (reply[0] != '\0') Serial.println(reply);
}

static void readPi() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (lineTooLong) Serial.println("ERR line_too_long");
      else if (lineLength > 0) { line[lineLength] = '\0'; handleLine(line); }
      lineLength = 0;
      lineTooLong = false;
    } else if (lineLength + 1 < DONGLE_LINE_MAX) {
      line[lineLength++] = c;
    } else {
      lineTooLong = true;
    }
  }
}

static void readRadio() {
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
  Serial.setTxBufferSize(4096);
  Serial.begin(LINK_BAUD);
  delay(300);
  startMs = millis();
  Serial.printf("# LivingMap robot ESP32 (%s)\n", ROBOT_IS_WRITER ? "Writer" : "Executor");
  radioReady = theRadio().begin();
  Serial.println(radioReady ? "# radio ready" : "ERR radio_init_failed");
  crcInit();
  Wire.begin(PIN_IMU_SDA, PIN_IMU_SCL);            // shared I2C bus: MPU6050 and VL53L0X
  Wire.setClock(400000);
#if IMU_ENABLED
  imuBegin();
#else
  Serial.println("# no imu on this robot (heading from the encoders)");
#endif
#if TOF_SCANNER_ENABLED
  tofBegin();
#endif
#if ULTRASONIC_ENABLED
  usBegin();
#endif
#if ENCODERS_ENABLED
  encodersBegin();
#endif
#if LIDAR_ENABLED
  lidarBegin();
#endif
#if ROBOT_IS_WRITER
  payloadBegin();
#endif
  if (PIN_BATTERY_ADC >= 0) analogSetPinAttenuation(PIN_BATTERY_ADC, ADC_11db);
}

void loop() {
  unsigned long now = millis();
  readPi();
  readRadio();
#if LIDAR_ENABLED
  lidarTick();
#endif
#if TOF_SCANNER_ENABLED
  scanTick(now);
#endif
#if ULTRASONIC_ENABLED
  usTick(now);
#endif
  imuTick(now);
#if ENCODERS_ENABLED
  encodersTick(now);
#endif
  batteryTick(now);
#if ROBOT_IS_WRITER
  payloadTick(now);
#endif
}
