// scanner_esp32.ino - the ToF "LiDAR" on its OWN ESP32: 3 x VL53L0X on one servo.
//
// This board only scans. It prints one line per servo position:
//     S <servo_deg> <mm_1> <mm_2> <mm_3>        (0 = nothing seen)
// on UART2 (to the robot ESP32, which passes the line to the Raspberry Pi) and on USB
// (so you can test this board alone with the serial monitor).
//
// Wiring (docs/IMPLEMENTATION_GUIDE.md, steps 1.3 to 1.5):
//   VL53L0X x3 : VIN -> 3V3, GND, SDA -> 21, SCL -> 22, XSHUT 1/2/3 -> 25 / 33 / 15
//   Servo      : signal -> 13, power from a separate 5 V rail, common GND
//   Link       : GPIO17 (TX2) -> robot ESP32 GPIO16 (RX2), GND -> GND
//
// Libraries (Library Manager): "Adafruit_VL53L0X" by Adafruit, "ESP32Servo".
// Serial monitor: 115200 baud.
//
// The servo and range values must stay equal to those in firmware/robot_esp32/robot_config.h
// (SCAN_*, TOF_MAX_MM), which match config/hardware/executor.yaml.
#include <Arduino.h>
#include <Wire.h>
#include <ESP32Servo.h>
#include "Adafruit_VL53L0X.h"

const int PIN_SDA = 21;
const int PIN_SCL = 22;
const int PIN_XSHUT[3] = {25, 33, 15};
const uint8_t TOF_ADDR[3] = {0x30, 0x31, 0x32};
const int PIN_SCAN_SERVO = 13;
const int PIN_LINK_TX = 17;
const int PIN_LINK_RX = 16;               // not wired: this board only talks
const long LINK_BAUD = 115200;            // = SCANNER_LINK_BAUD in robot_config.h

const int SCAN_SERVO_MIN = 30;
const int SCAN_SERVO_MAX = 145;
const int SCAN_STEP_DEG = 5;
const unsigned long SCAN_SETTLE_MS = 45;  // servo move + one 33 ms measurement
const int TOF_MAX_MM = 2000;
const unsigned long STATUS_PERIOD_MS = 5000;

Adafruit_VL53L0X lox[3];
bool loxOk[3] = {false, false, false};
Servo scannerServo;
int servoDeg = SCAN_SERVO_MIN;
int stepDir = 1;
unsigned long lastStepMs = 0;
unsigned long lastStatusMs = 0;

// Same line on the link and on USB.
static void say(const char* text) {
  Serial2.println(text);
  Serial.println(text);
}

// All sensors start at address 0x29: keep them off, then wake and renumber one at a time.
static void setupSensors() {
  for (int k = 0; k < 3; k++) {
    pinMode(PIN_XSHUT[k], OUTPUT);
    digitalWrite(PIN_XSHUT[k], LOW);
  }
  delay(10);
  for (int k = 0; k < 3; k++) {
    digitalWrite(PIN_XSHUT[k], HIGH);
    delay(10);
    loxOk[k] = lox[k].begin(TOF_ADDR[k], false, &Wire, Adafruit_VL53L0X::VL53L0X_SENSE_LONG_RANGE);
    if (loxOk[k]) {
      lox[k].startRangeContinuous(33);
    } else {
      digitalWrite(PIN_XSHUT[k], LOW);    // keep a failed sensor off the bus (it may still be at 0x29)
    }
  }
}

static void printStatus() {
  char out[48];
  snprintf(out, sizeof(out), "# tof scanner: sensors %d %d %d", loxOk[0], loxOk[1], loxOk[2]);
  say(out);
  for (int k = 0; k < 3; k++) {
    if (loxOk[k]) continue;
    snprintf(out, sizeof(out), "ERR tof_%d_not_found", k + 1);
    say(out);
  }
}

void setup() {
  Serial.begin(115200);
  Serial2.begin(LINK_BAUD, SERIAL_8N1, PIN_LINK_RX, PIN_LINK_TX);
  delay(300);
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  setupSensors();
  scannerServo.setPeriodHertz(50);
  scannerServo.attach(PIN_SCAN_SERVO, 500, 2400);
  scannerServo.write(servoDeg);
  printStatus();
  lastStepMs = millis() + 300;            // let the servo reach the start position
}

void loop() {
  unsigned long now = millis();
  if (now - lastStatusMs >= STATUS_PERIOD_MS) {
    lastStatusMs = now;
    printStatus();
  }
  if ((long)(now - lastStepMs) < (long)SCAN_SETTLE_MS) return;

  int mm[3] = {0, 0, 0};
  for (int k = 0; k < 3; k++) {
    if (!loxOk[k] || !lox[k].isRangeComplete()) continue;
    uint16_t r = lox[k].readRange();
    if (lox[k].readRangeStatus() == 0 && r >= 20 && r < TOF_MAX_MM) mm[k] = r;
  }
  char out[48];
  snprintf(out, sizeof(out), "S %d %d %d %d", servoDeg, mm[0], mm[1], mm[2]);
  say(out);

  int next = servoDeg + stepDir * SCAN_STEP_DEG;   // sweep back and forth
  if (next > SCAN_SERVO_MAX || next < SCAN_SERVO_MIN) {
    stepDir = -stepDir;
    next = servoDeg + stepDir * SCAN_STEP_DEG;
  }
  servoDeg = next;
  scannerServo.write(servoDeg);
  lastStepMs = now;
}
