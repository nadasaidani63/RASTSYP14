// my_scanner.cpp - ToF scanner: 3 x VL53L0X on one servo (Executor).
//
// STARTER written from your sketch (Adafruit_VL53L0X + ESP32Servo, setID with XSHUT).
// Replace it with your own code; keep the two functions of my_scanner.h and the "S" line.
// Changes from your sketch:
//   - XSHUT pins 25, 33, 15 (16/17 are the LD06 pins and 18 is the LoRa SCK on this board);
//   - no Serial.begin / Wire.begin (the robot firmware does them);
//   - the loop is non-blocking (millis), so the radio, IMU and encoders keep running.
// Libraries: "Adafruit_VL53L0X" by Adafruit, "ESP32Servo" by Kevin Harrington (Library Manager).
#include <Arduino.h>
#include "robot_config.h"
#if TOF_SCANNER_ENABLED
#include <Wire.h>
#include <ESP32Servo.h>
#include "Adafruit_VL53L0X.h"
#include "my_scanner.h"

static Adafruit_VL53L0X lox[3];
static bool loxOk[3] = {false, false, false};
static Servo scannerServo;
static int servoDeg = SCAN_SERVO_MIN;
static int stepDir = 1;
static unsigned long lastStepMs = 0;

// Give each sensor its own I2C address: all off, then wake them one at a time.
static void setID() {
  for (int k = 0; k < 3; k++) {
    pinMode(PIN_TOF_XSHUT[k], OUTPUT);
    digitalWrite(PIN_TOF_XSHUT[k], LOW);
  }
  delay(10);
  for (int k = 0; k < 3; k++) {
    digitalWrite(PIN_TOF_XSHUT[k], HIGH);
    delay(10);
    if (!lox[k].begin(TOF_ADDR[k], false, &Wire, Adafruit_VL53L0X::VL53L0X_SENSE_LONG_RANGE)) {
      Serial.printf("ERR tof_%d_not_found\n", k + 1);
      continue;
    }
    lox[k].startRangeContinuous(33);   // a new distance every 33 ms
    loxOk[k] = true;
  }
}

void myScannerBegin() {
  setID();
  scannerServo.setPeriodHertz(50);
  scannerServo.attach(PIN_SCAN_SERVO, 500, 2400);
  scannerServo.write(servoDeg);
  lastStepMs = millis() + 300;         // let the servo reach the start position
  Serial.printf("# tof scanner: sensors %d %d %d\n", loxOk[0], loxOk[1], loxOk[2]);
}

void myScannerTick(unsigned long nowMs) {
  if ((long)(nowMs - lastStepMs) < (long)SCAN_SETTLE_MS) return;
  int mm[3] = {0, 0, 0};
  for (int k = 0; k < 3; k++) {
    if (!loxOk[k] || !lox[k].isRangeComplete()) continue;
    uint16_t r = lox[k].readRange();
    if (lox[k].readRangeStatus() == 0 && r >= 20 && r < TOF_MAX_MM) mm[k] = r;
  }
  Serial.printf("S %d %d %d %d\n", servoDeg, mm[0], mm[1], mm[2]);

  int next = servoDeg + stepDir * SCAN_STEP_DEG;       // sweep back and forth
  if (next > SCAN_SERVO_MAX || next < SCAN_SERVO_MIN) {
    stepDir = -stepDir;
    next = servoDeg + stepDir * SCAN_STEP_DEG;
  }
  servoDeg = next;
  scannerServo.write(servoDeg);
  lastStepMs = nowMs;
}
#endif
