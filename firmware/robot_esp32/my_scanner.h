// my_scanner.h - the interface between the robot firmware and YOUR ToF scanner code.
//
// The robot firmware (robot_esp32.ino) only calls these two functions, on the Executor
// (TOF_SCANNER_ENABLED). Write my_scanner.cpp as you like, keeping three rules:
//
//   1. Output: one line per servo position, printed in one piece on Serial:
//          S <servo_deg> <mm_1> <mm_2> <mm_3>
//      servo_deg = the angle you wrote to the servo; mm_k = distance of sensor k in mm,
//      0 when it sees nothing. Example: "S 35 812 0 1490".
//      The Pi turns each sweep (until the servo changes direction) into /executor/scan.
//   2. myScannerTick() is called on every loop(): it must return quickly. Never use
//      delay() there (the LoRa radio, the IMU and the encoders share the same loop).
//   3. Messages for humans start with '#', errors with "ERR " (e.g. "ERR tof_2_not_found").
//      Do not call Serial.begin() or Wire.begin(): the firmware already did (921600 baud,
//      I2C on SDA 21 / SCL 22, shared with the MPU-6050 at 0x68).
#pragma once

void myScannerBegin();                     // called once in setup()
void myScannerTick(unsigned long nowMs);   // called on every loop()
