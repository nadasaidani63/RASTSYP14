// robot_config.h - settings of the ROBOT ESP32 (Writer and Executor).
//
// The radio settings are NOT here: they stay in livingmap_config.h, which must be
// byte-for-byte identical on all LoRa boards (beacons, gateway dongle, both robots).
//
// Pin numbers follow the Writer wiring diagram (docs/IMPLEMENTATION_GUIDE.md, step 2). The Executor uses the same ESP32 wiring minus the
// payload (no servo, no MQ2, no flame sensor, no DHT22).
#pragma once

// ======================================================================
// 1. WHICH ROBOT IS THIS BOARD IN?   1 = Writer (payload fitted), 0 = Executor
// ======================================================================
#ifndef ROBOT_IS_WRITER
#define ROBOT_IS_WRITER 1
#endif

// ======================================================================
// 2. Link to the Raspberry Pi
// ======================================================================
// ESP32 TX0/RX0 <-> Pi UART (Pi GPIO15 RXD / GPIO14 TXD, /dev/ttyAMA0; on a Pi 4 add
// dtoverlay=disable-bt so GPIO14/15 get the full UART: the mini UART cannot do 921600).
// UART0 is also the USB port: unplug the USB cable after flashing, otherwise the USB
// chip and the Pi both drive the ESP32 RX pin.
// 921600 baud carries the LiDAR stream (~40 kB/s of text) with margin.
const long LINK_BAUD = 921600;

// ======================================================================
// 3. LoRa Ra-02 - same wiring as the beacons and the dongle (see livingmap_config.h):
//    NSS 5, SCK 18, MISO 19, MOSI 23, RST 14, DIO0 26
// ======================================================================

// ======================================================================
// 4. IMU MPU6050 (I2C) - SDA 21, SCL 22, AD0 to GND -> address 0x68
// ======================================================================
const int  PIN_IMU_SDA = 21;
const int  PIN_IMU_SCL = 22;
const uint8_t IMU_ADDR = 0x68;
const unsigned long IMU_PERIOD_MS = 20;        // 50 Hz to the Pi
const unsigned long IMU_CALIBRATION_MS = 1500; // robot must stand still at power-on

// ======================================================================
// 5. LiDAR - TX of the LiDAR -> level shifter -> GPIO16 (UART2 RX), motor_en -> GPIO17
// ======================================================================
// Default parser: LDROBOT LD06 / LD19 (230400 baud, 47-byte packets, CRC8).
// If your LiDAR is another model, set LIDAR_FORWARD_LD06 0: the ESP32 then forwards
// raw bytes ("LR <hex>") and you must use a matching decoder, or plug the LiDAR into
// the Pi with a USB-UART adapter and use the vendor ROS 2 driver instead.
#define LIDAR_ENABLED 1
#define LIDAR_FORWARD_LD06 1
const int  PIN_LIDAR_RX = 16;
const int  PIN_LIDAR_MOTOR_EN = 17;
const long LIDAR_BAUD = 230400;
// LD06/LD19: the PWM pin must be held LOW (grounded) to use the internal speed loop.
// Set to HIGH only if your model's "motor enable" is active-high.
const int  LIDAR_MOTOR_ON_LEVEL = 0;   // 0 = LOW, 1 = HIGH

// ======================================================================
// 6. Battery voltage (optional; not in the Cirkit drawing)
// ======================================================================
// Wire the 12 V pack through a divider (e.g. 47k top / 10k bottom -> 12.6 V gives 2.2 V)
// to GPIO35 (input-only, free). Set to -1 if not wired: the Pi then uses its battery model.
const int   PIN_BATTERY_ADC = -1;
const float BATTERY_DIVIDER_RATIO = (47.0f + 10.0f) / 10.0f;
const unsigned long BATTERY_PERIOD_MS = 1000;

// ======================================================================
// 6b. Track encoders (TP101 tank chassis: one motor + one encoder per track)
// ======================================================================
// Counted by the ESP32 PCNT hardware (no missed pulses, no CPU load) and sent to the
// Pi as "ENC <left> <right> <esp_ms>" (cumulative counts) every ENCODER_PERIOD_MS.
// Power the encoders from 3V3 so their outputs are 3.3 V (a 5 V-only encoder needs a
// divider or the level shifter on each output).
//   left  track: A -> GPIO32, B -> GPIO33
//   right track: A -> GPIO36 (VP), B -> GPIO39 (VN)
// GPIO36/39 are input-only and have NO internal pull-up: open-collector (NPN) encoders
// need a 10k pull-up to 3V3 on each output. Most Hall encoder boards already have them.
// ENCODER_QUADRATURE 1: A+B channels (x4 decoding, direction measured).
// ENCODER_QUADRATURE 0: single-channel slotted-disc sensors (LM393): only A is wired,
//                       rising edges are counted and the Pi applies the commanded direction.
#define ENCODERS_ENABLED 1
#define ENCODER_QUADRATURE 1
const int PIN_ENC_LEFT_A = 32;
const int PIN_ENC_LEFT_B = 33;
const int PIN_ENC_RIGHT_A = 36;
const int PIN_ENC_RIGHT_B = 39;
const unsigned long ENCODER_PERIOD_MS = 20;    // 50 Hz
const int ENCODER_GLITCH_NS = 1000;            // also hides the GPIO36/39 ADC glitch (ESP32 errata 3.11)

// ======================================================================
// 7. Writer payload, only when ROBOT_IS_WRITER is 1
// ======================================================================
const int PIN_GAS_AO    = 34;  // MQ2 AO through the divider (max 3.3 V at the pin)
const int PIN_GAS_DO    = 27;  // MQ2 DO through the 5V->3.3V shifter (LOW = gas on most boards)
const int PIN_FLAME_DO  = 25;  // IR flame sensor DO (not in the Cirkit drawing: wire it here)
const int PIN_DHT22     = 4;   // DHT22 data, 10k pull-up to 3V3
const int PIN_SERVO     = 13;  // MG996R signal (servo powered by its own 5 V supply, common GND)

#define USE_DHT22 1            // needs the "DHT sensor library" by Adafruit (Library Manager)

const bool FLAME_ACTIVE_LOW = true;
const bool GAS_DO_ACTIVE_LOW = true;
const unsigned long GAS_WARMUP_MS = 60000;   // MQ2 heater warm-up before the baseline
const int  GAS_DELTA = 400;                  // ADC counts above clean-air baseline = gas
const unsigned long EVENT_COOLDOWN_MS = 3000;
const unsigned long ENV_PERIOD_MS = 2000;    // DHT22 report period

const int SERVO_CLOSED = 0;
const int SERVO_OPEN   = 90;
const unsigned long GATE_OPEN_MS = 400;
const int BEACONS_INIT = 5;
