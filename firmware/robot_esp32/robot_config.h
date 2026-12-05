// robot_config.h - settings of the ROBOT ESP32 (Writer and Executor).
//
// The radio settings are NOT here: they stay in livingmap_config.h, which must be
// byte-for-byte identical on all LoRa boards (beacons, gateway dongle, both robots).
//
// Pin numbers follow docs/IMPLEMENTATION_GUIDE.md, step 1. Parts per robot (defaults):
//   Writer  : LD06 LiDAR, ultrasonic, 2 optical encoders, MQ2 gas, DHT22 (temperature: also fire)
//   Executor: ToF scanner (3 x VL53L0X on a servo), MPU6050, ultrasonic, 2 optical encoders
// Every part can be moved to the other robot with the switches below (SCANNER, IMU_ENABLED).
//
// ESP32 pin map (both robots):
//   UART0 1/3 -> Pi | LoRa 5 18 19 23 14 26 | I2C SDA 21 SCL 22 (MPU6050, VL53L0X)
//   encoders: left 32, right 36 | ultrasonic: TRIG 2, ECHO 35
//   LD06: RX 16, motor 17 | ToF scanner on this board: servo 13, XSHUT 25 33 15
//   ToF scanner on its own ESP32 (Executor default): link RX 16 only
//   Writer payload: MQ2 AO 34, MQ2 DO 27, DHT22 4 | battery divider (optional): 39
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
// There is one MPU6050: by default it is on the Executor, whose odometry needs the gyro
// most (the Writer's heading is corrected by SLAM on its LD06 LiDAR). Without an IMU the
// Pi computes the heading from the two track encoders (set use_imu_yaw: false).
#ifndef IMU_ENABLED
#define IMU_ENABLED (ROBOT_IS_WRITER ? 0 : 1)
#endif
const int  PIN_IMU_SDA = 21;
const int  PIN_IMU_SCL = 22;
const uint8_t IMU_ADDR = 0x68;
const unsigned long IMU_PERIOD_MS = 20;        // 50 Hz to the Pi
const unsigned long IMU_CALIBRATION_MS = 1500; // robot must stand still at power-on

// ======================================================================
// 5. Range scanner: a real LiDAR (LD06) or the ToF scanner (3 VL53L0X on a servo)
// ======================================================================
// Both produce the same "L <hex>" LD06 packets, so the Pi side is identical.
#define SCANNER_LD06 1
#define SCANNER_TOF  2
#define SCANNER_TOF_REMOTE 3   // the ToF scanner on its own ESP32 (firmware/scanner_esp32)
#ifndef SCANNER
#define SCANNER (ROBOT_IS_WRITER ? SCANNER_LD06 : SCANNER_TOF_REMOTE)
#endif

// SCANNER_TOF_REMOTE: scanner ESP32 GPIO17 (TX2) -> this board's GPIO16 (RX2), common GND.
// Its "S ..." lines are passed to the Pi unchanged.
#define TOF_REMOTE_ENABLED (SCANNER == SCANNER_TOF_REMOTE)
const int  PIN_SCANNER_LINK_RX = 16;
const long SCANNER_LINK_BAUD = 115200;

// 5a. LD06 LiDAR - TX of the LiDAR -> level shifter -> GPIO16 (UART2 RX), motor_en -> GPIO17
// Default parser: LDROBOT LD06 / LD19 (230400 baud, 47-byte packets, CRC8).
// If your LiDAR is another model, set LIDAR_FORWARD_LD06 0: the ESP32 then forwards
// raw bytes ("LR <hex>") and you must use a matching decoder, or plug the LiDAR into
// the Pi with a USB-UART adapter and use the vendor ROS 2 driver instead.
#define LIDAR_ENABLED (SCANNER == SCANNER_LD06)
#define LIDAR_FORWARD_LD06 1
const int  PIN_LIDAR_RX = 16;
const int  PIN_LIDAR_MOTOR_EN = 17;
const long LIDAR_BAUD = 230400;
// LD06/LD19: the PWM pin must be held LOW (grounded) to use the internal speed loop.
// Set to HIGH only if your model's "motor enable" is active-high.
const int  LIDAR_MOTOR_ON_LEVEL = 0;   // 0 = LOW, 1 = HIGH

// 5b. ToF scanner: 3 x VL53L0X (I2C 21/22, 3V3) on one servo horn, 120 degrees apart.
// SCANNER_TOF wires the scanner to THIS board and runs my_scanner.cpp. It must print one line
// per servo position, "S <servo_deg> <mm_1> <mm_2> <mm_3>" (0 = no return); the Pi turns
// the sweeps into /executor/scan. Where each sensor points is set on the Pi side
// (config/hardware/executor.yaml: tof_servo_start_deg, tof_mount_deg, tof_sweep_sign).
// All three sensors start at I2C address 0x29: each XSHUT pin keeps one off while the
// others get a new address (0x30, 0x31, 0x32) at power-on.
// Libraries (starter): "Adafruit_VL53L0X" by Adafruit, "ESP32Servo" (Library Manager).
// Pins: XSHUT on 25, 33, 15 (GPIO16/17 are the LD06 pins and GPIO18 is the LoRa SCK).
#define TOF_SCANNER_ENABLED (SCANNER == SCANNER_TOF)
const int PIN_SCAN_SERVO = 13;            // SG90/MG90 signal; servo on its own 5 V, common GND
const int PIN_TOF_XSHUT[3] = {25, 33, 15};
const uint8_t TOF_ADDR[3] = {0x30, 0x31, 0x32};
const int SCAN_SERVO_MIN = 30;            // servo sweep: 30 -> 145 -> 30 ... (115 degrees, 24 positions)
const int SCAN_SERVO_MAX = 145;
const int SCAN_STEP_DEG = 5;
const unsigned long SCAN_SETTLE_MS = 45;  // servo move + one 33 ms measurement
const int TOF_MAX_MM = 2000;              // farther (or no echo) = no return (0)

// ======================================================================
// 5c. Ultrasonic HC-SR04 (front, both robots) - TRIG -> GPIO2, ECHO -> divider -> GPIO35
// ======================================================================
// ECHO is 5 V: ECHO -> 10k -> GPIO35 -> 20k (two 10k in series) -> GND gives 3.3 V.
// Sent as "US <metres>" (-1 = no echo) and used by the Pi as a last-resort front stop.
#define ULTRASONIC_ENABLED 1
const int PIN_US_TRIG = 2;
const int PIN_US_ECHO = 35;
const unsigned long US_PERIOD_MS = 100;   // 10 Hz
const unsigned long US_TIMEOUT_US = 12000; // ~2 m max

// ======================================================================
// 6. Battery voltage (optional; not in the Cirkit drawing)
// ======================================================================
// Wire the 2200 mAh pack through a divider (e.g. 47k top / 10k bottom -> 12.6 V gives 2.2 V)
// to GPIO39 (input-only, free with single-channel encoders). Set to -1 if not wired: the Pi then uses its battery model.
const int   PIN_BATTERY_ADC = -1;
const float BATTERY_DIVIDER_RATIO = (47.0f + 10.0f) / 10.0f;
const unsigned long BATTERY_PERIOD_MS = 1000;

// ======================================================================
// 6b. Track encoders (one motor + one optical fork encoder per side)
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
#define ENCODER_QUADRATURE 0             // optical fork modules (IR slot + LM393): one channel each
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
const int PIN_FLAME_DO  = 25;  // IR flame sensor DO, only if FLAME_ENABLED (shares GPIO25 with ToF XSHUT 0)
const int PIN_DHT22     = 4;   // DHT22 data, 10k pull-up to 3V3
const int PIN_SERVO     = 13;  // dispenser servo signal, only if DISPENSER_ENABLED

#define USE_DHT22 1            // needs the "DHT sensor library" by Adafruit (Library Manager)
#define FLAME_ENABLED 0        // no IR flame sensor: fire is detected from the DHT22 temperature
#define DISPENSER_ENABLED 0    // no dispenser: beacons are placed by hand where the Writer asks
// Fire from heat (DHT22): a fire is reported when the temperature reaches FIRE_TEMP_C, or
// rises FIRE_RISE_C above the first readings. Bring the heat source within ~20 cm.
#define FIRE_FROM_HEAT 1
const float FIRE_TEMP_C = 45.0f;
const float FIRE_RISE_C = 8.0f;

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

// ======================================================================
// 8. Pin conflicts caught at compile time
// ======================================================================
#if TOF_SCANNER_ENABLED && ENCODER_QUADRATURE
#error "GPIO33 is ToF XSHUT 1: quadrature encoders (B on GPIO33) cannot be used with the ToF scanner"
#endif
#if TOF_SCANNER_ENABLED && ROBOT_IS_WRITER && (DISPENSER_ENABLED || FLAME_ENABLED)
#error "The ToF scanner uses GPIO13 and GPIO25: move the dispenser servo / flame sensor first"
#endif
