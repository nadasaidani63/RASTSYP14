# Firmware: what to flash on each board

Every board in LivingMap is an **ESP32 DevKit + Ra-02 LoRa (433 MHz)**. This page is the
one place that says which program goes on which board. Wiring, libraries and checks are in
the [implementation guide](../docs/IMPLEMENTATION_GUIDE.md) (steps 1 to 3).

| Board | Qty | Open this sketch in Arduino IDE | Setting before upload | Serial monitor |
|---|---:|---|---|---|
| Any new board (wiring check first) | — | `lora_network/ready_to_upload/radio_check/radio_check.ino` | — | 115200 |
| Writer robot ESP32 | 1 | `robot_esp32/robot_esp32.ino` | `robot_config.h`: `#define ROBOT_IS_WRITER 1` | 921600 |
| Executor robot ESP32 | 1 | `robot_esp32/robot_esp32.ino` | `robot_config.h`: `#define ROBOT_IS_WRITER 0` | 921600 |
| Executor scanner ESP32 | 1 | `scanner_esp32/scanner_esp32.ino` | — | 115200 |
| Beacon | 5 | `lora_network/ready_to_upload/beacon/beacon.ino` | — | 115200 |
| Gateway dongle (with GPS) | 1 | `lora_network/ready_to_upload/dongle/dongle.ino` | — | 115200 |

After flashing a robot ESP32, **unplug its USB cable**: its serial port is shared with the
Raspberry Pi link.

## Libraries (Arduino Library Manager)

| Library | Needed by |
|---|---|
| Board package **esp32 by Espressif (3.x)** | every board |
| **LoRa** by Sandeep Mistry (0.8.0) | every board |
| **DHT sensor library** by Adafruit | Writer |
| **Adafruit_VL53L0X** by Adafruit, **ESP32Servo** | Executor scanner ESP32 |

## Folder layout

```
firmware/
├── robot_esp32/          Robot ESP32 (Writer and Executor): LoRa, LD06 LiDAR or ToF scanner,
│   ├── robot_config.h      encoders, HC-SR04, MPU-6050, MQ2, DHT22. All pins and switches here.
│   ├── my_scanner.cpp      ToF scanner on this board (only with SCANNER_TOF)
│   └── ...                 + copies of the shared radio files (kept identical by a test)
├── scanner_esp32/        Executor ToF scanner on its own ESP32 (3 x VL53L0X on a servo):
│                           prints "S" lines to the robot ESP32 (GPIO17 -> GPIO16)
└── lora_network/         Beacons and gateway dongle
    ├── lib/                SHARED SOURCE: radio settings, 33-byte frame, radio driver, messages
    ├── firmware/           SOURCE of each program (beacon, dongle, radio_check)
    ├── ready_to_upload/    GENERATED: one self-contained folder per program, for Arduino IDE
    ├── tools/              bundle_sketch.py (regenerates ready_to_upload), dongle_tool.py, make_frame.py
    ├── test_vectors/       Example frames with their CRC (shared with the Python tests)
    └── docs/               Radio settings, protocol, bring-up checklist, test report
```

## Changing the radio code or settings

1. Edit only `lora_network/lib/` or `lora_network/firmware/`, never `ready_to_upload/`.
2. Regenerate: `python3 firmware/lora_network/tools/bundle_sketch.py --all`.
3. Copy any changed shared file (for example `livingmap_config.h`) into `robot_esp32/` too.
4. Run `python3 -m pytest tests/test_firmware_copies.py`: it fails if a copy differs.
5. Reflash **every** LoRa board: one board with different radio settings hears nothing.
