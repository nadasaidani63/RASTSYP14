# Bring-up checklist (the day the boards arrive)

Do the steps in order, one board at a time. Write the results in the table at the end.

## A. Before powering anything

- [ ] Test boards without an IPX antenna: solder a **17.3 cm straight wire** (quarter wave at
      433 MHz) to the Ra-02's ANT pad, keep it vertical, and keep the power at 2 dBm.

- [ ] Antenna (433 MHz, IPX) clicked onto the Ra-02. **Never transmit without it.**
- [ ] Wiring exactly as `docs/radio_settings.md`: 3.3V (never 5 V), GND, SCK 18, MISO 19,
      MOSI 23, NSS 5, RESET 14, DIO0 26. Check every solder joint (shiny, no bridges).
- [ ] Pad names printed on the Ra-02 match the table (the datasheet could not be checked by us).
- [ ] Label each board: A, B, C... and note which one is which role.
- [ ] USB cable is a **data** cable (the board shows up as a port in the Arduino IDE).

## B. Software, once

- [ ] Arduino IDE 2 + ESP32 board package (Espressif) + library **LoRa** (Sandeep Mistry, 0.8.0).
- [ ] `lib/config/livingmap_config.h`: `#define USE_FAKE_RADIO 0` (the default here). After any
      change in `lib/` or `firmware/`: `python3 tools/bundle_sketch.py --all`.
- [ ] Board selected: "ESP32 Dev Module". Serial Monitor: 115200 baud, line ending "Newline".
- [ ] If the LoRa library does not compile with your ESP32 board package, copy the first error
      lines; trying an older ESP32 board package version (2.0.x) is the usual first step.

## C. Each board: radio_check

- [ ] Upload `ready_to_upload/radio_check/radio_check.ino`.
- [ ] `Step 1: version register 0x42 = 0x12` → the Ra-02 answers over SPI.
      If `0x00` / `0xFF` / other: follow the 5 points it prints; it retries every 5 s.
- [ ] `Step 2: OK` → library started, our settings applied.
- [ ] `Step 3: background RSSI between ... dBm` → write it down (quiet room: well below -90 dBm).
- [ ] The board boots normally every time (GPIO 5 is a boot pin, GPIO 14 toggles at boot:
      we expect no problem, this confirms it).

## D. Two boards talking

- [ ] `docs/test_plan_2_boards.md`, steps 1 to 11 (A = dongle, B = beacon).

## E. Values to confirm and write in `docs/radio_settings.md`

- [ ] Organisers: maximum power, duty cycle, exact band edges at 433 MHz.
- [ ] Real airtime of one 34-byte packet (expected about 77 ms at SF7 / 125 kHz).
- [ ] Is the range at 2 dBm short enough that relaying is visible on the tabletop?
      If one beacon reaches everything, keep 2 dBm and add walls/distance.

| Board | Role | 0x42 = 0x12? | Noise (dBm) | Notes |
|---|---|---|---|---|
| A | | | | |
| B | | | | |

## F. Demo day (the video)

- [ ] All boards flashed from the same settings file (check `STATUS` on the dongles: same freq/sf/sw).
- [ ] Every beacon: `ERASE` before the take (the memory survives resets on purpose).
- [ ] Beacons stay **off** until placed, then switched on one at a time (no reed switch in our kit:
      a blank beacon takes the first WRITE it hears).
- [ ] Gateway dongle connected and listening before the Writer starts.
- [ ] Relaying visible: switch one middle beacon off and check a deeper beacon stops arriving.
