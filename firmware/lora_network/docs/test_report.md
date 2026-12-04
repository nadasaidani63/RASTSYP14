# Test report: LoRa firmware on real hardware

What was run on real boards, with the exact results. Fill in the empty rows as tests are
completed, so anyone can see what is proven and what is not.

## Test hardware (28 November 2026)

Two ESP32 DevKits and two Ai-Thinker Ra-02 (SX1278, 433 MHz) modules on 8-pin adapters,
wired as in `docs/radio_settings.md`. **No antennas** (the IPX antennas come with the
final kit), so all radio tests were done with the boards 5-10 cm apart.

| Board | ESP32 | USB chip / driver | Port | Pin labels |
|---|---|---|---|---|
| A | micro-USB DevKit | CP2102 (Silicon Labs CP210x driver needed on Windows) | COM8 | `G18`, `G23`, ... |
| B | USB-C DevKit | recognised by Windows without extra driver | COM7 | `D18`, `D23`, ... |

## Results

| # | Test | Settings | Result |
|---|---|---|---|
| 1 | Dongle with the fake radio: `PING`, `STATUS`, `TX` of a valid frame, refusal of wrong length / bad CRC / bad type / unknown command | fake radio | **Pass** |
| 2 | `radio_check` on board A | real radio | **Pass**: chip answers `0x12`, settings applied, background noise -124 to -117 dBm |
| 3 | `radio_check` on board B | real radio | **Pass**: chip answers `0x12`, settings applied, background noise -123 to -118 dBm |
| 4 | Dongle A -> dongle B, test vector V2 (WRITE) | SF7, 2 dBm, no antennas | **Pass**: received bytes identical to the sent bytes; RSSI -117 dBm, SNR -8.5 dB (at the SF7 decoding limit) |
| 5 | Dongle B -> dongle A | SF7, 2 dBm, no antennas | Not received (B transmitted: `OK`). Link too weak without antennas |
| 6 | Dongle B -> dongle A, then A -> B | SF7, 10 dBm, no antennas | **Pass** both ways; example: RSSI -115 dBm, SNR -9.25 dB (still at the limit) |
| 7 | Beacon on board B starts on the real radio | SF10, 10 dBm (test-only) | **Pass**: `# radio: Ra-02`, `blank beacon: waiting for a WRITE` |
| 8 | Full beacon test with A = dongle, B = beacon (`docs/test_plan_2_boards.md`, steps 1-11) | SF10, 10 dBm (test-only) | *To fill in: result of each step* |
| 9 | 3-board relay chain (A -> B -> C, then B switched off) | final kit | *To do when the 8 boards arrive* |
| 10 | Range test: delivery against distance, 0/1/2 walls | final kit, antennas | *To do when the 8 boards arrive* |

## What these results mean

- **Wiring, drivers, upload and the radio library work** on our ESP32 + Ra-02 hardware.
- **The dongle firmware works on the real radio**: a frame typed on one laptop arrived
  byte for byte on the other board.
- **Without antennas, the link is at the edge** (SNR about -9 dB, while SF7 decodes down to
  about -7.5 dB). That is why some messages were lost and why the beacon test used **SF10**
  (decodes down to about -15 dB) and 10 dBm. These are **test-only settings**.
- **With the real antennas, go back to the final settings** in `lib/config/livingmap_config.h`:
  SF7 and 2 dBm (raise the power only if a beacon cannot reach its neighbour on the map).

## Also tested on a PC (development archive, not included here)

Before the hardware tests, the same code passed 164 automatic tests on a PC: the frame
library against the project's `protocol.py` (byte for byte), the dongle protocol, the fake
radio, and a simulated network of beacons (relay once, no loops, switching a relay off
breaks the chain, RESOLVE and SUSPECT rules).
