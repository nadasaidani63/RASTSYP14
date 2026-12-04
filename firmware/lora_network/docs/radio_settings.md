# LivingMap radio settings sheet (v0.1)

**Every radio in the project** (5 beacons, 3 USB dongles, test boards) must use exactly these
settings. If one value differs, the boards hear **nothing** and give **no error**.
The values live in one file: `lib/config/livingmap_config.h`. Change them there, nowhere else.

## Hardware

| Item | Value |
|---|---|
| Microcontroller | ESP32 DevKit (classic ESP32) |
| Radio module | Ai-Thinker **Ra-02** (Semtech **SX1278**), 433 MHz band |
| Antenna | 433 MHz, IPX (U.FL) connector. **Connect it before powering the board.** |
| Arduino library | "LoRa" by Sandeep Mistry, version **0.8.0** (Arduino Library Manager) |

## Radio settings

| Setting | Value | Where it comes from |
|---|---|---|
| Frequency | **433.5 MHz** (433 500 000 Hz) | A 125 kHz channel centred on 433.5 MHz covers 433.4375-433.5625 MHz, fully inside the 433.05-434.79 MHz band. 433.0 MHz would put half the channel below 433.05 MHz. The 433 MHz band is confirmed by the organisers; the exact band edges are **to confirm** with them. |
| Spreading factor | **SF7** | Shortest airtime (about 72-77 ms for 33-34 bytes). |
| Bandwidth | **125 kHz** | Library default. |
| Coding rate | **4/5** | Library default. |
| Sync word | **0x12** | Library and chip default. To change it, change it on **all** boards at once. |
| Preamble | **8 symbols** | Library default. |
| Header | **explicit** | Library default (`beginPacket()` with no argument). |
| Radio CRC | **on** | Our choice: the chip drops damaged packets itself. Our 33-byte frame still has its own CRC32. |
| TX power | **2 dBm** (PA_BOOST) | Lowest value the library allows. Tabletop demo; the legal limit is **to confirm**. |
| Packet size | 34 bytes (1 message type + 33-byte frame) | Type byte + unchanged frame (see `message_types.md`). |
| Receive method | Polling with `LoRa.parsePacket()` | No interrupt; DIO0 is wired but not used by our code. |

## Wiring: ESP32 DevKit to Ra-02 (identical on all 8 boards)

| Ra-02 pin | ESP32 pin | Role |
|---|---|---|
| 3.3V | **3V3** | Power. **Never 5 V.** |
| GND | **GND** | Ground (connect every GND pad of the Ra-02 you use) |
| SCK | **GPIO 18** | SPI clock |
| MISO | **GPIO 19** | Data radio -> ESP32 |
| MOSI | **GPIO 23** | Data ESP32 -> radio |
| NSS | **GPIO 5** | Chip select (LOW = talking to the radio) |
| RESET | **GPIO 14** | Radio reset (LOW = reset) |
| DIO0 | **GPIO 26** | "Packet done" signal (not used yet, wire it anyway) |

### Review of this wiring

- **OK:** SCK 18, MISO 19, MOSI 23 and NSS 5 are the ESP32's usual "VSPI" pins, so they match
  what the SPI library expects. The firmware also passes them explicitly (`SPI.begin(18, 19, 23, 5)`).
- **OK, with a note:** GPIO 5 is one of the ESP32's boot "strapping" pins. A chip-select line
  that idles HIGH should not disturb booting. *(General ESP32 knowledge, to verify on the first board.)*
- **OK, with a note:** GPIO 14 is not a strapping pin, but it can toggle briefly while the
  ESP32 boots. On the RESET line this can only reset the Ra-02, and the firmware resets it
  anyway at start-up. *(General ESP32 knowledge, to verify.)*
- **OK:** DIO0 on GPIO 26 can take an interrupt if we need one later.
- **Not verified:** the Ra-02 pad names and the PA_BOOST output come from general knowledge,
  because the Ai-Thinker datasheet could not be downloaded from this environment. **Check the
  names printed next to the pads on your module** before soldering.

## Facts and assumptions

**Facts from the LoRa library source code (v0.8.0, `src/LoRa.cpp`):**
- `LoRa.begin()` resets the chip (RESET low 10 ms, then 10 ms), reads register 0x42 and fails
  unless it reads **0x12**.
- `LoRa.begin()` sets the power to **17 dBm**: our code calls `setTxPower(2)` after it.
- `setTxPower` on PA_BOOST accepts 2 to 20 and clamps other values.
- `parsePacket()` works by polling over SPI and does not need DIO0. It drops packets whose
  radio CRC is wrong.
- `endPacket()` waits until the transmission is finished, with no timeout.
- `packetRssi()` uses the low-frequency offset (-164) below 525 MHz, so it is correct for 433 MHz.

**Assumptions (to check on bring-up day or with the organisers):**
- The legal power and duty cycle at 433 MHz in Tunisia (not yet confirmed).
- 433.5 MHz is inside the allowed sub-band.
- The Ra-02 transmits through PA_BOOST (if the power seems far too low, this is the first suspect).
- Confirmed on real boards (28/11/2026): the ESP32 board package compiles the LoRa library,
  and both test Ra-02 modules answer 0x12 (see `docs/test_report.md`).

## Change log

| Version | Date | Change |
|---|---|---|
| 0.1 | 2026-11-20 | First version |
