# LivingMap: LoRa radio firmware (beacons and gateway dongle)

This folder holds the radio layer of LivingMap: the firmware that lets the beacons, the
robots and the gateway exchange the 33-byte beacon messages over LoRa.

- **Status:** firmware complete and tested on real boards (see `docs/test_report.md`).
- **Used by:** the 5 beacons and the gateway dongle (programs below), and the two robots,
  whose ESP32 (`firmware/robot_esp32/`) contains the same dongle code.

---

## 1. Where this firmware sits in LivingMap

```
   INSIDE THE BUILDING (no GPS, no internet)                               OUTSIDE
 +-------------------------------------------------------+   +----------------------------+
 |  Writer robot                                         |   |  Gateway                   |
 |  [Raspberry Pi]--UART--[robot ESP32] ~~ WRITE ~~> B2  |   |  [DONGLE]--USB--[Pi]       |
 |                                                 |      |   |          |                 |
 |        Beacon B3 ~~ADVERT~~> B2 ~~relay~~> B1 ~~~~~~~~~~~~~~~~~~~~>   v                 |
 |                                                       |   |   database, GPS, uplink    |
 |  Executor robot                                       |   |          |                 |
 |  [Raspberry Pi]--UART--[robot ESP32] ~~ RESOLVE ~~> B2|   |   Command post             |
 +-------------------------------------------------------+   +----------------------------+

  ~~~ = LoRa radio          --USB-- / --UART-- = text lines (dongle protocol, section 5)
```

Every arrow drawn with `~~~` goes through this firmware. There are **8 radios**, all the
same radio hardware (ESP32 + Ai-Thinker Ra-02, 433 MHz):

| Where | How many | Program | Job |
|---|---|---|---|
| Beacons | 5 | **beacon** (this folder) | Store one memory, repeat it, relay the others |
| Gateway | 1 | **dongle** (this folder) | Lets the gateway's Raspberry Pi hear every beacon |
| Writer robot | 1 | **robot_esp32** (contains the dongle code) | Lets the Writer write a memory into a new beacon |
| Executor robot | 1 | **robot_esp32** (contains the dongle code) | Lets the Executor read beacons and write back "resolved" |

A **dongle** gives a Raspberry Pi a LoRa radio. The Pi decides *what* to send; the dongle
only carries messages between the serial line and the air, and never changes them.

---

## 2. The programs in this folder

| Program | Folder to upload | Runs on | What it does |
|---|---|---|---|
| **beacon** | `ready_to_upload/beacon/beacon.ino` | the 5 beacons | Waits blank for the Writer's WRITE, stores it in flash, advertises it every ~10 s, relays the other beacons' messages once, applies RESOLVE / SUSPECT, records its next beacon |
| **dongle** | `ready_to_upload/dongle/dongle.ino` | the gateway board (the robots use `firmware/robot_esp32/`) | Converts USB text lines (`TX ...`) into radio packets, and radio packets into USB lines (`RX ...`) |
| **radio_check** | `ready_to_upload/radio_check/radio_check.ino` | any board, first day | Checks the wiring: the Ra-02 must answer `0x12`. It never transmits |
| **writer_test** | `ready_to_upload/writer_test/writer_test.ino` | one spare ESP32 on a laptop (optional) | Tests the beacons without a robot: type `WRITE 2`, `RESOLVE 2` or `LIST` in the Serial Monitor (115200 baud). Edit its `MAP` table for your arena |

**Bench test without ROS** (`tools/lora_link.py`, needs `pip install pyserial`), from a Pi or a
laptop with the gateway dongle on USB:
```
python3 tools/lora_link.py write   --port /dev/ttyUSB0 --preset 2   # write beacon 2, wait for its confirmation
python3 tools/lora_link.py resolve --port /dev/ttyUSB0 --preset 2   # mark its event RESOLVED
python3 tools/lora_link.py listen  --port /dev/ttyUSB0              # print every beacon heard
```
During the mission, `lora_bridge` (ROS) does the same steps automatically. **Only one blank
beacon switched on at a time:** a blank beacon accepts any WRITE.

---

## 3. What travels through the air: 34 bytes

Every radio packet is **1 message-type byte + the 33-byte beacon frame**:

```
 byte 0      bytes 1 to 33
+------+--------------------------------------------------------------+
| type |  33-byte frame, EXACTLY as protocol.py encode() makes it      |
+------+--------------------------------------------------------------+
  1 = ADVERT     what / where / when + CRC32 fingerprint (bytes 30-33)
  2 = WRITE
  3 = RESOLVE
```

**The 33-byte frame is not changed.** It is the project's frame (protocol version 2) from
`src/living_map_beacons/living_map_beacons/protocol.py`: same fields, same big-endian byte
order, same CRC32 (identical to Python's `zlib.crc32`) over its first 29 bytes. A relay
forwards the 34 bytes **unchanged**, so the fingerprint is checked end to end.

**Why the extra byte:** the frame alone cannot say what a packet is for.
A freshly dropped beacon could not tell "the Writer gives you your memory" from "a neighbour
advertises its memory", and would become a copy of the first frame it hears. The type byte
fixes that:

| Type | Name | Sent by | Who acts on it | Relayed? |
|---|---|---|---|---|
| 1 | **ADVERT** | a beacon, its own memory, every ~10 s | everyone; the gateway stores it | **yes**, once per (beacon ID, sequence) |
| 2 | **WRITE** | the Writer, right after dropping a beacon | the blank beacon (or the beacon named in the frame, to rewrite it) | no |
| 3 | **RESOLVE** | an Executor, next to the beacon | the beacon named in the frame | no |

Details: `docs/message_types.md`. The three values live in one place: `lib/message/message.h`.

---

## 4. How a beacon behaves

1. **Starts blank.** It accepts **only a WRITE**. It ignores everything else.
2. **WRITE accepted:** it stores the frame in **flash** (the memory survives a reset or a
   battery change) and advertises it at once, as the Writer's confirmation.
3. **Advertises** its memory every **10 s** (+ a random 0-1 s, so beacons drift apart).
4. **Relays** every other beacon's ADVERT **once**: only with a valid CRC, never its own,
   after a **random 50-500 ms delay** (so two relays rarely transmit together), and never the
   same (beacon ID, sequence) twice within **60 s**. The relayed packet is byte for byte the
   received one.
5. **Next link:** when it hears a new beacon whose "previous beacon" is itself, it records it
   as its "next beacon" under a new sequence number (same rule as the simulation's `node.py`).
6. **RESOLVE** (Executor write-back): accepted only if mission, beacon ID, event type and
   position match its memory, and never for a navigation beacon. It marks **its own** copy
   RESOLVED, with sequence = max(mine, request) + 1, then advertises it.
7. **SUSPECT** (repository protocol, section 6): same message type 3, but with **confidence 0**
   and no RESOLVED flag. Same checks; the beacon sets its own confidence to 0.
8. **Serial commands** (USB, for tests): `HELP`, `SHOW` (memory in words), `STATUS`
   (counters and settings), `ERASE` (back to blank).

Rules and their origin in the Python code: `docs/beacon_firmware.md`.

---

## 5. How the dongle talks to the Raspberry Pi

USB serial, **115200 baud**, one text line per message, ending with a newline:

| The Pi sends | The dongle answers |
|---|---|
| `TX <hex>` (34 bytes = 68 hex digits) | `OK` when sent, or `ERR bad_hex` / `bad_length` / `bad_type` / `bad_crc` / `bad_version` / `radio_not_ready` / `send_failed` |
| `PING` | `PONG` |
| anything else | `ERR unknown_command` |
| `STATUS` | `STATUS radio=Ra-02 ready=1 freq=433500000 sf=7 ... tx=.. rx=..` |
| (nothing: a packet arrives) | `RX <rssi> <snr> <hex>` at any time |

Lines starting with `#` are messages for humans: programs ignore them.

Example, the Writer writes the victim beacon B2 (test vector V2):
```
TX 0202040001000200016AFD86FC0145008C119400C801035A000100000E1099EA8F53
OK
```
and the gateway's dongle then prints the beacon's advert:
```
RX -98 7.25 0102040001000200016AFD86FC0145008C119400C801035A000100000E1099EA8F53
```
Byte 0 (`01`) is the type; bytes 1-33 are decoded with `protocol.decode()`.

Full specification: `docs/dongle_protocol.md`. A ready Python tool (pyserial) is
in `tools/dongle_tool.py` (`send`, `listen`, `ping`, `status`).

---

## 6. Radio settings (identical on all 8 boards)

All settings are in **one file**: `lib/config/livingmap_config.h`.

| Setting | Value | Why |
|---|---|---|
| Frequency | **433.5 MHz** | 433 MHz band confirmed by the organisers; a 125 kHz channel at 433.5 MHz stays fully inside 433.05-434.79 MHz |
| Spreading factor | **SF7** | Shortest airtime (~77 ms per 34-byte packet) |
| Bandwidth | **125 kHz** | Standard LoRa value |
| Coding rate | **4/5** | Standard; least overhead |
| Sync word | **0x12** | The network code: all boards must use the same |
| Transmit power | **2 dBm** | Lowest, on purpose: on a tabletop map, beacons must need each other to reach the gateway, so relaying is visible |
| Advertising period | **10 s** | Keeps each beacon under ~4 % airtime. The repository simulation uses 3 s; to adjust when the legal duty cycle is confirmed |
| Fake/real switch | `USE_FAKE_RADIO 0` | 0 = real Ra-02 (default). 1 = fake radio, to test without hardware |

**Boards with different frequency, SF, bandwidth or sync word never hear each other, and no
error is shown.** Always upload every board from the same settings file.

*Test-only values:* without antennas, the tests used SF10 and 10 dBm (see
`docs/test_report.md`). With the real antennas, use the values above.

---

## 7. Hardware and wiring

Per board: ESP32 DevKit + Ai-Thinker Ra-02 (SX1278, 433 MHz) + 433 MHz IPX antenna.

| Ra-02 pin | ESP32 pin | Role |
|---|---|---|
| 3.3V | **3V3** (never VIN / 5V) | power |
| GND | GND | ground |
| SCK | GPIO 18 | SPI clock |
| MISO | GPIO 19 | chip to ESP32 |
| MOSI | GPIO 23 | ESP32 to chip |
| NSS | GPIO 5 | chip select |
| RST | GPIO 14 | chip reset |
| DIO0 | GPIO 26 | "packet done" signal |

On the boards, GPIO 18 is printed `G18` or `D18` depending on the board model. Read the
Ra-02 adapter's pin names on the board itself. **Connect the antenna before powering a
board that transmits.** Details and bring-up steps: `docs/radio_settings.md`,
`docs/bring_up_checklist.md`.

---

## 8. Getting started (Windows, Arduino IDE 2)

1. **Arduino IDE:** File, Preferences, "Additional boards manager URLs":
   `https://espressif.github.io/arduino-esp32/package_esp32_index.json`. Then Boards Manager:
   install **esp32 by Espressif Systems**. Library Manager: install **LoRa** by Sandeep Mistry.
2. **Board:** Tools, Board, **ESP32 Dev Module**.
3. **USB driver:** if no COM port appears, open Device Manager. A yellow "CP2102 USB to UART
   Bridge Controller" needs the **CP210x Universal Windows Driver** from silabs.com (install
   `silabser.inf`). Some boards use a CH340 chip (driver from wch-ic.com). Also try another
   cable: many phone cables only charge.
4. **Open** `ready_to_upload/<program>/<program>.ino` **from an extracted folder**, never by
   double-clicking inside the zip (Windows opens zip files read-only and the IDE then cannot
   find `livingmap_config.h`). All the program's files must appear as tabs.
5. **Upload.** If it stops at `Connecting....`, hold the **BOOT** button until `Writing` starts.
6. **Serial Monitor:** 115200 baud, "New Line". Press EN / RST to see the start-up lines.

First day with new boards: `radio_check` on every board, then `docs/test_plan_2_boards.md`.
After **any** change in `lib/` or `firmware/`, run `python3 tools/bundle_sketch.py --all` to
remake the `ready_to_upload/` folders.

---

## 9. How the rest of LivingMap uses this firmware

| Part | What it does with the radio |
|---|---|
| Beacons | Run `beacon`: store, advertise, relay, apply RESOLVE / SUSPECT |
| Writer | After a drop, sends `TX 02<frame>` (WRITE) and waits for the new beacon's ADVERT as confirmation; resends every ~3 s (`living_map_lora/jobs.py`) |
| Executor | Sends `TX 03<frame>` for RESOLVE (RESOLVED flag) or SUSPECT (confidence 0); resends until the beacon's ADVERT confirms it |
| Gateway | Reads `RX` lines from its dongle, drops byte 0, decodes bytes 1-33 with `protocol.decode()` |
| Robot telemetry, E-STOP | Travel as ADVERT frames with reserved beacon IDs (0xFF00 and above), so the beacons relay them with no firmware change (`living_map_lora/messages.py`) |

Fixed choices: 34 bytes on air (1 type byte + frame); advertising period 10 s; each
(beacon ID, sequence) relayed once per 60 s; 433.5 MHz at low power for the demonstration
arena; no reed switch, so each beacon is switched on when it is placed.

**Demo-day rules:** same settings file on every board; `ERASE` every beacon before each take
(memories are kept in flash on purpose); switch beacons on one at a time as they are placed.

---

## 10. Known limits

- **No protection against deliberate fake messages:** the CRC catches damage, not lies.
- **Half duplex:** a board cannot receive while it transmits (~77 ms). Random delays make
  collisions rare, not impossible.
- **Range, collisions and the right power on the real map** can only be measured with the
  final boards and antennas (tests 9 and 10 in `docs/test_report.md`).

---

## 11. Folder map

```
README.md                    this file
docs/
  message_types.md           the 1-byte message type (34 bytes on air)
  dongle_protocol.md         USB line protocol between dongle and Raspberry Pi
  beacon_firmware.md         every beacon rule and where it comes from in the Python code
  radio_settings.md          settings sheet, wiring table, facts and assumptions
  bring_up_checklist.md      first day with new boards + demo-day checklist
  test_plan_2_boards.md      step-by-step test with 2 boards (A = dongle, B = beacon)
  test_report.md             what was tested on real hardware, and the results
firmware/                    source code of the programs
  beacon/  dongle/  radio_check/  writer_test/
lib/                         code shared by the programs
  config/livingmap_config.h  ALL settings (radio, pins, timings, fake/real switch)
  beacon_frame/              33-byte frame: encode, decode, CRC32 (same bytes as protocol.py)
  message/                   type byte + frame, hex text, frame printed in words
  radio/                     one radio interface: real Ra-02 or fake radio
ready_to_upload/             the programs, each in one folder, ready for the Arduino IDE
tools/
  bundle_sketch.py           remakes ready_to_upload/ from firmware/ and lib/
  dongle_tool.py             send / listen / ping / status through a dongle (pyserial)
  lora_link.py               write (with confirmation) / resolve / listen beacons without ROS
  make_frame.py              builds a 34-byte message from field values (uses protocol.py)
test_vectors/
  test_vectors.md            5 reference frames made by protocol.py (the "correct answers")
  gen_test_vectors.py        regenerates them from src/living_map_beacons/protocol.py
```

---

## 12. Words used in this folder

| Word | Meaning |
|---|---|
| **LoRa** | A long-range, low-power radio. It sends small messages slowly but far, by encoding data in "chirps" |
| **Frame** | One beacon message: always 33 bytes, each byte with a fixed meaning (what / where / when) |
| **CRC32** | A 4-byte fingerprint at the end of the frame. If one bit changes on the way, the fingerprint no longer matches and the message is rejected |
| **Hex** | A short way to write bytes: 2 characters per byte (`FF` = 255) |
| **Relay** | A beacon re-sending a neighbour's message once, so it reaches the gateway hop by hop |
| **Sequence** | The version number of a memory; a higher number replaces an older one |
| **RSSI / SNR** | Signal strength (dBm) and how far the signal is above the noise (dB) |
| **SF (spreading factor)** | How long each chirp lasts: higher = longer range but slower |
| **Duty cycle** | The share of time a radio is allowed to transmit |
| **Dongle** | An ESP32 + Ra-02 board plugged into a Raspberry Pi by USB, giving it a LoRa radio |
| **Driver** | A program on the PC that lets Windows talk to the board's USB chip (CP2102 or CH340) |
