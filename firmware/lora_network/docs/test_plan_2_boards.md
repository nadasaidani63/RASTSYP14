# Test on 2 real boards: A = dongle, B = beacon

Goal: prove on real hardware what the PC tests prove in simulation: the beacon accepts a
WRITE, advertises, relays, learns its "next" beacon, applies a RESOLVE, survives a reset.
Every expected line below was computed with the project's `protocol.py` and checked against
the C++ firmware in the PC simulation.

## What you need

- 2 x (ESP32 DevKit + Ra-02 wired as in `docs/radio_settings.md`), **antennas connected**.
- One laptop with 2 USB ports (or 2 laptops), **data** USB cables.
- Arduino IDE 2 with the ESP32 board package and the **LoRa** library (Sandeep Mistry, 0.8.0).
  Open two IDE windows: one Serial Monitor per board, both at **115200 baud**, line ending
  **Newline** (or "Both NL & CR").

## Step 0: prepare and flash

1. Check `lib/config/livingmap_config.h`: `#define USE_FAKE_RADIO 0` (the default in this repository).
2. The ready folders are in `ready_to_upload/`. After ANY change in `lib/` or `firmware/`, run
   `python3 tools/bundle_sketch.py --all` to remake them.
3. Board A and B: upload `ready_to_upload/radio_check/radio_check.ino`. Each must print
   `Step 1: version register 0x42 = 0x12` and `RESULT: RADIO OK`. Note the noise level.
   If not: follow the checklist it prints (`docs/bring_up_checklist.md`).
4. Board A: upload `ready_to_upload/dongle/dongle.ino`. Board B: upload `ready_to_upload/beacon/beacon.ino`.
5. Keep the boards **1-2 m apart** for steps 1-9.

## The steps (type in A's Serial Monitor, watch both)

| # | Type on A | A must show | B must show (lines start with `#`) |
|---|---|---|---|
| 1 | `PING` then `STATUS` | `PONG`, then `STATUS radio=Ra-02 ready=1 freq=433500000 ...` | `# radio: Ra-02`, `blank beacon: waiting for a WRITE`; LED: short blink every 2 s |
| 2 | ADVERT of B003 (line 2 below) | `OK` | `blank: ignored ADVERT from B003` (a blank beacon only accepts a WRITE) |
| 3 | WRITE of V2 (line 3) | `OK`, then within ~0.5 s `RX <rssi> <snr> 01020400...8F53` (B's confirmation), then the same RX about every 10-11 s | `WRITE accepted: I am B002 VICTIM, 2.00 m away, 90 % sure ...`, then `advertised B002 seq 1`; LED: slow blink |
| 4 | ADVERT of B003 again (line 2) | `OK`, then **two** RX lines: the relay `RX ... 0102040001000300016AFD...C400` (exactly what A sent) and B's update `RX ... 01` + line 4a | `next beacon is now B003 (seq 2)`, `will relay B003 seq 1 in ... ms`, `relayed ADVERT of B003` |
| 5 | line 2 again (within 60 s) | `OK`, **no** relay this time | `STATUS` on B shows `duplicate=1` |
| 6 | RESOLVE of V5 (line 6) | `OK`, then `RX ... 01` + line 6a | `RESOLVE accepted: event marked RESOLVED (seq 3)` |
| 7 | line 6 again | `OK`, then the **same** line 6a again (no new sequence) | `RESOLVE again: already resolved, re-advertising as confirmation` |
| 8 | press **EN** (reset) on B | within 0-10 s: `RX ... 01` + line 6a | `memory loaded from flash: B002 VICTIM (RESOLVED) ... seq 3 ...` |
| 9 | line 9 (33 bytes) and line 9b (damaged) | `ERR bad_length`, `ERR bad_crc` | nothing |
| 10 | (move B: 5 m, then behind a wall) | count the RX lines over 2 minutes (about 11-12 expected), note RSSI and SNR | - |
| 11 | on **B** type `ERASE` | the RX lines stop | `memory erased: beacon is blank` |

Lines to paste (generated from `test_vectors/test_vectors.md`):

```
2   TX 0102040001000300016AFD873801FEFF6ADCD8012C02024B000200000708EDC7C400
3   TX 0202040001000200016AFD86FC0145008C119400C801035A000100000E1099EA8F53
6   TX 0302240001000200026AFD89180145008C119400C801035A000100000E1097BAEEAA
9   TX 02040001000200016AFD86FC0145008C119400C801035A000100000E1099EA8F53
9b  TX 0202040001000200016AFD86FC0045008C119400C801035A000100000E1099EA8F53
```

Frames you must see in A's RX lines (after the `01` type byte):

```
4a  02040001000200026AFD86FC0145008C119400C801035A000100030E10A2D49C4A   B002 seq 2, next B003
6a  02240001000200036AFD89180145008C119400C801035A000100030E1082D43433   B002 RESOLVED, seq 3
```

Easier with the Python tool on A's laptop (it decodes the RX lines in words):

```bash
pip install pyserial
python3 tools/dongle_tool.py send --port COM3 --type write --vector V2
python3 tools/dongle_tool.py listen --port COM3 --repo ../tsyp_RAS_ph1
```

## Range record (stage 5 starts here)

| Distance | Walls | RX heard / expected in 2 min | RSSI (dBm) | SNR (dB) |
|---|---|---|---|---|
| 1 m | 0 | | | |
| 5 m | 0 | | | |
| 5 m | 1 | | | |

## If a step fails

- Step 1 `ready=0`: the radio did not start. Run `radio_check` again on that board.
- Step 3 no RX at all: both boards must have the **same** settings (same `livingmap_config.h`
  uploaded to both). Check `STATUS` on A and B: same `freq`, `sf`.
- Step 3 RX on A but B prints nothing: B is not receiving A. Swap the roles of the boards
  (radio_check both) to find which radio or wiring is weak.
- RSSI above about -30 dBm at 1 m: the receiver can be overloaded; move the boards apart.
