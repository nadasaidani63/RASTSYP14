# LivingMap beacon frame: test vectors v0.1

Generated with the project's `src/living_map_beacons/living_map_beacons/protocol.py` (frame version 2, 33 bytes, big-endian, CRC32 over the first 29 bytes). To regenerate them, run `python3 gen_test_vectors.py` from the repository root.

Any code (C++ on the ESP32, Python on the Pi) that encodes the field values below **must produce exactly these bytes**. Any code that decodes these bytes must recover these values and accept the CRC.

## The five frames

| # | Meaning | 33 bytes (hex) |
|---|---|---|
| V1 | Entrance beacon, navigation | `02 48 00 01 00 01 00 01 6A FD 86 C0 00 32 00 00 00 00 00 78 00 00 64 00 00 00 00 07 08 D2 88 94 60` |
| V2 | Victim, standoff beacon | `02 04 00 01 00 02 00 01 6A FD 86 FC 01 45 00 8C 11 94 00 C8 01 03 5A 00 01 00 00 0E 10 99 EA 8F 53` |
| V3 | Gas, negative y and negative bearing | `02 04 00 01 00 03 00 01 6A FD 87 38 01 FE FF 6A DC D8 01 2C 02 02 4B 00 02 00 00 07 08 ED C7 C4 00` |
| V4 | Fire | `02 04 00 01 00 04 00 01 6A FD 87 74 03 0C 00 3C C2 7A 00 FA 04 04 50 00 03 00 00 03 84 4D 35 43 50` |
| V5 | V2 marked RESOLVED by the Executor | `02 24 00 01 00 02 00 02 6A FD 89 18 01 45 00 8C 11 94 00 C8 01 03 5A 00 01 00 00 0E 10 97 BA EE AA` |

## Field values used

| Field | V1 | V2 | V3 | V4 | V5 |
|---|---|---|---|---|---|
| flags | ENTRANCE + CORRIDOR (0x48) | STANDOFF (0x04) | STANDOFF (0x04) | STANDOFF (0x04) | STANDOFF + RESOLVED (0x24) |
| mission | 1 | 1 | 1 | 1 | 1 |
| beacon ID | 1 | 2 | 3 | 4 | 2 |
| sequence | 1 | 1 | 1 | 1 | 2 |
| timestamp (Unix s) | 1795000000 | 1795000060 | 1795000120 | 1795000180 | 1795000600 |
| x (m) | 0.50 | 3.25 | 5.10 | 7.80 | 3.25 |
| y (m) | 0.00 | 1.40 | −1.50 | 0.60 | 1.40 |
| bearing (degrees) | 0 | 45 | −90 | −157.5 | 45 |
| range (m) | 1.20 | 2.00 | 3.00 | 2.50 | 2.00 |
| event type | 0 NAV | 1 VICTIM | 2 GAS | 4 FIRE | 1 VICTIM |
| severity | 0 | 3 | 2 | 4 | 3 |
| confidence | 100 % | 90 % | 75 % | 80 % | 90 % |
| previous beacon | 0 | 1 | 2 | 3 | 1 |
| next beacon | 0 | 0 | 0 | 0 | 0 |
| TTL (s) | 1800 | 3600 | 1800 | 900 | 3600 |

## Integrity test

Flip any single bit of any frame (for example, change byte 12 of V2 from `01` to `00`): the CRC check must **fail**.

These are example values chosen for testing. They are not real mission data.
