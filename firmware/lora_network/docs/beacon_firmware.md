# Beacon firmware: the rules

The beacon firmware (`firmware/beacon/`) runs on each of the 5 beacons (ESP32 + Ra-02 on a
battery). It follows `docs/beacon_protocol.md` and the Python simulation of the LivingMap
repository (`protocol.py`, `node.py`, `mesh.py`).

## Files

| File | Role | Arduino? |
|---|---|---|
| `beacon.ino` | Serial, flash (Preferences), LED, picks the radio | yes (thin layer) |
| `beacon_node.h/.cpp` | the brain: what to do with each message, when to advertise and relay | no |
| `beacon_rules.h/.cpp` | RESOLVE, NEXT LINK and guidance rules, copied from Python | no |
| `dedupe.h/.cpp` | "already relayed this (beacon ID, sequence)?" cache, 60 s | no |
| `relay_queue.h/.cpp` | relays waiting for their random 50-500 ms delay | no |
| `storage.h` | flash interface (+ a RAM version for the PC) | no |
| `beacon_commands.h/.cpp` | HELP, SHOW, STATUS, ERASE, SIMULATE_RX | no |

"No Arduino" files compile with g++ on a PC: that is how 73 beacon tests and a 4-beacon
simulation run without hardware.

## What the beacon does with each message (34 bytes: type + frame)

| The beacon is... | It hears... | It does |
|---|---|---|
| any | bad length / unknown type / bad CRC / bad version | ignores it (`invalid` counter) |
| **blank** | WRITE (beacon ID not 0) | stores it (flash), advertises it after 0.3-0.5 s (= drop confirmation for the Writer) |
| **blank** | ADVERT or RESOLVE | ignores it: only the Writer can configure a beacon |
| configured | **its own** ADVERT (relayed back) | ignores it |
| configured | **its own** WRITE, same bytes | re-advertises soon (the Writer missed the confirmation) |
| configured | **its own** WRITE, newer sequence | replaces its memory (the Writer rewrites it, e.g. a navigation beacon becomes an event beacon) |
| configured | **its own** WRITE, older/same sequence, other bytes | refuses it |
| configured | **its own** RESOLVE | `protocol.apply_resolve` rules (below) |
| configured | **its own** RESOLVE with confidence 0, no RESOLVED flag | SUSPECT rules (below) |
| configured | another beacon's ADVERT or WRITE whose `previous` = me | records it as `next` (+ bearing/range if I am a navigation beacon), new sequence, advertises soon |
| configured | another beacon's ADVERT | relays it **once**, **unchanged**, after a random 50-500 ms |
| configured | another beacon's WRITE or RESOLVE | does not relay it (one-hop messages) |

Every `BEACON_ADVERT_PERIOD_MS` (10 s) + random 0-1 s it advertises its memory (type 1 + its
stored bytes, unchanged). After a reset it reloads its memory from flash (and checks its CRC)
and waits a random part of a period before the first advertisement.

### RESOLVE (same as protocol.py + node.py)

1. Memory already RESOLVED → no change, re-advertise as the confirmation (node.py).
2. Navigation beacon (event type 0) → refused.
3. Mission, beacon ID, event type, x, y (cm) must all equal the memory's → else refused.
4. The request must carry the RESOLVED flag → else refused.
5. The beacon changes **its own** copy: flags |= RESOLVED, sequence = max(mine, request) + 1,
   timestamp = the newest of the two. New CRC, saved to flash, advertised at once.

### SUSPECT (docs/beacon_protocol.md section 6)

The protocol defines it this way: when a robot's own
sensors contradict a memory (open floor where a blocked path was recorded, no flame where a fire
was), it sends the memory with **confidence 0** under a new sequence number, through the same
write-back message (type 3), without the RESOLVED flag.

1. Same checks as RESOLVE: not already resolved, not a navigation beacon, same mission, beacon ID,
   event type and position (cm).
2. Already confidence 0 → no change, re-advertise as the confirmation.
3. The beacon changes **its own** copy: confidence = 0, sequence = max(mine, request) + 1,
   timestamp = the newest of the two. Everything else is kept. New CRC, flash, advertised at once.
4. A request with neither RESOLVED nor confidence 0 is refused.

Every reader (gateway, command post, robots) treats confidence 0 as SUSPECT.

### NEXT LINK (same as node.py `_link_predecessor`)

`next = newcomer's ID`; a **navigation** beacon also points its guidance vector at the newcomer
(`protocol.guidance`, rounded exactly like `protocol.encode`); a **standoff** (event) beacon
keeps pointing at its event. Sequence + 1. Done once per newcomer (not at every advert).

Rule that is ours, not Python's: node.py uses one global counter for all beacons; a real
beacon only has its own sequence, so it uses `max(mine, request) + 1` and `mine + 1`.


## Known limits (honest list)

- **No protection against deliberate fake messages.** CRC catches damage, not lies. Anyone
  with a LoRa radio and our format could send a WRITE or RESOLVE. A fix would need a shared
  key + message authentication. Not in protocol v2.
- A **WRITE with a newer sequence** rewrites a configured beacon (needed for the Writer's
  "reuse a navigation beacon"). Only the Writer sends WRITE.
- **Half duplex:** while a beacon transmits (~77 ms) it cannot receive. The random relay
  delay makes collisions rare, not impossible. Only real boards will show the real rate.
- **Relay refresh once a minute:** a beacon that keeps advertising the same memory is
  relayed again only after the 60 s cache expires. If that relay is lost, the gateway waits
  one more minute. New information (new sequence) is relayed at once.
- The mesh simulation delivers packets instantly and without collisions: timing on air,
  collisions and real range must be checked on hardware (test plan stages 4 and 5).
