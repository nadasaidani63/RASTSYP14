# Message type byte

The values live in ONE place: `lib/message/message.h`
(and the same three numbers in `tools/dongle_tool.py` and `tools/make_frame.py`).

## Why

The 33-byte frame (protocol.py) cannot say what a packet is for. A freshly dropped beacon
cannot tell "the Writer gives you your memory" from "a neighbour advertises its memory": it
would become a copy of the first frame it hears.

## What goes on air: 34 bytes

| Byte | Content |
|---|---|
| 0 | message type |
| 1-33 | the 33-byte frame, **unchanged** (same bytes and CRC as protocol.py) |

| Type | Name | Sent by | Who acts on it | Relayed? |
|---|---|---|---|---|
| 1 | ADVERT | a beacon (its memory, every ~10 s) | everyone; the gateway forwards it to the command post | **yes**, by every beacon, once per (beacon ID, sequence) |
| 2 | WRITE | the Writer, right after a drop | the beacon named in the frame | no (one hop) |
| 3 | RESOLVE (write-back) | an Executor, next to the beacon | the beacon named in the frame | no (one hop) |

## What each part of the system does

- **Beacons:** a blank beacon accepts only a WRITE. Done in `firmware/beacon/`.
- **Writer:** after a drop, send `TX 02<frame>` through the Writer's dongle and
  wait for the beacon's ADVERT (`RX ... 01<same frame>`) as the confirmation (resend after ~3 s).
- **Gateway:** an `RX` line carries 34 bytes: drop byte 0, decode bytes 1-33 with
  `protocol.decode()`.
- **Executor:** send `TX 03<frame>` where the frame is
  `protocol.resolve_update(memory, now)`; wait for the beacon's ADVERT with RESOLVED set.
  For **SUSPECT** (`docs/beacon_protocol.md` section 6: the robot's sensors contradict a memory),
  send `TX 03<frame>` where the frame is the memory with **confidence 0** and the next sequence
  number (no RESOLVED flag); wait for the beacon's ADVERT with confidence 0.

## Python helpers

```python
def to_message(msg_type, frame):      # frame = protocol.encode(packet)
    return bytes([msg_type]) + frame  # 1 = ADVERT, 2 = WRITE, 3 = RESOLVE

def from_message(data):               # 34 bytes from an RX line
    return data[0], protocol.decode(data[1:])
```
