# Dongle serial protocol (v0.2)

The dongle is an ESP32 + Ra-02 plugged into a Raspberry Pi by USB. It passes LivingMap
frames between the USB serial line and the LoRa radio. **It never changes a frame.**

## The serial line

- USB serial, **115200 baud**, 8 data bits, no parity, 1 stop bit (Arduino default).
- **Text lines**, one message per line, ending with `\n` (a `\r` is also accepted).
- Lines starting with `#` are comments for humans (start-up messages). **Programs must ignore them.**
- Commands are not case sensitive (`TX`, `tx`). Hex digits may be upper or lower case, with
  or without spaces.

## Pi -> dongle

| Line | Meaning | Answer |
|---|---|---|
| `TX <hex>` | Send these bytes by radio | `OK`, or `ERR <reason>` |
| `PING` | Are you alive? | `PONG` |
| `STATUS` | Settings and counters | one `STATUS ...` line |

Before sending, the dongle checks the packet: one **34-byte message** = 1 message-type byte
(1 ADVERT, 2 WRITE, 3 RESOLVE: see `docs/message_types.md`) + the 33-byte
frame exactly as `protocol.encode()` makes it.

| Check | Error if it fails |
|---|---|
| only hex digits, an even number of them, at most 64 bytes | `ERR bad_hex` |
| exactly 34 bytes (a bare 33-byte frame is refused) | `ERR bad_length` |
| byte 0 is 1, 2 or 3 | `ERR bad_type` |
| CRC32 of frame bytes 0-28 equals frame bytes 29-32 | `ERR bad_crc` |
| frame byte 0 (version) is 2 | `ERR bad_version` |
| the radio started | `ERR radio_not_ready` |
| the radio accepted it | `ERR send_failed` |

Other answers: `ERR unknown_command`, `ERR line_too_long` (more than 255 characters).

Example (WRITE of test vector V2):
```
TX 0202040001000200016AFD86FC0145008C119400C801035A000100000E1099EA8F53
OK
```

## Dongle -> Pi

| Line | When |
|---|---|
| `RX <rssi> <snr> <hex>` | The radio received a packet (sent at any time, between answers) |

- `rssi`: signal strength in dBm (integer, negative). `snr`: signal-to-noise ratio in dB,
  two decimals. `hex`: the packet's bytes, upper case, no spaces.
- Example: `RX -59 9.80 0102040001000200016AFD86FC0145008C119400C801035A000100000E1099EA8F53`
  (byte 0 = `01` ADVERT, then the 33-byte frame: decode it with `protocol.decode(data[1:])`).
- The dongle does **not** check RX packets: the radio already dropped damaged ones (LoRa
  CRC), and the Pi decodes and checks the frame CRC with `protocol.py`.

`STATUS` example:
```
STATUS radio=Ra-02 ready=1 freq=433500000 sf=7 bw=125000 cr=4/5 sw=0x12 power=2 tx=12 tx_err=1 rx=40 uptime=315s
```

## Notes for the Pi program

- `tools/dongle_tool.py` (pyserial) already does all of this: `send`, `listen`, `ping`, `status`.
- An `RX` line can arrive while you wait for `OK`: read lines in a loop and handle each kind.
- `TX` takes about 77 ms of airtime for 34 bytes (SF7, 125 kHz). The dongle answers `OK` when the packet
  has been sent.
- With the fake radio (`USE_FAKE_RADIO 1`), the dongle hears its own `TX` and answers with an `RX` line.
