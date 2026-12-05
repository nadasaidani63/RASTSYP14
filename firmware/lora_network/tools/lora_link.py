"""LoRa bench tool without ROS: write, resolve and listen to beacons from a Pi or a laptop.

The ROS mission does this with ``lora_bridge``; this script does the same radio steps by hand,
for bench tests and tabletop demos. The Pi (or laptop) builds the beacon message; the
ESP32 + Ra-02 only sends it by radio: the gateway dongle on USB (/dev/ttyUSB0, 115200 baud)
or a robot ESP32 on the Pi header UART (/dev/ttyAMA0, --baud 921600; stop the robot launch
first, it holds the port). This file:

  1. builds the 33-byte beacon frame (same bytes as protocol.py, checked against the
     5 test vectors), adds the message-type byte (34 bytes),
  2. sends it to the dongle as a text line "TX <hex>",
  3. waits for the beacon's confirmation (its ADVERT, heard by the dongle as an "RX" line),
     and sends again if nothing comes back (5 tries, 2 s each).

Needs:  pip install pyserial        Port: /dev/ttyUSB0 (Pi / Linux) or COM5 (Windows)
Path:   firmware/lora_network/tools/lora_link.py (the commands below run from that folder)

Command line (Writer robot):
    python3 lora_link.py ports                                   list the USB ports
    python3 lora_link.py write --port /dev/ttyUSB0 --preset 2    write the victim beacon
    python3 lora_link.py write --port /dev/ttyUSB0 --beacon 5 --event fire --x 4.2 --y 1.0 \
            --bearing 90 --range 2 --severity 4 --confidence 0.8 --prev 4 --flags standoff
Command line (Executor robot):
    python3 lora_link.py resolve --port /dev/ttyUSB0 --preset 2            event handled
    python3 lora_link.py resolve --port /dev/ttyUSB0 --preset 2 --suspect  event looks false
Command line (gateway):
    python3 lora_link.py listen --port /dev/ttyUSB0              print every beacon heard

From Python (e.g. inside a ROS 2 node):
    from lora_link import LoRaLink, Beacon
    link = LoRaLink("/dev/ttyUSB0")
    ok = link.write(Beacon(beacon_id=2, event="victim", x_m=3.25, y_m=1.40, bearing_deg=45,
                           range_m=2.0, severity=3, confidence=0.9, previous_id=1,
                           flags=["standoff"], ttl_sec=3600))
    for message_type, beacon, rssi, snr in link.listen(seconds=30): ...
"""
import argparse
import struct
import sys
import time
import zlib
from dataclasses import dataclass, field, replace

# ----------------------------------------------------------------------------- the format
# Message on air = 1 type byte + 33-byte frame (message.h in the firmware, living_map_lora/messages.py).
ADVERT, WRITE, RESOLVE = 1, 2, 3
TYPE_NAMES = {ADVERT: "ADVERT", WRITE: "WRITE", RESOLVE: "RESOLVE"}
FRAME_FORMAT = "!BBHHHIhhhHBBBHHH"      # bytes 0-28; the CRC32 of these 29 bytes follows
EVENTS = {"nav": 0, "victim": 1, "gas": 2, "blocked": 3, "fire": 4}
EVENT_NAMES = {v: k.upper() for k, v in EVENTS.items()}
FLAGS = {"junction": 0x01, "relay": 0x02, "standoff": 0x04, "entrance": 0x08,
         "spacing": 0x10, "resolved": 0x20, "corridor": 0x40, "dead_end": 0x80}
TRIES, WAIT_S = 5, 2.0


@dataclass
class Beacon:
    """One beacon memory, in human units (metres, degrees, 0.0-1.0)."""
    beacon_id: int
    event: str = "nav"                 # nav, victim, gas, blocked, fire
    x_m: float = 0.0
    y_m: float = 0.0
    bearing_deg: float = 0.0           # -180 .. 180
    range_m: float = 0.0
    severity: int = 0
    confidence: float = 1.0            # 0.0 .. 1.0 (0 = SUSPECT)
    previous_id: int = 0               # the beacon dropped just before (0 = first)
    next_id: int = 0                   # the beacons fill this in themselves
    flags: list = field(default_factory=list)   # e.g. ["standoff"], ["entrance", "corridor"]
    mission_id: int = 1
    sequence: int = 1
    timestamp: int = 0                 # Unix seconds; 0 = now
    ttl_sec: int = 1800


def encode(b: Beacon) -> bytes:
    """Beacon -> 33 bytes (big-endian, CRC32 = zlib.crc32 of bytes 0-28)."""
    flag_bits = 0
    for name in b.flags:
        flag_bits |= FLAGS[name]
    body = struct.pack(
        FRAME_FORMAT, 2, flag_bits, b.mission_id, b.beacon_id, b.sequence,
        b.timestamp or int(time.time()), round(b.x_m * 100), round(b.y_m * 100),
        round(b.bearing_deg * 100), round(b.range_m * 100), EVENTS[b.event], b.severity,
        round(b.confidence * 100), b.previous_id, b.next_id, b.ttl_sec)
    return body + struct.pack("!I", zlib.crc32(body) & 0xFFFFFFFF)


def decode(frame: bytes) -> Beacon:
    """33 bytes -> Beacon. Raises ValueError if the length, CRC or version is wrong."""
    if len(frame) != 33:
        raise ValueError(f"frame is {len(frame)} bytes, expected 33")
    if zlib.crc32(frame[:29]) & 0xFFFFFFFF != struct.unpack("!I", frame[29:])[0]:
        raise ValueError("CRC mismatch")
    v = struct.unpack(FRAME_FORMAT, frame[:29])
    if v[0] != 2:
        raise ValueError(f"protocol version {v[0]}")
    return Beacon(beacon_id=v[3], flags=[n for n, bit in FLAGS.items() if v[1] & bit],
                  mission_id=v[2], sequence=v[4], timestamp=v[5], x_m=v[6] / 100,
                  y_m=v[7] / 100, bearing_deg=v[8] / 100, range_m=v[9] / 100,
                  event=EVENT_NAMES.get(v[10], "?").lower(), severity=v[11],
                  confidence=v[12] / 100, previous_id=v[13], next_id=v[14], ttl_sec=v[15])


def describe(b: Beacon) -> str:
    state = " (RESOLVED)" if "resolved" in b.flags else (" (SUSPECT)" if b.confidence == 0 else "")
    return (f"B{b.beacon_id:03d} {b.event.upper()}{state} at ({b.x_m:.2f}, {b.y_m:.2f}) m, "
            f"{b.confidence:.0%} sure, seq {b.sequence}, prev B{b.previous_id:03d}, "
            f"next B{b.next_id:03d}")


def tx_line(message_type: int, frame: bytes) -> str:
    return "TX " + (bytes([message_type]) + frame).hex().upper()


def parse_rx(line: str):
    """'RX <rssi> <snr> <hex>' -> (type, Beacon, rssi, snr), or None for any other line."""
    parts = line.strip().split()
    if len(parts) != 4 or parts[0] != "RX":
        return None
    try:
        data = bytes.fromhex(parts[3])
        if len(data) != 34 or data[0] not in TYPE_NAMES:
            return None
        return data[0], decode(data[1:]), int(parts[1]), float(parts[2])
    except ValueError:
        return None


# ----------------------------------------------------------------------------- demo map
# Same 4 beacons as the writer_test sketch (firmware/lora_network/ready_to_upload/writer_test). Edit to match your arena.
PRESETS = {
    1: Beacon(1, "nav", 0.50, 0.00, 0, 1.20, 0, 1.00, 0, flags=["entrance", "corridor"], ttl_sec=1800),
    2: Beacon(2, "victim", 3.25, 1.40, 45, 2.00, 3, 0.90, 1, flags=["standoff"], ttl_sec=3600),
    3: Beacon(3, "gas", 5.10, -1.50, -90, 3.00, 2, 0.75, 2, flags=["standoff"], ttl_sec=1800),
    4: Beacon(4, "fire", 7.80, 0.60, -157.5, 2.50, 4, 0.80, 3, flags=["standoff"], ttl_sec=900),
}


# ----------------------------------------------------------------------------- the link
class LoRaLink:
    """The dongle on a USB port. `port` may also be any object with write() and readline()."""

    def __init__(self, port, verbose=True, baud=115200):
        if isinstance(port, str):
            try:
                import serial
            except ImportError:
                sys.exit("pyserial is missing: pip install pyserial")
            port = serial.Serial(port, baud, timeout=0.1)
            time.sleep(2.0)            # the ESP32 restarts when the port opens
            port.reset_input_buffer()
        self.port = port
        self.verbose = verbose

    def _say(self, text):
        if self.verbose:
            print(text, flush=True)

    def _send_line(self, line):
        self.port.write((line + "\n").encode())

    def _lines(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            raw = self.port.readline()
            if raw:
                yield raw.decode(errors="replace").strip()

    def _send_and_confirm(self, message_type, b: Beacon, confirmed) -> bool:
        frame = encode(b)
        line = tx_line(message_type, frame)
        for attempt in range(1, TRIES + 1):
            self._say(f"> {TYPE_NAMES[message_type]} B{b.beacon_id:03d} (try {attempt}/{TRIES})")
            self._send_line(line)
            for reply in self._lines(WAIT_S):
                if reply.startswith("ERR"):
                    self._say(f"  dongle refused: {reply}")
                    return False
                heard = parse_rx(reply)
                if heard is None:
                    continue
                message, got, rssi, snr = heard
                self._say(f"  heard {TYPE_NAMES[message]} {describe(got)}  [{rssi} dBm, SNR {snr}]")
                if message == ADVERT and got.beacon_id == b.beacon_id and confirmed(got):
                    self._say(f"CONFIRMED: beacon B{b.beacon_id:03d} answered")
                    return True
        self._say(f"NO ANSWER from B{b.beacon_id:03d}: is it on, blank (for a write), in range?")
        return False

    def write(self, b: Beacon) -> bool:
        """Writer: give a freshly dropped (blank) beacon its memory. True when confirmed."""
        b = replace(b, timestamp=b.timestamp or int(time.time()))   # same bytes on every try
        return self._send_and_confirm(
            WRITE, b, lambda got: got.event == b.event and round(got.x_m * 100) == round(b.x_m * 100)
            and round(got.y_m * 100) == round(b.y_m * 100))

    def resolve(self, b: Beacon, suspect=False) -> bool:
        """Executor: mark the beacon's event RESOLVED (or SUSPECT). Mission, ID, event and
        position must be the beacon's own, or the beacon refuses."""
        if b.event == "nav":
            raise ValueError("a navigation beacon cannot be resolved")
        if suspect:
            req = replace(b, confidence=0.0, sequence=b.sequence + 1, timestamp=int(time.time()))
            return self._send_and_confirm(RESOLVE, req, lambda got: got.confidence == 0)
        req = replace(b, flags=list(set(b.flags) | {"resolved"}), sequence=b.sequence + 1,
                      timestamp=int(time.time()))
        return self._send_and_confirm(RESOLVE, req, lambda got: "resolved" in got.flags)

    def listen(self, seconds=1e9):
        """Gateway: yield (type, Beacon, rssi, snr) for every valid message heard."""
        for line in self._lines(seconds):
            heard = parse_rx(line)
            if heard:
                yield heard


# ----------------------------------------------------------------------------- command line
def beacon_from_args(a) -> Beacon:
    if a.preset:
        return PRESETS[a.preset]
    if a.beacon is None:
        sys.exit("give --preset N, or --beacon N with the other fields")
    return Beacon(a.beacon, a.event, a.x, a.y, a.bearing, a.range, a.severity, a.confidence,
                  a.prev, 0, a.flags, a.mission, 1, 0, a.ttl)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    sub.add_parser("ports")
    for name in ("write", "resolve", "listen"):
        s = sub.add_parser(name)
        s.add_argument("--port", required=True)
        s.add_argument("--baud", type=int, default=115200, help="115200 dongle, 921600 robot ESP32")
        if name == "listen":
            s.add_argument("--seconds", type=float, default=1e9)
            continue
        s.add_argument("--preset", type=int, choices=PRESETS)
        s.add_argument("--beacon", type=int)
        s.add_argument("--event", choices=EVENTS, default="nav")
        s.add_argument("--x", type=float, default=0.0, help="metres")
        s.add_argument("--y", type=float, default=0.0, help="metres")
        s.add_argument("--bearing", type=float, default=0.0, help="degrees")
        s.add_argument("--range", type=float, default=0.0, help="metres")
        s.add_argument("--severity", type=int, default=0)
        s.add_argument("--confidence", type=float, default=1.0, help="0.0 to 1.0")
        s.add_argument("--prev", type=int, default=0, help="beacon dropped just before")
        s.add_argument("--flags", nargs="*", choices=FLAGS, default=[])
        s.add_argument("--mission", type=int, default=1)
        s.add_argument("--ttl", type=int, default=1800, help="seconds")
        if name == "resolve":
            s.add_argument("--suspect", action="store_true", help="confidence 0 instead of RESOLVED")
    a = p.parse_args()

    if a.cmd == "ports":
        from serial.tools import list_ports
        for port in list_ports.comports():
            print(port.device, "-", port.description)
        return
    link = LoRaLink(a.port, baud=a.baud)
    if a.cmd == "listen":
        print("listening... Ctrl+C to stop")
        try:
            for message, b, rssi, snr in link.listen(a.seconds):
                print(f"{TYPE_NAMES[message]:7} {describe(b)}  [{rssi} dBm, SNR {snr}]", flush=True)
        except KeyboardInterrupt:
            pass
        return
    b = beacon_from_args(a)
    ok = link.write(b) if a.cmd == "write" else link.resolve(b, a.suspect)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
