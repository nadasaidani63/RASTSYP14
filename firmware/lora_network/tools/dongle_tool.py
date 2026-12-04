"""Talk to a LivingMap dongle from a laptop or a Raspberry Pi (USB serial, 115200 baud).

Needs:  pip install pyserial
Examples (the port is COM3 on Windows, /dev/ttyUSB0 or /dev/ttyACM0 on Linux):
    python3 tools/dongle_tool.py ports
    python3 tools/dongle_tool.py ping   --port /dev/ttyUSB0
    python3 tools/dongle_tool.py send   --port /dev/ttyUSB0 --type write --vector V2
    python3 tools/dongle_tool.py send   --port /dev/ttyUSB0 --type advert --hex 0204000100...
    python3 tools/dongle_tool.py listen --port /dev/ttyUSB0 --repo ../tsyp_RAS_ph1

"listen" prints every RX line in words. With --repo it decodes the frame with the project's
own protocol.py (the reference); without it, it still checks the length, type and CRC.

The pure functions (build_tx_line, parse_line, check_message) have no serial code, so
tools/test_dongle_tool.py tests them without any hardware.
"""
import argparse
import os
import re
import struct
import sys
import time
import zlib

FRAME_SIZE = 33
MESSAGE_SIZE = 34
# Same values as lib/message/message.h.
TYPES = {"advert": 1, "write": 2, "resolve": 3}
TYPE_NAMES = {v: k.upper() for k, v in TYPES.items()}
HERE = os.path.dirname(os.path.abspath(__file__))
VECTORS_MD = os.path.join(HERE, "..", "test_vectors", "test_vectors.md")


# ------------------------------------------------------------------ pure functions
def build_tx_line(message_type, frame):
    """'TX <hex>' for one 34-byte message: type byte + 33-byte frame (unchanged)."""
    if message_type not in TYPE_NAMES:
        raise ValueError(f"unknown message type {message_type}")
    if len(frame) != FRAME_SIZE:
        raise ValueError(f"a frame is {FRAME_SIZE} bytes, got {len(frame)}")
    return "TX " + (bytes([message_type]) + bytes(frame)).hex().upper()


def parse_line(line):
    """One line from the dongle -> dict. kind: RX, OK, ERR, PONG, STATUS, COMMENT, OTHER."""
    line = line.strip()
    if line.startswith("#"):
        return {"kind": "COMMENT", "text": line}
    if line in ("OK", "PONG"):
        return {"kind": line}
    if line.startswith("ERR "):
        return {"kind": "ERR", "reason": line[4:]}
    if line.startswith("STATUS"):
        return {"kind": "STATUS", "fields": dict(re.findall(r"(\w+)=(\S+)", line))}
    m = re.fullmatch(r"RX (-?\d+) (-?\d+(?:\.\d+)?) ([0-9A-Fa-f]*)", line)
    if m:
        return {"kind": "RX", "rssi": int(m.group(1)), "snr": float(m.group(2)),
                "data": bytes.fromhex(m.group(3))}
    return {"kind": "OTHER", "text": line}


def check_message(data):
    """Check a received packet. Returns (message_type, frame, problem); problem is None if OK."""
    if len(data) != MESSAGE_SIZE:
        return None, None, f"length {len(data)} (expected {MESSAGE_SIZE})"
    message_type, frame = data[0], data[1:]
    if message_type not in TYPE_NAMES:
        return message_type, frame, f"unknown message type {message_type}"
    if zlib.crc32(frame[:29]) & 0xFFFFFFFF != struct.unpack("!I", frame[29:])[0]:
        return message_type, frame, "CRC mismatch"
    if frame[0] != 2:
        return message_type, frame, f"protocol version {frame[0]}"
    return message_type, frame, None


def load_vector(name):
    """A frame from test_vectors/test_vectors.md, e.g. 'V2'."""
    text = open(VECTORS_MD, encoding="utf-8").read()
    m = re.search(r"^\| " + re.escape(name) + r" \|[^|]*\| `([0-9A-F ]+)` \|", text, re.M)
    if not m:
        raise SystemExit(f"{name} not found in {VECTORS_MD}")
    return bytes.fromhex(m.group(1))


def describe(message_type, frame, protocol=None):
    """A received message in words (with protocol.py if given)."""
    name = TYPE_NAMES.get(message_type, "?")
    if protocol is None:
        beacon, seq = struct.unpack("!HH", frame[4:8])
        return f"{name} B{beacon:03d} seq {seq}"
    p = protocol.decode(bytes(frame))
    events = {0: "NAV", 1: "VICTIM", 2: "GAS", 3: "BLOCKED PATH", 4: "FIRE"}
    resolved = " (RESOLVED)" if p.flags & protocol.FLAG_RESOLVED else ""
    return (f"{name} B{p.beacon_id:03d} {events.get(p.event_type, '?')}{resolved} seq {p.sequence}: "
            f"at ({p.x_m:.2f}, {p.y_m:.2f}) m, {p.range_m:.2f} m away, "
            f"{round(p.confidence * 100)} % sure, prev B{p.previous_beacon_id:03d}, "
            f"next B{p.next_beacon_id:03d}, roles {'/'.join(protocol.roles(p.flags)) or '-'}")


# ------------------------------------------------------------------ serial part
def open_port(port):
    try:
        import serial  # pyserial
    except ImportError:
        raise SystemExit("pyserial is missing: pip install pyserial")
    s = serial.Serial(port, 115200, timeout=0.1)
    time.sleep(2.0)          # many ESP32 boards reset when the port opens: let it start
    s.reset_input_buffer()
    return s


def read_lines(s, seconds):
    """Yield the dongle's lines for `seconds` seconds."""
    end = time.time() + seconds
    while time.time() < end:
        raw = s.readline()
        if raw:
            yield raw.decode("ascii", errors="replace").strip()


def command(s, text, wait=3.0):
    """Send one command line, print everything until its answer (OK, ERR, PONG, STATUS)."""
    s.write((text + "\n").encode("ascii"))
    for line in read_lines(s, wait):
        parsed = parse_line(line)
        print("  <", line)
        if parsed["kind"] in ("OK", "ERR", "PONG", "STATUS"):
            return parsed
    print("  (no answer)")
    return None


def load_protocol(repo):
    if not repo:
        return None
    sys.path.insert(0, os.path.join(repo, "src", "living_map_beacons"))
    sys.dont_write_bytecode = True   # do not write __pycache__ into the project repository
    from living_map_beacons import protocol
    return protocol


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = a.add_subparsers(dest="cmd", required=True)
    sub.add_parser("ports", help="list the serial ports")
    for name in ("ping", "status", "send", "listen"):
        p = sub.add_parser(name)
        p.add_argument("--port", required=True)
        if name == "send":
            p.add_argument("--type", choices=TYPES, required=True)
            g = p.add_mutually_exclusive_group(required=True)
            g.add_argument("--vector", help="V1..V5 from test_vectors/test_vectors.md")
            g.add_argument("--hex", help="the 33-byte frame in hex")
            p.add_argument("--listen", type=float, default=3.0, help="seconds to show RX lines after")
        if name == "listen":
            p.add_argument("--seconds", type=float, default=0, help="0 = until Ctrl+C")
            p.add_argument("--repo", help="tsyp_RAS_ph1 folder, to decode with protocol.py")
    args = a.parse_args()

    if args.cmd == "ports":
        from serial.tools import list_ports
        for p in list_ports.comports():
            print(p.device, "-", p.description)
        return

    s = open_port(args.port)
    if args.cmd == "ping":
        command(s, "PING")
    elif args.cmd == "status":
        command(s, "STATUS")
    elif args.cmd == "send":
        frame = load_vector(args.vector) if args.vector else bytes.fromhex(args.hex.replace(" ", ""))
        line = build_tx_line(TYPES[args.type], frame)
        print("  >", line)
        command(s, line)
        for l in read_lines(s, args.listen):
            print("  <", l)
    elif args.cmd == "listen":
        protocol = load_protocol(args.repo)
        print("listening... (Ctrl+C to stop)")
        try:
            for line in read_lines(s, args.seconds or 1e9):
                parsed = parse_line(line)
                if parsed["kind"] != "RX":
                    print("  <", line)
                    continue
                message_type, frame, problem = check_message(parsed["data"])
                head = f"RX {parsed['rssi']} dBm, SNR {parsed['snr']:.2f} dB:"
                if problem:
                    print(head, "INVALID -", problem)
                else:
                    print(head, describe(message_type, frame, protocol))
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
