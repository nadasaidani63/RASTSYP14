"""firmware/lora_network/tools/lora_link.py (bench tool without ROS) must speak exactly the
project's protocol: same 33-byte frame, same message types, same dongle lines."""
import importlib.util
import math
import pathlib

from living_map_beacons.protocol import BeaconPacket, decode, encode
from living_map_lora.dongle_line import format_rx
from living_map_lora.messages import MSG_ADVERT, MSG_RESOLVE, MSG_WRITE, from_message, to_message

TOOL = pathlib.Path(__file__).resolve().parents[1] / "firmware" / "lora_network" / "tools" / "lora_link.py"
spec = importlib.util.spec_from_file_location("lora_link_tool", TOOL)
lora_link = importlib.util.module_from_spec(spec)
spec.loader.exec_module(lora_link)


def test_message_types_match():
    assert (lora_link.ADVERT, lora_link.WRITE, lora_link.RESOLVE) == (MSG_ADVERT, MSG_WRITE, MSG_RESOLVE)


def test_frame_bytes_match_the_project_protocol():
    b = lora_link.Beacon(beacon_id=2, event="victim", x_m=3.25, y_m=1.40, bearing_deg=45, range_m=2.0,
                         severity=3, confidence=0.9, previous_id=1, flags=["standoff"], sequence=4,
                         timestamp=1_700_000_000, ttl_sec=3600)
    ref = encode(BeaconPacket(flags=0x04, mission_id=1, beacon_id=2, sequence=4, timestamp_sec=1_700_000_000,
                              x_m=3.25, y_m=1.40, bearing_rad=math.radians(45), range_m=2.0, event_type=1,
                              severity=3, confidence=0.9, previous_beacon_id=1, next_beacon_id=0, ttl_sec=3600))
    assert lora_link.encode(b) == ref
    assert lora_link.decode(ref).beacon_id == 2 and decode(ref).event_type == 1


def test_tx_and_rx_lines_match_the_dongle_protocol():
    frame = lora_link.encode(lora_link.PRESETS[2])
    line = lora_link.tx_line(lora_link.WRITE, frame)
    kind, packet, raw = from_message(bytes.fromhex(line[3:]))
    assert kind == MSG_WRITE and raw == frame and packet.beacon_id == 2
    heard = lora_link.parse_rx(format_rx(-61, 9.5, to_message(MSG_ADVERT, frame)))
    assert heard[0] == lora_link.ADVERT and heard[1].beacon_id == 2 and heard[2] == -61


class FakePort:
    """A dongle that answers every TX with the beacon's ADVERT (what a real beacon does)."""

    def __init__(self):
        self.replies = []

    def write(self, data):
        hex_ = data.decode().split()[1]
        message = bytes.fromhex(hex_)
        self.replies.append(format_rx(-60, 9.0, to_message(MSG_ADVERT, message[1:])) + "\n")

    def readline(self):
        return self.replies.pop(0).encode() if self.replies else b""


def test_write_is_confirmed_by_the_beacon_advert():
    link = lora_link.LoRaLink(FakePort(), verbose=False)
    assert link.write(lora_link.PRESETS[2]) is True
    assert link.resolve(lora_link.PRESETS[2]) is True
