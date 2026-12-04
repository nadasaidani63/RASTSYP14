import struct
from living_map_beacons.protocol import BeaconPacket, encode, FRAME_SIZE
from living_map_gateway.dedup import DedupCache
from living_map_gateway.transport import FrameParser, SerialTransport, SimTransport


def frame(seq=1, bid=3):
    return encode(BeaconPacket(beacon_id=bid, sequence=seq, timestamp_sec=100, x_m=1.5, y_m=-2.0))


def test_frame_size():
    assert FRAME_SIZE == 33 and len(frame()) == 33


def test_parser_split_chunks():
    f, p = frame(), FrameParser()
    out = []
    for i in range(len(f)):
        out += p.feed(f[i:i + 1])
    assert [x.data for x in out] == [f]


def test_parser_resync_after_garbage_and_partial():
    f1, f2 = frame(1), frame(2)
    p = FrameParser()
    out = p.feed(b"\x00\xff\x02garbage" + f1[:10])  # partial frame left over
    assert out == []
    p.reset()
    out = p.feed(b"\x01\x01\x01" + f1 + f2)
    assert [x.data for x in out] == [f1, f2]
    assert p.bytes_discarded >= 3


def test_parser_rejects_corrupt_crc_and_recovers():
    f1, f2 = frame(1), frame(2)
    bad = bytearray(f1)
    bad[10] ^= 0xFF
    p = FrameParser()
    out = p.feed(bytes(bad) + f2)
    assert [x.data for x in out] == [f2]
    assert p.crc_errors >= 1


def test_parser_rssi_trailer():
    f = frame()
    p = FrameParser(rssi_trailer=True)
    out = p.feed(f + struct.pack("!bb", -75, 9))
    assert out[0].rssi_dbm == -75 and out[0].snr_db == 9
    assert 0 < out[0].link_quality < 1


def test_parser_bounded_buffer():
    p = FrameParser(max_buffer=100)
    p.feed(b"\x02" * 500)  # no valid frame
    assert len(p._buf) <= 100


def test_sim_transport():
    t = SimTransport()
    t.push(frame(), rssi_dbm=-60)
    got = t.poll()
    assert len(got) == 1 and got[0].rssi_dbm == -60 and t.poll() == []


class FakeSerial:
    def __init__(self, chunks, fail_after=None):
        self.chunks, self.reads, self.fail_after, self.closed = list(chunks), 0, fail_after, False

    @property
    def in_waiting(self):
        return len(self.chunks[0]) if self.chunks else 0

    def read(self, n):
        if self.fail_after is not None and self.reads >= self.fail_after:
            raise OSError("device unplugged")
        self.reads += 1
        return self.chunks.pop(0) if self.chunks else b""

    def close(self):
        self.closed = True


def test_serial_transport_reads_frames():
    f = frame()
    t = SerialTransport("/dev/fake", 57600, 0.1,
                        serial_factory=lambda port, baud, timeout: FakeSerial([f[:20], f[20:]]))
    assert t.poll() == [] and t.connected
    assert [x.data for x in t.poll()] == [f]


def test_serial_open_failure_and_reconnect_backoff():
    now = [0.0]
    attempts = []

    def factory(port, baud, timeout):
        attempts.append(now[0])
        if len(attempts) < 2:
            raise OSError("no such port")
        return FakeSerial([frame()])

    t = SerialTransport("/dev/x", serial_factory=factory, reconnect_s=2.0, clock=lambda: now[0])
    assert t.poll() == [] and not t.connected
    assert t.poll() == [] and len(attempts) == 1  # backoff: no retry yet
    now[0] = 2.5
    assert len(t.poll()) == 1 and t.connected


def test_serial_disconnect_clears_state():
    now = [0.0]
    ser = FakeSerial([frame()[:10]], fail_after=1)
    t = SerialTransport("/dev/x", serial_factory=lambda *a, **k: ser, reconnect_s=1.0, clock=lambda: now[0])
    t.poll()
    assert t.poll() == [] and not t.connected and ser.closed and t.disconnects == 1


def test_dedup_window_expiry():
    now = [0.0]
    d = DedupCache(window_s=10, clock=lambda: now[0])
    assert d.accept((1, 2, 3))
    now[0] = 5
    assert not d.accept((1, 2, 3))
    now[0] = 11
    assert d.accept((1, 2, 3))  # expired: beacon may have restarted its counter


def test_dedup_default_has_no_expiry():
    now = [0.0]
    d = DedupCache(clock=lambda: now[0])
    d.accept("k")
    now[0] = 1e9
    assert not d.accept("k")
