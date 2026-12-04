"""Gateway <-> command post TCP uplink (store and forward) over a real loopback socket."""
import threading
import time

from living_map_uplink.link import Endpoint, Outbox, decode_line, encode_line


def wait_for(cond, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.02)
    return False


def test_line_codec():
    assert decode_line(encode_line({"t": "ack", "id": 3}).strip()) == {"t": "ack", "id": 3}
    assert decode_line(b"not json") is None and decode_line(b"[1]") is None


def test_outbox_keeps_newest_snapshot_and_every_command(tmp_path):
    box = Outbox(persist_path=str(tmp_path / "q.json"))
    box.add("snapshot", "s1")
    box.add("snapshot", "s2")
    c1 = box.add("command", "estop")
    box.add("command", "mission")
    assert [v["data"] for v in box.items.values()] == ["s2", "estop", "mission"]
    reloaded = Outbox(persist_path=str(tmp_path / "q.json"))
    assert sorted(v["data"] for v in reloaded.items.values()) == ["estop", "mission"]   # snapshots not persisted
    assert reloaded.epoch == box.epoch
    assert box.ack(c1) and not box.ack(c1)
    assert len(box.due(10.0, 3.0)) == 2 and box.due(11.0, 3.0) == []


def test_outbox_survives_corrupt_main_file(tmp_path):
    path = tmp_path / "q.json"
    box = Outbox(persist_path=str(path))
    box.add("command", "keep-me")
    path.write_text("{broken", encoding="utf-8")
    assert [v["data"] for v in Outbox(persist_path=str(path)).items.values()] == ["keep-me"]


def test_loopback_delivery_ack_and_outage():
    got_post, got_gw = [], []
    lock = threading.Lock()
    server = Endpoint("server", "127.0.0.1", 0, Outbox(), lambda k, d: got_post.append((k, d)),
                      retry_s=0.3, ping_s=0.2, dead_after_s=2.0, log=lambda t: None).start()
    assert wait_for(lambda: server._server is not None)
    client = Endpoint("client", "127.0.0.1", server.bound_port, Outbox(),
                      lambda k, d: got_gw.append((k, d)), retry_s=0.3, ping_s=0.2, dead_after_s=2.0,
                      log=lambda t: None).start()
    try:
        assert wait_for(lambda: client.up and server.up)
        client.outbox.add("snapshot", "map v1")
        server.outbox.add("command", "E-STOP")
        assert wait_for(lambda: ("snapshot", "map v1") in got_post and ("command", "E-STOP") in got_gw)
        assert wait_for(lambda: len(client.outbox) == 0 and len(server.outbox) == 0)   # acknowledged
        # outage: snapshots collapse to the newest, delivered once the link returns
        server.set_enabled(False)
        assert wait_for(lambda: not client.up)
        for i in range(5):
            client.outbox.add("snapshot", f"state {i}")
        assert len(client.outbox) == 1
        server.set_enabled(True)
        assert wait_for(lambda: ("snapshot", "state 4") in got_post, timeout=8.0)
        assert not any(d == "state 0" for _, d in got_post)
        with lock:
            assert got_gw.count(("command", "E-STOP")) == 1          # never executed twice
    finally:
        client.stop()
        server.stop()
