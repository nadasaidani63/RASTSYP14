"""LoRa layer: 34-byte beacon messages, telemetry, heartbeat, dongle lines, write jobs."""
import pytest

from living_map_beacons.protocol import FLAG_RESOLVED, BeaconPacket, decode, encode, resolve_update
from living_map_lora.dongle_line import format_rx, parse_line, tx_line
from living_map_lora.jobs import LinkQuality, WriteJobs
from living_map_lora.messages import (GATEWAY_HEARTBEAT_ID, MESSAGE_SIZE, MSG_ADVERT, MSG_RESOLVE, MSG_WRITE, Heartbeat,
                                      RobotTelemetry, decode_heartbeat, decode_telemetry, encode_heartbeat,
                                      encode_telemetry, from_message, is_reserved, suspect_update, to_message)


def event_packet(beacon_id=7, seq=3, **kw):
    base = dict(flags=0, mission_id=1, beacon_id=beacon_id, sequence=seq, timestamp_sec=1000, x_m=4.0, y_m=-1.5,
                event_type=1, severity=3, confidence=0.9, previous_beacon_id=6, next_beacon_id=0, ttl_sec=1800)
    base.update(kw)
    return BeaconPacket(**base)


def test_message_roundtrip_is_34_bytes():
    frame = encode(event_packet())
    msg = to_message(MSG_WRITE, frame)
    assert len(msg) == MESSAGE_SIZE == 34
    kind, packet, raw = from_message(msg)
    assert kind == MSG_WRITE and raw == frame and packet.beacon_id == 7


@pytest.mark.parametrize("bad", [b"", bytes(33), bytes([9]) + bytes(33)])
def test_bad_messages_rejected(bad):
    with pytest.raises(ValueError):
        from_message(bad)


def test_telemetry_roundtrip_and_reserved_id():
    t = RobotTelemetry("executor", "NAVIGATING", 3.25, -1.5, battery_percent=76.0, at_entrance=False,
                       target_beacon_id=4, timestamp_sec=1234, sequence=9, contact_beacon_id=3)
    packet = decode(encode_telemetry(t))
    assert is_reserved(packet.beacon_id) and packet.previous_beacon_id == 0
    back = decode_telemetry(packet)
    assert back.robot_id == "executor" and back.state == "NAVIGATING"
    assert back.x_m == pytest.approx(3.25, abs=0.01) and back.battery_percent == pytest.approx(76.0, abs=1.0)
    assert back.target_beacon_id == 4 and back.contact_beacon_id == 3


def test_telemetry_unknown_battery_and_clamped_position():
    back = decode_telemetry(decode(encode_telemetry(RobotTelemetry("writer", "FAILED", 900.0, float("nan")))))
    assert back.battery_percent < 0 and back.state == "FAILED"
    assert back.x_m == pytest.approx(327.67, abs=0.01) and back.y_m == 0.0


def test_heartbeat_flags():
    packet = decode(encode_heartbeat(Heartbeat(70000, 55, estop=True, recall_writer=True)))
    assert packet.beacon_id == GATEWAY_HEARTBEAT_ID
    hb = decode_heartbeat(packet)
    assert hb.estop and hb.recall_writer and hb.sequence == 70000 % 65536
    assert decode_heartbeat(event_packet()) is None and decode_telemetry(event_packet()) is None


def test_suspect_update_is_confidence_zero_without_resolved_flag():
    s = suspect_update(event_packet(event_type=3), 2000)
    assert s.confidence == 0.0 and not s.flags & FLAG_RESOLVED and s.sequence == 4
    with pytest.raises(ValueError):
        suspect_update(event_packet(event_type=0), 2000)


def test_dongle_lines():
    msg = to_message(MSG_ADVERT, encode(event_packet()))
    line = parse_line(format_rx(-87, 6.5, msg))
    assert line.kind == "rx" and line.rssi == -87 and line.data == msg
    assert tx_line(msg).startswith("TX ") and len(tx_line(msg)) == 3 + 68
    assert parse_line("OK").kind == "ok"
    assert parse_line("ERR busy").reason == "busy"
    assert parse_line("IMU 0 0 9.8 0.1 0 0.02").values[2] == pytest.approx(9.8)
    assert parse_line("IMU 1 2").kind == "unknown"
    assert parse_line("BAT 11.7").values == (11.7,)
    enc = parse_line("ENC 1200 -35 987654")
    assert enc.kind == "encoder" and enc.values == (1200, -35, 987654)
    assert parse_line("ENC 1 2").kind == "unknown" and parse_line("ENC a b c").kind == "unknown"
    assert parse_line('{"type":"gas","value":812}').payload["type"] == "gas"
    assert parse_line("# boot").kind == "comment"
    assert parse_line("RX -80 x 00").kind == "unknown"


def test_write_job_confirmed_by_newer_sequence_and_retried():
    jobs = WriteJobs(retry_s=3.0)
    frame = encode(event_packet(seq=10))
    jobs.start("write", frame, now=0.0, timeout_s=30.0)
    assert len(jobs.due(0.0)) == 1 and jobs.due(1.0) == [] and len(jobs.due(3.1)) == 1
    assert jobs.on_advert(event_packet(seq=9), 4.0) is None          # older copy: not yet written
    job = jobs.on_advert(event_packet(seq=10), 5.0)
    assert job.result == "confirmed" and jobs.pending() == []


def test_write_job_sequence_wraps():
    jobs = WriteJobs()
    jobs.start("write", encode(event_packet(seq=65535)), 0.0, 30.0)
    assert jobs.on_advert(event_packet(seq=1), 1.0).result == "confirmed"


def test_resolve_and_suspect_jobs_and_timeout():
    jobs = WriteJobs()
    stored = event_packet()
    jobs.start("resolve", encode(resolve_update(stored, 3000)), 0.0, 10.0)
    assert jobs.on_advert(stored, 1.0) is None
    assert jobs.on_advert(event_packet(flags=FLAG_RESOLVED, seq=4), 2.0).result == "confirmed"
    jobs.start("suspect", encode(suspect_update(event_packet(beacon_id=8, event_type=3), 5)), 0.0, 10.0)
    assert jobs.on_advert(event_packet(beacon_id=8, event_type=3), 1.0) is None
    assert jobs.on_advert(event_packet(beacon_id=8, event_type=3, confidence=0.0), 2.0).result == "confirmed"
    jobs.start("write", encode(event_packet(beacon_id=9)), 0.0, 5.0)
    jobs.due(6.0)
    assert [j.result for j in jobs.pop_finished()][-1] == "timeout"


def test_new_job_supersedes_old():
    jobs = WriteJobs()
    jobs.start("write", encode(event_packet(seq=1)), 0.0, 30.0)
    jobs.start("write", encode(event_packet(seq=2)), 1.0, 30.0)
    assert [j.result for j in jobs.pop_finished()] == ["superseded"]


def test_link_quality_from_heartbeats():
    q = LinkQuality(period_s=5.0, window_s=30.0)
    assert q.value(0.0) is None
    q.rssi(-75.0)
    assert 0.0 < q.value(0.0) <= 1.0
    for i in range(7):
        q.heartbeat(i, i * 5.0)
        q.heartbeat(i, i * 5.0 + 0.2)   # relayed duplicate
    assert q.value(30.0) == pytest.approx(1.0, abs=0.2)
    assert q.value(80.0) == pytest.approx(0.0, abs=0.01)
