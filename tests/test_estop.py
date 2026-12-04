"""Emergency stop: latched at the command post, relayed by the gateway, honest about reach."""
from living_map_command_post.demo import DemoController, DemoError
from living_map_command_post.state import CommandPostState
from living_map_gateway.estop import applies_to, broadcast_payload, estop_delivery

import pytest


def controller():
    state = CommandPostState()
    state.replace({"robots": {"writer": {"state": "ONLINE"}, "executor": {"state": "READY"},
                              "firebot": {"state": "READY"}}, "memories": [], "demo": {}})
    sent, now = [], [0.0]
    return state, sent, now, DemoController(state, sent.append, clock=lambda: now[0])


def gateway_ack(state, request, message="heard", success=True, estop=None):
    snapshot = state.snapshot()
    snapshot["demo"] = {"ack": {"request_id": request["request_id"], "success": success, "message": message},
                        "estop": estop or {}}
    state.replace(snapshot)


def test_estop_cancels_automatic_sequence_and_blocks_motion_commands():
    state, sent, now, demo = controller()
    demo.request("start")
    assert demo.pending is not None
    demo.emergency_stop()
    assert demo.phase == "HALTED" and not demo.automatic and demo.pending is None
    assert demo.verified_fleet.phase.value == "HALTED"
    assert sent[-1]["kind"] == "estop" and sent[-1]["engaged"] is True
    for action in ("start", "full_demo", "dispatch", "return_home"):
        with pytest.raises(DemoError, match="Emergency stop"):
            demo.request(action)


def test_estop_is_retried_with_the_same_id_until_acknowledged():
    state, sent, now, demo = controller()
    demo.emergency_stop()
    first = sent[-1]
    now[0] += 3.1
    demo.tick()
    assert sent[-1] is first and len(sent) == 2  # same request, resent
    gateway_ack(state, first, "E-STOP broadcast heard by executor; OUT OF REACH: writer",
                estop={"reachable": ["executor"], "unreachable": ["writer"]})
    demo.tick()
    report = demo.snapshot()["estop"]
    assert report["engaged"] and not report["pending"]
    assert report["report"]["unreachable"] == ["writer"]
    now[0] += 10
    demo.tick()
    assert len(sent) == 2  # no more retries after the ack


def test_estop_gives_up_loudly_without_acknowledgement():
    state, sent, now, demo = controller()
    demo.emergency_stop()
    for _ in range(20):
        now[0] += 3.1
        demo.tick()
    snap = demo.snapshot()["estop"]
    assert snap["engaged"] and not snap["pending"]
    assert snap["report"]["success"] is False
    assert any("may still be moving" in e["message"] for e in demo.snapshot()["events"])


def test_ack_found_in_recent_history_even_if_latest_ack_is_another_command():
    state, sent, now, demo = controller()
    demo.emergency_stop()
    request = sent[-1]
    snapshot = state.snapshot()
    snapshot["demo"] = {"ack": {"request_id": "other", "success": True},
                        "recent_acks": [{"request_id": request["request_id"], "success": True, "message": "ok"}]}
    state.replace(snapshot)
    demo.tick()
    assert demo.estop_pending is None


def test_release_never_resumes_automatically():
    state, sent, now, demo = controller()
    demo.request("full_demo")
    demo.emergency_stop()
    demo.emergency_stop(False)
    assert not demo.estop and not demo.automatic and demo.phase == "READY"
    assert sent[-1]["engaged"] is False


def test_gateway_reports_exactly_which_robots_hear_the_stop():
    routes = {"writer": {"connected": False}, "executor": {"connected": True}, "firebot": {"connected": True}}
    robots = {"writer": {"state": "ONLINE"}, "executor": {"state": "NAVIGATING"}, "firebot": {"state": "READY"}}
    delivery = estop_delivery(True, routes, robots)
    assert delivery["reachable"] == ["executor", "firebot"]
    assert delivery["unreachable"] == ["writer"]
    assert "OUT OF REACH: writer" in delivery["message"] and delivery["success"]
    robots["writer"]["state"] = "FAILED"
    assert estop_delivery(True, routes, robots)["lost"] == ["writer"]
    nobody = estop_delivery(True, {"executor": {"connected": False}}, {})
    assert not nobody["success"] and "no robot is in radio reach" in nobody["message"]


def test_robots_obey_only_broadcasts_that_name_them():
    payload = broadcast_payload(True, ["executor"], "abc")
    assert applies_to(payload, "executor") is True
    assert applies_to(payload, "writer") is None
    assert applies_to(broadcast_payload(False, ["executor"], "def"), "executor") is False
    assert applies_to("not json", "executor") is None


def _client_app(direct_stop):
    from living_map_command_post.web import create_app
    state, sent, now, demo = controller()
    return create_app(state, lambda payload: True, demo, direct_stop=direct_stop), sent, demo


def test_estop_fast_path_sends_zero_velocity_before_answering_and_only_on_engage():
    import asyncio
    import httpx
    calls = []
    app, sent, demo = _client_app(lambda: calls.append("zero") or 0.4)

    async def exercise():
        async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app), base_url="http://test") as client:
            res = (await client.post("/api/estop", json={})).json()
            assert calls == ["zero"] and res["direct_stop_ms"] == 0.4
            assert "Zero velocity sent directly" in res["message"]
            res = (await client.post("/api/estop", json={"engaged": False})).json()
            assert calls == ["zero"] and res["direct_stop_ms"] is None   # release sends no zero
    asyncio.run(exercise())
    assert [p["engaged"] for p in sent] == [True, False]   # latched path both times


def test_latched_path_still_goes_out_if_the_direct_path_fails():
    import asyncio
    import httpx

    def broken():
        raise RuntimeError("cmd_vel publisher gone")
    app, sent, demo = _client_app(broken)

    async def exercise():
        async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app), base_url="http://test") as client:
            res = await client.post("/api/estop", json={})
            assert res.status_code == 202 and res.json()["direct_stop_ms"] is None
    asyncio.run(exercise())
    assert sent and sent[-1]["kind"] == "estop"
    assert any("direct zero-velocity command failed" in e["message"] for e in demo.snapshot()["events"])


def test_broadcast_topic_is_the_shared_estop_topic():
    from living_map_gateway.estop import TOPIC
    assert TOPIC == "/robot_estop"
