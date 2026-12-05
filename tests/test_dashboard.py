from living_map_command_post.web import create_app
from living_map_command_post.state import CommandPostState

def test_gateway_app_exposes_state_and_mission_routes():
    app=create_app(CommandPostState(),lambda payload: True)
    paths={getattr(r,'path',None) for r in app.routes}
    assert {'/','/api/state','/api/mission','/ws'} <= paths


def test_source_dashboard_assets_are_resolvable():
    from living_map_command_post.web import _dashboard_dir
    web = _dashboard_dir()
    assert web is not None
    assert (web / "index.html").is_file()
    assert (web / "app.js").is_file()


def test_command_post_and_harness_views_are_separate():
    import asyncio
    import httpx
    calls = []
    app = create_app(CommandPostState(), lambda payload: True, set_link=lambda up, after: calls.append((up, after)) or True)

    async def exercise():
        async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app), base_url="http://test") as client:
            assert (await client.get("/harness")).status_code == 200
            cut = await client.post("/api/harness/link", json={"up": False, "restore_after_s": 20})
            assert cut.status_code == 200 and "20 s" in cut.json()["message"]
            assert (await client.post("/api/harness/link", json={"up": True})).status_code == 200
            assert (await client.post("/api/harness/link", json={"up": False, "restore_after_s": -1})).status_code == 422
    asyncio.run(exercise())
    assert calls == [(False, 20.0), (True, None)]


def test_estop_endpoint_goes_through_the_uplink_and_never_claims_robots_stopped():
    import asyncio
    import httpx
    from living_map_command_post.demo import DemoController
    state = CommandPostState()
    sent = []
    demo = DemoController(state, sent.append)
    app = create_app(state, lambda payload: True, demo)

    async def exercise():
        async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app), base_url="http://test") as client:
            nothing = await client.post("/api/estop", json={"engaged": False})
            assert nothing.status_code == 409  # nothing to release yet
            res = await client.post("/api/estop", json={"reason": "Jury safety stop"})
            assert res.status_code == 202
            data = res.json()
            assert data["accepted"] is True and data["engaged"] is True
            assert "waiting for confirmation" in data["message"]
            # A brief is refused while the stop is latched.
            blocked = await client.post("/api/mission", json={"robot_id": "executor"})
            assert blocked.status_code == 409
            released = await client.post("/api/estop", json={"engaged": False})
            assert released.status_code == 202 and released.json()["engaged"] is False
    asyncio.run(exercise())
    assert [p["kind"] for p in sent] == ["estop", "estop"]
    assert sent[0]["engaged"] is True and sent[1]["engaged"] is False


def test_estop_without_command_channel_is_reported_unavailable():
    import asyncio
    import httpx
    app = create_app(CommandPostState(), lambda payload: True)

    async def exercise():
        async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app), base_url="http://test") as client:
            assert (await client.post("/api/estop", json={})).status_code == 503
    asyncio.run(exercise())


def test_jury_mission_report_exporter_elements_and_sections():
    from living_map_command_post.web import _dashboard_dir
    web = _dashboard_dir()
    html = (web / "index.html").read_text(encoding="utf-8")
    js = (web / "app.js").read_text(encoding="utf-8")

    # 1. "Generate Mission Report" button is present in the UI
    assert "Generate Mission Report" in html
    assert "btn-report" in html

    # 2. Mission report generator handles the 4 mission report items:
    # - Mission duration
    assert "Mission Duration" in js
    # - Beacons detected vs. resolved
    assert "Beacons Detected vs. Resolved" in js
    # - Hazard avoidance verification
    assert "Hazard Avoidance Verification" in js
    # - Confirmation that all robots safely returned to the entrance
    assert "Confirmation that All Robots Safely Returned to Entrance" in js
    # The report must never pre-fill results the data does not show.
    for fabricated in ("100% Avoidance Verified", "ZERO BREACHES CONFIRMED", "check-box checked",
                       "Fleet Return Confirmed"):
        assert fabricated not in js

    # 3. Print preview trigger is wired
    assert "print()" in js


def test_operations_mode_refuses_simulation_controls_but_keeps_operator_commands():
    """No simulation controls on the operator interface."""
    import asyncio
    import httpx
    from living_map_command_post.demo import DemoController
    state = CommandPostState()
    state.replace({"robots": {"writer": {"state": "PAUSED"}, "executor": {"state": "READY"}},
                   "memories": [], "demo": {}})
    sent = []
    app = create_app(state, lambda payload: True, DemoController(state, sent.append),
                     restart=lambda *a: True, set_link=lambda *a: True, ui_mode="operations")

    async def exercise():
        async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app), base_url="http://test") as client:
            assert (await client.get("/api/config")).json() == {"ui_mode": "operations", "site": "sim"}
            assert (await client.get("/harness")).status_code == 404
            assert (await client.post("/api/harness/link", json={"up": False})).status_code == 403
            assert (await client.post("/api/demo/restart", json={})).status_code == 403
            for action in ("full_demo", "fail_writer", "stuck_writer", "destroy_beacon", "cancel_auto"):
                assert (await client.post("/api/demo", json={"action": action})).status_code == 403, action
            assert (await client.post("/api/demo", json={"action": "start"})).status_code == 200
            assert (await client.post("/api/estop", json={})).status_code == 202
    asyncio.run(exercise())
    assert [p.get("action", p.get("kind")) for p in sent] == ["start", "estop"]


def test_demo_mode_is_the_default_and_marks_simulation_controls():
    from living_map_command_post.web import _dashboard_dir
    html = (_dashboard_dir() / "index.html").read_text(encoding="utf-8")
    for marker in ('href="/harness"', 'id="outcome-seg"', 'id="full-demo"'):
        line = next(l for l in html.splitlines() if marker in l)
        assert "demo-only" in line, marker
    import os
    os.environ.pop("LIVING_MAP_UI_MODE", None)
    from living_map_command_post.web import ui_mode_from_env
    assert ui_mode_from_env() == "demo"
