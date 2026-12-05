"""End-to-end missions through the real command post, without ROS.

These runs drive the project's own DemoController, CommandPostState, gateway
translation, beacon protocol, radio mesh and link model against the standalone
simulator. They validate the information path and the command-post logic, not
Gazebo physics or Nav2.
"""
import math

import pytest

from living_map_standalone.server import Runtime

KEEPOUT = {"GAS_HAZARD": 2.0, "BLOCKED_PATH": 0.7, "FIRE": 1.8}


def run_until(rt, predicate, limit_s=900.0):
    start = rt.sim.t
    while rt.sim.t - start < limit_s:
        rt.step()
        if predicate():
            return True
    return False


def started(outcome="destroyed", speed="very_fast"):
    rt = Runtime(speed=speed)
    run_until(rt, lambda: rt.state.snapshot().get("robots", {}).get("writer"), 30)
    rt.demo.request("full_demo", outcome=outcome)
    return rt


@pytest.mark.parametrize("outcome", ["destroyed", "stuck", "return"])
def test_full_demo_completes_for_every_writer_outcome(outcome):
    rt = started(outcome)
    assert run_until(rt, lambda: rt.demo.phase in {"COMPLETE", "ERROR"}), rt.demo.message
    assert rt.demo.phase == "COMPLETE", rt.demo.message
    # Let the rescue robots finish their return journeys.
    assert run_until(rt, lambda: rt.demo.verified_fleet.phase.value == "COMPLETE", 300)
    snapshot = rt.state.snapshot()
    objectives = [m for m in snapshot["memories"] if m["event_type"] in (1, 4)]
    assert len(objectives) == 3 and all("RESOLVED" in m["roles"] for m in objectives)
    for robot_id in ("executor", "firebot"):
        assert snapshot["robots"][robot_id]["at_entrance"], snapshot["robots"][robot_id]["detail"]
    writer = snapshot["robots"]["writer"]["state"]
    assert writer == {"destroyed": "FAILED", "stuck": "STUCK", "return": "HOME"}[outcome]
    assert rt.demo.verified_fleet.results == {"fire_resolved": True, "victims_resolved": True,
                                              "fire_robot_returned": True, "rescue_robot_returned": True}


def test_rescue_robot_handles_the_more_severe_victim_first_and_never_enters_keepouts():
    rt = started("destroyed")
    assert run_until(rt, lambda: rt.demo.phase == "COMPLETE")
    run_until(rt, lambda: rt.demo.verified_fleet.phase.value == "COMPLETE", 300)
    memories = {m["beacon_id"]: m for m in rt.state.snapshot()["memories"]}
    order = rt.state.snapshot()["missions"]["executor"]["target_beacon_ids"]
    assert [memories[b]["severity"] for b in order] == sorted((memories[b]["severity"] for b in order), reverse=True)
    for brain in rt.sim.executors.values():
        for index, closest in brain.min_hazard_clearance.items():
            event = rt.sim.events[index]
            if event.type == "FIRE" and brain.robot_id == "executor":
                continue  # the fire is out before the rescue robot is briefed
            assert closest >= KEEPOUT[event.type] - 0.15, (brain.robot_id, event.id, closest)


def test_estop_freezes_robots_blocks_commands_and_never_resumes_by_itself():
    rt = started("stuck")
    assert run_until(rt, lambda: rt.sim.robots["firebot"].state == "NAVIGATING")
    rt.demo.emergency_stop()
    assert run_until(rt, lambda: rt.demo.snapshot()["estop"]["report"] is not None, 30)
    report = rt.demo.snapshot()["estop"]["report"]
    assert report["success"] and "firebot" in report["reachable"]
    frozen = rt.sim.robots["firebot"].pose
    run_until(rt, lambda: False, 20)
    assert rt.sim.robots["firebot"].pose == frozen
    assert rt.state.snapshot()["robots"]["firebot"]["state"] == "E_STOPPED"
    assert rt.demo.phase == "HALTED" and not rt.demo.automatic
    with pytest.raises(Exception, match="Emergency stop"):
        rt.demo.request("dispatch")

    rt.demo.emergency_stop(False)
    run_until(rt, lambda: rt.state.snapshot()["robots"]["firebot"]["state"] == "MISSION_FAILED", 30)
    run_until(rt, lambda: False, 10)
    assert rt.sim.robots["firebot"].pose == frozen  # released, but nothing resumed
    assert "halted by emergency stop" in rt.state.snapshot()["robots"]["firebot"]["detail"]


def test_link_outage_keeps_only_the_latest_snapshot_and_delivers_it_on_recovery():
    rt = started("destroyed")
    run_until(rt, lambda: rt.state.snapshot().get("memories"), 120)
    with rt.sim.lock:
        rt.sim.set_link(False, restore_after_s=15)
    before = rt.state.snapshot()["generated_at"]
    run_until(rt, lambda: False, 10)
    assert rt.state.snapshot()["generated_at"] - before < 2.5  # nothing new arrives during the outage
    assert run_until(rt, lambda: rt.state.snapshot()["network"].get("stale_snapshots_discarded"), 30)
    network = rt.state.snapshot()["network"]
    assert network["long_distance_link"] == "ONLINE"
    assert rt.state.snapshot()["generated_at"] - before > 15
    assert network["stale_snapshots_discarded"] > 0


def test_destroyed_beacon_memory_is_kept_by_the_gateway_and_mesh_reroutes():
    rt = started("destroyed")
    run_until(rt, lambda: len(rt.state.snapshot().get("memories", [])) >= 4, 300)
    target = sorted(m["beacon_id"] for m in rt.state.snapshot()["memories"])[1]
    rt.demo.request("destroy_beacon", beacon_id=target)
    run_until(rt, lambda: any(m.get("destroyed") for m in rt.state.snapshot()["memories"]), 30)
    memory = next(m for m in rt.state.snapshot()["memories"] if m["beacon_id"] == target)
    assert memory["destroyed"]
    assert run_until(rt, lambda: target in rt.state.snapshot()["mesh"].get("dead", []), 10)


def test_brief_is_refused_unless_the_robot_is_at_the_entrance():
    rt = started("destroyed")
    run_until(rt, lambda: any(m["event_type"] == 1 for m in rt.state.snapshot().get("memories", [])), 300)
    victim = next(m for m in rt.state.snapshot()["memories"] if m["event_type"] == 1)
    rt.sim.robots["executor"].pose = (15.0, 0.0)          # far inside the arena
    rt.sim._topology()
    error = rt.sim.request_mission({"robot_id": "executor", "target_beacon_ids": [victim["beacon_id"]]})
    assert error and "entrance" in error


def test_standalone_app_serves_dashboard_and_scenario():
    import asyncio
    import httpx
    rt = Runtime()
    app = rt.app()

    async def exercise():
        async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app), base_url="http://test") as client:
            assert (await client.get("/")).status_code == 200
            layout = (await client.get("/api/scenario")).json()
            assert {e["id"] for e in layout["events"]} == {"V01", "V02", "F01"}
            bad = dict(id="V01", x=-50.0, y=0.0)
            events = [bad] + [{"id": e["id"], "x": e["x"], "y": e["y"]} for e in layout["events"][1:]]
            assert (await client.post("/api/demo/restart", json={"events": events})).status_code == 422
            ok = await client.post("/api/demo/restart", json={"speed": "fast"})
            assert ok.status_code == 200
    asyncio.run(exercise())
    assert rt.sim.speed_name == "fast"
    assert math.isclose(rt.sim.t, 0.0)


def test_command_post_mechanisms_are_used_without_ros():
    """Tasks 2.4 (15 s watchdog), 2.6 (one brief per request_id), 2.7 (fleet.yaml)."""
    import yaml
    from pathlib import Path
    rt = started("destroyed")
    fleet_yaml = yaml.safe_load((Path(__file__).resolve().parents[1] / "config/fleet.yaml").read_text())
    assert set(rt.demo.fleet) == set(fleet_yaml["fleet"])
    assert rt.demo.mission_types == fleet_yaml["mission_types"]

    assert run_until(rt, lambda: rt.state.snapshot()["robots"].get("writer", {}).get("state") == "FAILED")
    assert run_until(rt, lambda: rt.state.snapshot()["robots"]["writer"].get("comms") == "COMMUNICATION_LOST", 25)

    victim = next(m for m in rt.state.snapshot()["memories"] if m["event_type"] == 1)
    briefs = []
    original = rt.sim.executors["executor"].brief
    rt.sim.executors["executor"].brief = lambda *a: (briefs.append(a), original(*a))
    for _ in range(3):  # the operator double-clicks; the browser retries
        rt.request_mission({"robot_id": "executor", "target_beacon_id": victim["beacon_id"], "request_id": "same"})
    run_until(rt, lambda: False, 30)
    assert len(briefs) == 1


def test_direct_path_holds_robots_even_when_the_latched_stop_cannot_get_through():
    """Satellite link down: /robot_estop cannot reach the gateway, but zero velocity holds the robots.
    They never heard the latched stop, so they keep their goals and continue after release."""
    rt = started("stuck")
    assert run_until(rt, lambda: rt.sim.robots["firebot"].state == "NAVIGATING")
    with rt.sim.lock:
        rt.sim.set_link(False)
    rt.direct_stop()
    rt.demo.emergency_stop()
    held = rt.sim.robots["firebot"].pose
    run_until(rt, lambda: False, 10)
    assert rt.sim.robots["firebot"].pose == held
    assert rt.sim.robots["firebot"].state == "NAVIGATING"          # did not hear /robot_estop
    rt.demo.emergency_stop(False)
    run_until(rt, lambda: False, 5)
    assert rt.sim.robots["firebot"].pose != held                    # resumes: it never dropped its goal


def test_guided_writer_drives_the_video_route_between_the_rooms():
    """Default demo: the Writer follows config/arena/routes.yaml (the arena video), not every room."""
    import yaml
    from pathlib import Path
    route = [tuple(p) for p in yaml.safe_load((Path(__file__).resolve().parents[1]
                                              / "config/arena/routes.yaml").read_text())["sim"]]
    rt = started("return")
    assert rt.sim.guided
    trail = []
    while rt.sim.robots["writer"].state != "HOME" and rt.sim.t < 600:
        rt.step()
        trail.append(rt.sim.robots["writer"].pose)
    assert rt.sim.robots["writer"].state == "HOME"
    segments = list(zip([(0.0, 0.0)] + route, route))

    def off_route(p):
        best = math.inf
        for (ax, ay), (bx, by) in segments:
            dx, dy = bx - ax, by - ay
            t = 0.0 if dx == dy == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / (dx * dx + dy * dy)))
            best = min(best, math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy))
        return best
    assert max(off_route(p) for p in trail) < 0.5
    assert all(e.seen for e in rt.sim.events)
