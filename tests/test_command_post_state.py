"""Command post state, fleet configuration and mission reassignment."""
from pathlib import Path

import yaml

from living_map_command_post.demo import FLEET, MISSION_TYPES, DemoController, plan_dispatch
from living_map_command_post.state import CommandPostState

ROOT = Path(__file__).resolve().parents[1]


def test_stale_snapshot_is_rejected_and_does_not_overwrite():
    state = CommandPostState()
    assert state.replace({"generated_at": 100.0, "memories": [{"beacon_id": 1}]})
    assert state.replace({"generated_at": 90.0, "memories": []}) is False
    assert state.snapshot()["memories"] == [{"beacon_id": 1}]


def test_newer_or_equal_snapshot_is_accepted():
    state = CommandPostState()
    state.replace({"generated_at": 100.0, "memories": []})
    assert state.replace({"generated_at": 100.0, "memories": [{"beacon_id": 2}]})
    assert state.replace({"generated_at": 101.0, "memories": [{"beacon_id": 3}]})
    assert state.snapshot()["memories"] == [{"beacon_id": 3}]


def test_snapshot_without_timestamp_is_still_accepted():
    state = CommandPostState()
    state.replace({"generated_at": 100.0, "memories": []})
    assert state.replace({"memories": [{"beacon_id": 4}]})


def test_unchanged_map_is_kept_when_gateway_omits_it():
    state = CommandPostState()
    state.replace({"generated_at": 1.0, "map_version": 7, "map": {"width": 2}})
    state.replace({"generated_at": 2.0, "map_version": 7})
    assert state.snapshot()["map"] == {"width": 2}


def test_fleet_yaml_matches_built_in_defaults_and_drives_dispatch():
    config = yaml.safe_load((ROOT / "config" / "fleet.yaml").read_text())
    assert config["mission_types"] == MISSION_TYPES
    assert {k: set(v["capabilities"]) for k, v in config["fleet"].items()} == \
        {k: set(v["capabilities"]) for k, v in FLEET.items()}
    snapshot = {"robots": {"firebot": {"state": "READY"}, "executor": {"state": "READY"}},
                "memories": [{"mission_id": 1, "beacon_id": 5, "event_type": 4, "freshness": "FRESH", "severity": 3, "confidence": 0.9},
                             {"mission_id": 1, "beacon_id": 6, "event_type": 1, "freshness": "FRESH", "severity": 3, "confidence": 0.9}]}
    plan = plan_dispatch(snapshot, fleet=config["fleet"], mission_types=config["mission_types"])
    assert [robot for robot, _ in plan] == ["firebot", "executor"]  # fire first


def test_unfinished_fire_is_reassigned_to_another_capable_ready_robot():
    fleet = {"firebot": {"capabilities": {4}}, "firebot2": {"capabilities": {4}}, "executor": {"capabilities": {1}}}
    state, sent = CommandPostState(), []
    demo = DemoController(state, sent.append, fleet=fleet)
    demo.dispatched, demo.dispatch_targets = ["firebot"], {"firebot": [5]}
    snapshot = {"robots": {"firebot": {"state": "MISSION_FAILED"}, "firebot2": {"state": "READY"},
                           "executor": {"state": "READY"}},
                "memories": [{"beacon_id": 5, "event_type": 4, "freshness": "FRESH"}]}
    assert demo._try_reassign(snapshot, "firebot") is True
    assert sent[-1]["robot_id"] == "firebot2"            # capable, not the rescue robot
    assert sent[-1]["target_beacon_ids"] == [5]
    # With no capable ready robot left there is nothing to reassign to.
    assert demo._try_reassign(snapshot, "firebot2") is False
