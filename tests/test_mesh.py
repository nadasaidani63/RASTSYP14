import json
from pathlib import Path

import pytest

from living_map_radio.mesh import GATEWAY, RadioMesh
from living_map_radio.model import RFModel, walls_crossed
from living_map_radio.walls import load_walls

ROOT = Path(__file__).resolve().parents[1]
WALLS = load_walls(ROOT / "src/living_map_sim/worlds/arena.sdf")
GATEWAY_XY = (-1.52, -1.2)     # config/gps_anchor.yaml: home room, against the back wall
# Points on the arena route (simulated map frame, arena at 8:1; config/arena/routes.yaml).
CORRIDOR = (8.4, -2.4)          # in front of the building, no wall in between
UNDER_SLAB = (10.4, -11.6)
FIRE_DOOR = (10.0, -18.8)
FIRE_ROOM = (15.2, -18.96)      # deepest point: four walls from the gateway
V01_ROOM = (14.0, -5.36)


def mesh(seed=7, **kwargs):
    return RadioMesh(RFModel(seed, walls=WALLS), GATEWAY_XY, **kwargs)


def test_world_walls_are_loaded_in_the_writer_map_frame():
    import yaml
    arena = yaml.safe_load((ROOT / "config/arena/arena.yaml").read_text())
    segments = sum(len(v) for v in arena["walls"].values())
    assert len(WALLS) == segments + len(arena["obstacles"])
    # The home room's south wall (arena y = 0) lies 2 m behind the Writer spawn (0.25 m at 8:1).
    assert any(abs(x + 2.0) < 1e-6 and w == pytest.approx(0.3) for x, _y, w, _h in WALLS)


def test_rock_walls_attenuate_the_link():
    model = RFModel(walls=WALLS)
    open_floor = model.link(GATEWAY_XY, CORRIDOR)
    behind_rock = model.link(GATEWAY_XY, UNDER_SLAB)
    assert open_floor.walls == 0 and open_floor.probability > 0.9
    assert behind_rock.walls == 2 and behind_rock.probability == 0.0
    assert behind_rock.rssi_dbm < open_floor.rssi_dbm - 15


def test_segment_wall_crossing_counts_each_wall_once():
    assert walls_crossed((0.0, 0.0), (6.0, 0.0), [(3.0, 0.0, 0.35, 4.0)]) == 1
    assert walls_crossed((0.0, 3.0), (6.0, 3.0), [(3.0, 0.0, 0.35, 4.0)]) == 0


def test_deep_memory_reaches_the_gateway_only_through_relays():
    radio = mesh()
    deep = 9
    for beacon_id, point in {1: (2.8, 0.0), 2: CORRIDOR, 3: UNDER_SLAB, 4: FIRE_DOOR, deep: FIRE_ROOM}.items():
        radio.update_beacon(beacon_id, point)
    assert radio.link(deep, GATEWAY).probability == 0.0
    routes = radio.routes()
    assert routes[deep].hops >= 3
    assert routes[deep].path[0] == deep
    delivered = [radio.flood(deep) for _ in range(20)]
    assert sum(result.delivered for result in delivered) >= 18
    assert all(result.gateway_hops >= 2 for result in delivered if result.delivered)


def test_destroyed_relay_is_routed_around_or_reported_unreachable():
    radio = mesh()
    for beacon_id, point in {1: CORRIDOR, 2: UNDER_SLAB, 3: FIRE_DOOR, 4: (5.6, -17.84),
                             5: FIRE_ROOM, 6: V01_ROOM}.items():
        radio.update_beacon(beacon_id, point)
    before = radio.routes()[5]
    relay = before.path[1]
    radio.kill(relay)
    after = radio.routes().get(5)
    assert relay not in radio.alive()
    if after is not None:
        assert relay not in after.path
    else:
        assert 5 in radio.topology()["unreachable"]
    assert not radio.flood(relay).delivered


def test_robot_telemetry_uses_the_best_route():
    radio = mesh()
    radio.update_beacon(1, CORRIDOR)
    radio.update_beacon(2, UNDER_SLAB)
    radio.update_beacon(3, FIRE_DOOR)
    routes = radio.routes()
    near = radio.route_from((0.0, 0.0), routes)
    assert near is not None and near.hops == 1 and near.path == ()
    deep = radio.route_from(FIRE_ROOM, routes)
    assert deep is not None and deep.hops >= 2
    assert radio.route_from(FIRE_ROOM, {}) is None


def test_uplink_quality_is_what_the_writer_measures():
    radio = mesh()
    radio.update_beacon(1, CORRIDOR)
    routes = radio.routes()
    assert radio.uplink_quality((9.0, -2.4), routes) > 0.95
    assert radio.uplink_quality(FIRE_ROOM, routes) < 0.5


def test_mesh_sampling_is_reproducible():
    def run():
        radio = mesh(seed=3)
        for beacon_id, point in {1: CORRIDOR, 2: UNDER_SLAB, 3: FIRE_DOOR}.items():
            radio.update_beacon(beacon_id, point)
        return [radio.flood(3).gateway_hops for _ in range(10)]
    assert run() == run()


def test_topology_snapshot_is_serialisable():
    radio = mesh()
    radio.update_beacon(1, CORRIDOR)
    radio.update_beacon(2, FIRE_ROOM)
    topology = radio.topology({"writer": (15.0, -18.5)})
    json.dumps(topology)
    assert topology["routes"]["1"]["hops"] == 1
    assert topology["robots"]["writer"]["connected"] is False
    assert topology["robots"]["writer"]["uplink_p"] == pytest.approx(
        radio.uplink_quality((15.0, -18.5)), abs=1e-3)
