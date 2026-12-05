"""Phase 2 demonstration arena (config/arena/arena.yaml) and the code that uses it."""
from collections import deque
import importlib.util
import math
from pathlib import Path

import pytest
import yaml

from living_map_executor.policy import KEEPOUT_M, keepout_radius
from living_map_writer.entrance import arena_box, boundary_mask, clip_to_box

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("arena_layout", ROOT / "src/living_map_bringup/launch/arena_layout.py")
AL = importlib.util.module_from_spec(spec)
spec.loader.exec_module(AL)
ARENA = AL.load(ROOT / "config/arena/arena.yaml")
PLATFORM = yaml.safe_load((ROOT / "config/hardware/platform.yaml").read_text(encoding="utf-8"))
W, H = ARENA["size_m"]


def inside(x, y, margin=0.0):
    return margin <= x <= W - margin and margin <= y <= H - margin


def test_layout_lies_on_the_floor():
    for _group, (x1, y1, x2, y2) in AL.segments(ARENA):
        assert inside(x1, y1) and inside(x2, y2)
    for _name, (x0, y0, x1, y1) in AL.obstacles(ARENA):
        assert x0 < x1 and y0 < y1 and inside(x0, y0) and inside(x1, y1)
    for key in ("writer_start", "executor_start", "beacon_stock"):
        assert inside(ARENA[key]["x"], ARENA[key]["y"], 0.1)
    assert {e["type"] for e in ARENA["events"]} <= {"VICTIM", "GAS_HAZARD", "BLOCKED_PATH", "FIRE"}
    assert len({e["id"] for e in ARENA["events"]}) == len(ARENA["events"])


def test_map_frame_is_the_writer_start():
    frame = AL.ArenaFrame(ARENA)
    assert frame.to_map(ARENA["writer_start"]["x"], ARENA["writer_start"]["y"]) == pytest.approx((0.0, 0.0))
    # Facing north: one metre north of the Writer is one metre ahead (+x), east is its right (-y).
    sx, sy = ARENA["writer_start"]["x"], ARENA["writer_start"]["y"]
    assert frame.to_map(sx, sy + 1.0) == pytest.approx((1.0, 0.0))
    assert frame.to_map(sx + 1.0, sy) == pytest.approx((0.0, -1.0))
    assert frame.to_arena(*frame.to_map(2.1, 0.7)) == pytest.approx((2.1, 0.7))
    start = AL.executor_start(ARENA)
    assert (start["start_x"], start["start_y"], start["start_yaw"]) == pytest.approx((0.0, -0.30, 0.0))


def test_entrance_and_floor_box_in_the_map_frame():
    assert AL.entrance_x(ARENA) == pytest.approx(ARENA["entrance_y"] - ARENA["writer_start"]["y"])
    b = AL.map_bounds(ARENA)
    assert (b["arena_min_x"], b["arena_max_x"]) == pytest.approx((-0.25, 2.75))
    assert (b["arena_min_y"], b["arena_max_y"]) == pytest.approx((-2.75, 0.25))
    # The Writer starts inside the box, in front of its entrance line.
    assert b["arena_min_x"] < AL.entrance_x(ARENA) < 0.0 < b["arena_max_x"]
    assert b["arena_min_y"] < 0.0 < b["arena_max_y"]


def test_events_file_matches_the_event_sensor_format():
    data = AL.events_in_map(ARENA)
    frame = AL.ArenaFrame(ARENA)
    for event, source in zip(data["events"], ARENA["events"]):
        assert set(event) == {"id", "type", "x", "y", "detection_radius", "severity", "confidence"}
        assert frame.to_arena(event["x"], event["y"]) == pytest.approx((source["x"], source["y"]), abs=1e-3)


# --- Reachability: a robot of the real size gets to every event through the doors ----------
RES = 0.025


def _blocked_grid(radius):
    nx, ny = round(W / RES), round(H / RES)
    blocked = [[False] * ny for _ in range(nx)]

    def seg_dist(px, py, x1, y1, x2, y2):
        dx, dy = x2 - x1, y2 - y1
        t = 0.0 if dx == dy == 0 else max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / (dx * dx + dy * dy)))
        return math.hypot(px - x1 - t * dx, py - y1 - t * dy)

    for i in range(nx):
        for j in range(ny):
            px, py = (i + 0.5) * RES, (j + 0.5) * RES
            if not inside(px, py, radius):
                blocked[i][j] = True
                continue
            if any(seg_dist(px, py, *seg) < radius for _g, seg in AL.segments(ARENA)):
                blocked[i][j] = True
                continue
            for _n, (x0, y0, x1, y1) in AL.obstacles(ARENA):
                if x0 - radius < px < x1 + radius and y0 - radius < py < y1 + radius:
                    blocked[i][j] = True
    return blocked


@pytest.fixture(scope="module")
def reachable():
    r = PLATFORM["robot"]
    # Half the robot width plus padding: the robot drives through doors straight, not turning.
    radius = r["width_m"] / 2 + r["footprint_padding_m"]
    blocked = _blocked_grid(radius)
    start = (int(ARENA["writer_start"]["x"] / RES), int(ARENA["writer_start"]["y"] / RES))
    assert not blocked[start[0]][start[1]], "the Writer's start pose is too close to a wall"
    seen, queue = {start}, deque([start])
    while queue:
        i, j = queue.popleft()
        for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            n = (i + di, j + dj)
            if 0 <= n[0] < len(blocked) and 0 <= n[1] < len(blocked[0]) and n not in seen and not blocked[n[0]][n[1]]:
                seen.add(n)
                queue.append(n)
    return seen


@pytest.mark.parametrize("event", ARENA["events"], ids=lambda e: e["id"])
def test_every_event_can_be_reached_by_the_real_robot(event, reachable):
    near = [((i + 0.5) * RES, (j + 0.5) * RES) for i, j in reachable
            if math.hypot((i + 0.5) * RES - event["x"], (j + 0.5) * RES - event["y"]) <= event["detection_radius_m"]]
    assert near, f"{event['id']}: no reachable point within its detection radius ({event['note']})"


def test_the_executor_start_is_reachable(reachable):
    s = ARENA["executor_start"]
    assert (int(s["x"] / RES), int(s["y"] / RES)) in reachable


# --- Writer boundary --------------------------------------------------------------------------
def test_arena_box_off_with_nan_and_validated():
    assert arena_box(math.nan, 1.0, 0.0, 1.0) is None
    assert arena_box(-1.0, 1.0, -2.0, 2.0) == (-1.0, -2.0, 1.0, 2.0)
    with pytest.raises(ValueError):
        arena_box(1.0, -1.0, 0.0, 1.0)


def test_boundary_mask_marks_outside_the_floor_and_behind_the_entrance():
    res, ox, oy, width, height = 0.1, -1.0, -1.0, 40, 30          # map covers x -1..3, y -1..2
    box = arena_box(-0.25, 2.75, -0.5, 1.5)
    mask = boundary_mask(width, height, res, ox, oy, -0.15, box)

    def cell(x, y):
        return mask[int((y - oy) / res) * width + int((x - ox) / res)]

    assert cell(1.0, 0.5) == -1          # on the floor
    assert cell(-0.5, 0.5) == 100        # behind the entrance line
    assert cell(2.95, 0.5) == 100        # beyond the far edge
    assert cell(1.0, 1.85) == 100        # beyond a side edge
    assert cell(1.0, -0.85) == 100
    assert boundary_mask(width, height, res, ox, oy, -0.15, None) == \
        [100 if ox + (i % width) * res < -0.15 + res / math.sqrt(2) else -1 for i in range(width * height)]


def test_free_space_at_the_arena_edge_is_not_a_frontier():
    from living_map_writer.frontier import frontier_cells
    res, ox, oy, width, height = 0.1, 0.0, 0.0, 30, 10
    data = [0 if x < 20 else -1 for _y in range(height) for x in range(width)]   # free up to x=2, unknown beyond
    assert frontier_cells(data, width, height)
    clipped = clip_to_box(data, width, height, res, ox, oy, (0.0, 0.0, 2.0, 1.0))
    assert not frontier_cells(clipped, width, height)
    assert clip_to_box(data, width, height, res, ox, oy, None) == data


# --- Executor keep-out scale ------------------------------------------------------------------
def test_keepout_scale_fits_the_arena():
    assert keepout_radius(4) == KEEPOUT_M[4]
    scale = PLATFORM["executor"]["keepout_scale"]
    fire = next(e for e in ARENA["events"] if e["type"] == "FIRE")
    victim = next(e for e in ARENA["events"] if e["id"] == "V02")
    # The bottom-right room's door must stay outside the fire keep-out.
    door = (2.48, 0.52)
    assert math.dist(door, (fire["x"], fire["y"])) > keepout_radius(4, scale) + 0.3
    assert math.dist((victim["x"], victim["y"]), (fire["x"], fire["y"])) > keepout_radius(4, scale)


# --- The video route (guided mode) ------------------------------------------------------------
def _seg_point_dist(p, a, b):
    (px, py), (ax, ay), (bx, by) = p, a, b
    dx, dy = bx - ax, by - ay
    t = 0.0 if dx == dy == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)))
    return math.hypot(px - ax - t * dx, py - ay - t * dy)


def _route():
    start = (ARENA["writer_start"]["x"], ARENA["writer_start"]["y"])
    return [start] + [tuple(p) for p in ARENA["video_route"]["points"]]


def test_video_route_keeps_the_real_robot_off_every_wall():
    r = PLATFORM["robot"]
    clearance = r["width_m"] / 2 + 0.03          # straight driving, half width + 3 cm
    route = _route()
    for a, b in zip(route, route[1:]):
        for k in range(21):
            p = (a[0] + (b[0] - a[0]) * k / 20, a[1] + (b[1] - a[1]) * k / 20)
            assert inside(*p, clearance), (a, b)
            for _g, (x1, y1, x2, y2) in AL.segments(ARENA):
                assert _seg_point_dist(p, (x1, y1), (x2, y2)) >= clearance, (a, b, (x1, y1, x2, y2))
            for _n, (x0, y0, x1, y1) in AL.obstacles(ARENA):
                assert not (x0 - clearance < p[0] < x1 + clearance and y0 - clearance < p[1] < y1 + clearance), (a, b)


def test_video_route_passes_every_event_and_ends_at_the_start():
    route = _route()
    assert route[-1] == route[0]
    spec2 = importlib.util.spec_from_file_location("arena_world", ROOT / "tools/arena_world.py")
    aw = importlib.util.module_from_spec(spec2)
    spec2.loader.exec_module(aw)
    for e in ARENA["events"]:
        closest = min(_seg_point_dist((e["x"], e["y"]), a, b) for a, b in zip(route, route[1:]))
        # Real arena events and the simulated ones (arena at 8:1) are both detected on the way.
        assert closest <= e["detection_radius_m"], e["id"]
        assert closest * aw.SIM_SCALE <= aw.SIM_DETECTION[e["type"]], e["id"]
    assert 0 < ARENA["video_route"]["return_from"] < len(ARENA["video_route"]["points"])
