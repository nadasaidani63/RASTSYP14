# Writer validation: reliability, navigation and mapping

> Engineering changes to the Writer's autonomy (ROS 2 Jazzy, Nav2 1.3.13, SLAM Toolbox 2.8.5),
> with how each one is checked: unit and regression tests, native C++ checks, and Gazebo missions
> on the demonstration arena. Each section states what was changed, how it is checked and what it
> does **not** prove.
> None of these results is a claim about physical-robot safety: the prototype is checked with
> the [acceptance checklist](IMPLEMENTATION_GUIDE.md#step-9-acceptance-checklist).

## Summary

| Area | Status | Result | Remaining limit |
|---|---|---|---|
| Beacon deployment | Pass in tests | A drop that fails to persist spends no beacon and no sequence number, and can be retried; a durable new drop is kept even if updating the previous beacon fails | Physical RF and manual placement are checked on the prototype |
| Battery | Pass in tests | Motor energy is measured from odometry, so a SLAM map correction no longer drains the battery model; the return reserve and the latched return request are kept | The battery model is synthetic; the real pack must be measured |
| Emergency (Writer destroyed) | Pass in tests | Repeated "destroyed" requests keep the first 3 s dying-gasp deadline; late beacon drops after a failure are refused, while existing beacons keep advertising | Physical failure modes are not simulated |
| Navigation | Partial | A* stays the primary planner; only on NO_VALID_PATH is Dijkstra tried once, before the normal recoveries | Some unreachable goals remain |
| Mapping (SLAM) | Fix validated, opt-in | A grid-extent defect in SLAM Toolbox that lost walls on the positive map edges was reproduced and fixed | No general accuracy improvement is claimed |
| Exploration robustness | Pass in tests | Goal watchdog, bounded frontier retries and explicit end-of-exploration codes | The cooldown/retry path was not reached in a Gazebo run |

## Navigation: planner fallback

The A* planner sometimes failed to extract a path even though a legal path existed. Replaying
logged failures on the exact costmap bytes showed that Dijkstra (NavFn) finds a path in part of
them.

**Change.** The Writer's frontier and HOME goals use a copy of the standard Nav2 recovery tree.
Only the planning leaf changes: after NO_VALID_PATH (error 208), Dijkstra is tried once, before
the unchanged recoveries. Entrance masks, padded footprints, controller collision checks and
goal tolerances are untouched (`src/living_map_writer/behavior_trees/navigate_with_planner_fallback.xml`,
native check `tests/native/verify_planner_fallback.cpp`).

Gazebo missions on the arena: run `./scripts/run_demo.sh --autonomous` (frontier exploration
uses Nav2 goals; the default guided route drives on odometry) and count `NO_VALID_PATH` in the log.

## Mapping: SLAM grid-extent fix

**Finding.** Some walls on the top and right of the map were missing although the LiDAR saw them.
In SLAM Toolbox's Karto library, `OccupancyGrid::ComputeDimensions` allocates
`Round(span / resolution)` cells, while `WorldToGrid` also rounds. A return on the positive
maximum edge can therefore get an index equal to the cell count, outside the grid, and its wall
hit is discarded. A four-scan reproduction gives a 40 × 40 grid in which the negative endpoints
survive and the positive ones do not.

**Fix.** Allocate one more cell in each dimension (`patches/slam_toolbox-2.8.5-grid-extents.patch`).
Origin, resolution, conversions and occupancy thresholds are unchanged. Because it patches a
dependency, the fix is built as an **opt-in overlay** and is not enabled by default:

```bash
source /opt/ros/jazzy/setup.bash
overlay="$HOME/livingmap-slam-2.8.5-gridfix"
python3 scripts/build_slam_overlay.py "$overlay" --jobs 2      # pinned 2.8.5 source, checksums verified
./scripts/test_slam_grid_extents.sh /opt/ros/jazzy             # stock: 8 cases fail, as expected
./scripts/test_slam_grid_extents.sh "$overlay/install"         # patched: 8 cases pass
source "$overlay/install/local_setup.bash"                     # then launch as usual
```

**Native test** (`tests/native/verify_slam_grid_extents.cpp`): 8 cases (axis-aligned,
translations, rotations, non-integral spans, resolutions). The stock library keeps 2–3 of 5
endpoints per case; the patched library keeps all 5.

**Missions.** Check the patched overlay on the arena: run a Gazebo mission with it and compare
the Writer's map with the walls of `src/living_map_sim/worlds/arena.sdf` (generated from
`config/arena/arena.yaml`), registered with the exact-time `map ← writer/odom` transform. What the
native test shows: positive-edge wall hits are kept. What it does not show: a general accuracy gain.

## Exploration robustness

| Mechanism | Behaviour | Evidence |
|---|---|---|
| Goal watchdog | Cancels a frontier goal after 25 s without progress (90 s for HOME), after repeated recoveries without progress, or at a bounded timeout; a pose jump from a map correction is not a stall; rotation in place has a grace period | 22 unit tests |
| Bounded frontier retries | A failed zone gets 3 attempts with 15 s then 30 s cooldowns; nearby failures share a zone; substantial map growth re-arms it; cancellations are not counted as failures | 21 unit tests |
| Stuck detection | 45 s position window; ignores progress pauses and rotation | Unit tests + watchdog/stuck integration tests |
| HOME attempts | An unexplained HOME cancellation now consumes one bounded return attempt, so repeated cancellations end in `RETURN_FAILED` instead of looping | Regression test |
| Configuration checks | NaN and infinite values are rejected in the watchdog, frontier policy, sortie and stuck detector (a NaN sortie budget used to disable the budget return silently) | Regression tests for NaN, +∞, −∞ |
| Termination codes | Exploration complete, no frontier, battery return, budget return, return failed: each has an explicit reason | Unit tests |

## Battery and emergency details

- **Battery.** Motor energy is charged from odometry, so a stationary map correction only costs
  the powered time, not distance; the return reserve and the latched return request are kept
  (`tests/test_writer_battery_integration.py`, `tests/test_battery.py`).
- **Emergency.** Repeated destruction requests keep the first 3 s dying-gasp deadline (at most six
  FAILED samples, then silence), and a late beacon drop after a failure is refused while existing
  beacons keep advertising (`tests/test_writer_emergency_reliability.py`,
  `tests/test_writer_beacon_emergency.py`).

## Open points carried to the prototype

| Scenario | Status in simulation | How the prototype addresses it |
|---|---|---|
| LiDAR stops updating | No stale-scan guard in the Writer | `serial_hub` restarts on failure; the ultrasonic front stop; the acceptance checklist includes a LiDAR-loss test |
| Stale localization | No pose-age gate in the frontier node | SLAM on live LD06 scans; bench test step 5 |
| Nav2 unavailable before a goal | No goal is sent; no alarm or deadline | Launch order and lifecycle manager; visible in the dashboard state |
| Radio quality below the relay threshold | Policy tested (threshold 0.85) | Real LoRa link quality from the gateway heartbeat (`radio/writer_link`) |
| Beacon drop delayed or not placed | Mock-tested | No dispenser: manual placement at the published position, WRITE repeated for up to 5 min, then `unconfirmed` |
| Sudden battery drop | Battery is a model | Measured pack; calibrated on site |
| Repeated external cancellations of a frontier | Can cause goal churn | Open policy decision |
| Cancellation result never arrives | Explorer could stay busy | Needs a ROS action-level reproduction |

## Reproduce

- Unit and regression tests: `python3 -m pytest -q` (see the [test report](TEST_REPORT.md)).
- Native checks: `tests/native/verify_planner_fallback.cpp`, `tests/native/verify_slam_grid_extents.cpp`.
- Missions on the arena: `./scripts/run_demo.sh` (guided route) or `--autonomous` (frontier
  exploration), then **Run full demo** with the **Returns** outcome ([simulation guide](SIMULATION_GUIDE.md)).
