# Writer validation: reliability, navigation and mapping

> Engineering results for the Writer's autonomy, measured in the Gazebo simulation
> (Ubuntu 24.04.5 under WSL2, ROS 2 Jazzy, Nav2 1.3.13, SLAM Toolbox 2.8.5, 16–18 November 2026).
> Each section states what was changed, how it was checked and what it does **not** prove.
> None of these results is a claim about physical-robot safety: the prototype is checked with
> the [acceptance checklist](IMPLEMENTATION_GUIDE.md#step-9-acceptance-checklist).

## Summary

| Area | Status | Result | Remaining limit |
|---|---|---|---|
| Beacon deployment | Pass in tests | A drop that fails to persist spends no beacon and no sequence number, and can be retried; a durable new drop is kept even if updating the previous beacon fails | Physical RF and manual placement are checked on the prototype |
| Battery | Pass in simulation | Motor energy is measured from odometry, so a SLAM map correction no longer drains the battery model; the return reserve and the latched return request are kept | The battery model is synthetic; the real pack must be measured |
| Emergency (Writer destroyed) | Pass in simulation | Repeated "destroyed" requests keep the first 3 s dying-gasp deadline; late beacon drops after a failure are refused, while existing beacons keep advertising | Physical failure modes are not simulated |
| Navigation | Partial | A* stays the primary planner; only on NO_VALID_PATH is Dijkstra tried once, before the normal recoveries | Some unreachable goals remain |
| Mapping (SLAM) | Fix validated, opt-in | A grid-extent defect in SLAM Toolbox that lost walls on the positive map edges was reproduced and fixed | No general accuracy improvement is claimed |
| Exploration robustness | Pass in tests, partial in Gazebo | Goal watchdog, bounded frontier retries and explicit end-of-exploration codes | The cooldown/retry path was not reached in a Gazebo run |

## Navigation: planner fallback

The A* planner sometimes failed to extract a path even though a legal path existed. Thirty-seven
logged failures were replayed on the exact costmap bytes. Dijkstra (NavFn) found a path in 20 of
them, and 7 of those held under every possible rounding of the logged coordinates.

**Change.** The Writer's frontier and HOME goals use a copy of the standard Nav2 recovery tree.
Only the planning leaf changes: after NO_VALID_PATH (error 208), Dijkstra is tried once, before
the unchanged recoveries. Entrance masks, padded footprints, controller collision checks and
goal tolerances are untouched (`src/living_map_writer/behavior_trees/navigate_with_planner_fallback.xml`,
native check `tests/native/verify_planner_fallback.cpp`).

| Autonomous mission | HOME time | Successful / aborted goals | Planner extraction failures | Entrance violations |
|---|---:|---:|---:|---:|
| Before | 194.3 s | 7 / 2 | 37 | 0 |
| After, run 1 | 174.3 s | 8 / 2 | 75 (45 A*, 30 Dijkstra) | 0 |
| After, run 2 | 160.3 s | 7 / 0 | 8 | 0 |
| After, final | 190.3 s | 7 / 0 | 16 | 0 |

Runs 1, 2 and final show 15, 8 and 16 A* failures each followed by a successful plan. The routes
differ from run to run, so three runs do not establish a general reliability gain.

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

**Missions.** Ground truth was the collision geometry of the Phase 1 simulated world at the time of this validation:
- 2,030 wall samples, 5 cm apart;
- 608 of them on the positive-edge faces;
- 59,091 reachable cells.

Registration uses the exact-time `map ← writer/odom` transform, with no fitted alignment.

| SLAM / run | Wall RMSE | Walls within 10 cm | Positive edges within 10 cm | Floor observed | HOME time |
|---|---:|---:|---:|---:|---:|
| Stock 1 | 2.41 cm | 97.0 % | 100 % | 99.49 % | 174.3 s |
| Stock 2 | 3.34 cm | 67.2 % | 4.9 % | 99.50 % | 160.3 s |
| Stock 3 | 2.99 cm | 97.2 % | 100 % | 99.51 % | 190.3 s |
| Patched 1 | 3.21 cm | 96.9 % | 100 % | 99.52 % | 264.5 s |
| Patched 2 | 2.86 cm | 97.1 % | 100 % | 99.50 % | 210.3 s |
| Patched 3 | 2.11 cm | 97.1 % | 100 % | 99.50 % | 210.4 s |

What this shows: every patched mission keeps all positive-edge walls, and mean wall completeness
rises from 87.1 % to 97.0 %. What it does not show: a general accuracy gain (the RMSE measured
from the fixed spawn anchor rose slightly) or faster missions (mean HOME time rose from 175 s
to 228 s, on different routes). The fix does not address the lower passage's occluded faces.
All patched missions reached HOME with zero entrance crossings across 12,753 pose samples.

## Exploration robustness

| Mechanism | Behaviour | Evidence |
|---|---|---|
| Goal watchdog | Cancels a frontier goal after 25 s without progress (90 s for HOME), after repeated recoveries without progress, or at a bounded timeout; a pose jump from a map correction is not a stall; rotation in place has a grace period | 22 unit tests; one controlled Gazebo run (below) |
| Bounded frontier retries | A failed zone gets 3 attempts with 15 s then 30 s cooldowns; nearby failures share a zone; substantial map growth re-arms it; cancellations are not counted as failures | 21 unit tests |
| Stuck detection | 45 s position window; ignores progress pauses and rotation | Unit tests + watchdog/stuck integration tests |
| HOME attempts | An unexplained HOME cancellation now consumes one bounded return attempt, so repeated cancellations end in `RETURN_FAILED` instead of looping | Regression test |
| Configuration checks | NaN and infinite values are rejected in the watchdog, frontier policy, sortie and stuck detector (a NaN sortie budget used to disable the budget return silently) | Regression tests for NaN, +∞, −∞ |
| Termination codes | Exploration complete, no frontier, battery return, budget return, return failed: each has an explicit reason | Unit tests |

**Controlled Gazebo run.** A zero-velocity fault was injected at 6.0 s of simulated time; the robot
moved at most 1.7 cm during the fault. The watchdog cancelled the goal at 30.0 s
(`recovery_limit`, after three Nav2 recoveries), before the 45 s stuck interval. The failure was
recorded as attempt 1 of 3 with a 15 s cooldown. The Writer then explored five other goals and
returned HOME with 70.5 % battery, with zero entrance violations in 669 footprint samples. The
same-zone retry and cooldown-wait paths were not reached in this run; they are covered by unit
tests only.

## Battery and emergency details

- **Battery.** A stationary 0.5 m map correction used to charge 0.18 % in one second. It now
  charges 0.03 %, the powered-time cost only. Two missions starting at 25 % reached HOME, and a
  live probe saw exactly one latched return request as the charge changed.
- **Emergency.** Repeated destruction used to extend status output to 4.8 s after the first fault.
  Now six FAILED samples are sent, the last at 2.78 s, followed by silence. A short Gazebo test
  checked these steps:
  1. The Writer went STUCK, then recovered and moved 2.37 m.
  2. An event was recorded live.
  3. The Writer was destroyed. A late beacon drop was then refused, while the existing beacons
     kept advertising.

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
- Missions: `./scripts/run_demo.sh`, then **Run full demo** with the **Returns** outcome
  ([simulation guide](SIMULATION_GUIDE.md)).
