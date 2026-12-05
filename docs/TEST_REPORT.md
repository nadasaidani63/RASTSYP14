# Test report

> Central pytest suite, run on 4 December 2026 (Python 3.14, pytest 8.4.2),
> **without ROS 2**.

## Summary

| Metric | Value |
|---|---|
| Collected | 507 |
| Passed | 496 |
| Skipped | 11 (Writer node and ROS serialization tests that need `rclpy` / `ament_index_python`; they run on a ROS 2 machine) |
| Failed | 0 |
| Duration | ~30 s (the standalone end-to-end missions take most of it) |

Reproduce with `python3 -m pytest -q` from the repository root, after
`pip install -r requirements-dev.txt`.

## What this suite does and does not cover

- **Covered:** every pure-Python module (protocol, aging, placement, radio mesh,
  link model, gateway translation and forwarding, transport, executor route and
  policy, frontier selection, battery, command-post controller, fleet tracker,
  E-STOP logic, web API), the firmware copies (shared radio files and settings identical on every board), the demonstration arena (frame conversion, floor box, every event reachable by the real robot through the doors), the real-robot drivers (track mixing, encoder odometry,
  track speed loop, LiDAR/IMU/encoder line parsing, camera voting), the LoRa
  bridge and the gateway uplink, the hardware launch parameters generated from
  `config/hardware/platform.yaml`, the dashboard's static assets, and **complete operator
  missions run end to end against the standalone simulator** through the real
  command post (`test_standalone_sim.py`).
- **Not covered:** anything that needs a ROS 2 runtime: the ROS nodes
  themselves (Writer, Executor, gateway, beacons, radio, events), Nav2, SLAM and
  Gazebo. Those are covered by Gazebo runs on a ROS machine (`./scripts/run_demo.sh`)
  and, on the prototype, by the acceptance checklist of the
  [implementation guide](IMPLEMENTATION_GUIDE.md#step-9-acceptance-checklist).
  The firmware is checked by compiling it (below), not by unit tests.
- **Dashboard UI** was exercised in headless Chrome (Playwright) against the
  standalone simulator: full demo, E-STOP engage/release with confirmation,
  report generation, harness and phone layouts, with no console errors. These
  browser checks are manual scripts, not part of the pytest suite.

## Tests per file

| File | Tests | Coverage |
|---|---:|---|
| `test_protocol.py` | 11 | 33-byte frame round trip, CRC corruption, range/version validation, resolve-only updates |
| `test_aging.py` | 7 | Per-event freshness boundaries, TTL can shorten but not extend policy |
| `test_placement.py` | 8 | Corridor/junction/dead-end classification, policy priorities, budget, relay separation |
| `test_store_resilience.py` | 2 | Persistence with backup recovery, quarantine of a corrupt primary |
| `test_coordinate_contract.py` | 3 | Event/gateway frames, Executor and fire-robot spawn offsets |
| `test_mesh.py` | 9 | Wall attenuation, routing, destroyed relay, telemetry route, reproducibility |
| `test_rf.py` | 2 | Piecewise RF curve, seeded reproducibility |
| `test_long_distance_link.py` | 3 | Outage store-and-forward, latency/bandwidth, seeded loss |
| `test_transport.py` | 12 | Serial frame parser resync, RSSI trailer, reconnect backoff, dedup window |
| `test_gateway_helpers.py` | 6 | Compass conversion, coarse map, compact mesh, link budget |
| `test_gateway_memory.py` | 2 | Frame → memory translation shared by ROS gateway and simulator |
| `test_dedup.py` | 1 | Duplicate suppression |
| `test_forward.py` | 1 | Outage recovery forwards only the latest snapshot |
| `test_gps.py` | 3 | Map → ENU → WGS84, compass headings |
| `test_graph.py` | 5 | Beacon graph shortest path, hazard blocking |
| `test_route.py` | 11 | Hazard detours, shortcuts, fire approach |
| `test_executor_policy.py` | 6 | Keep-out discs, driven vs inferred link cost |
| `test_executor_wall_safety.py` | 5 | Body clearance, unreachable goals, inherited map margins |
| `test_executor_confirmation.py` | 1 | Write-back confirmation survives memory refresh |
| `test_mission.py` | 1 | Target selection by confidence, expired excluded |
| `test_frontier.py` | 11 | Frontier selection, blacklists, entrance exclusion |
| `test_writer_sortie.py` | 10 | Exploration completion, budget-forced return, stuck window |
| `test_battery.py` | 3 | Drain model, turn-back reserve |
| `test_fleet.py` | 10 | Watchdog, staged fire-then-rescue, comm loss pause, halt without auto-resume |
| `test_demo_control.py` | 25 | DemoController gating, retries, outcomes, priority, reassignment, API validation |
| `test_estop.py` | 10 | E-STOP fast path before the HTTP answer and only on engage, latched path survives a failed fast path, `/robot_estop` topic, latching, retries with the same ID, give-up warning, ack history, release, gateway reach report, broadcast addressing |
| `test_command_post_state.py` | 6 | Stale-snapshot rejection, map retention, fleet configuration |
| `test_scenario.py` | 11 | Event placement validation, scenario freshness |
| `test_dashboard.py` | 8 | Routes, assets, harness separation, operations mode refuses simulation controls, E-STOP 202/409/503 semantics, report elements |
| `test_standalone_sim.py` | 11 | Full demo for each Writer outcome (destroyed, stuck, returns); severity order and keep-out clearance; E-STOP freezes robots and never resumes; link outage; destroyed beacon; brief refused away from the entrance; standalone app endpoints; operator workflow (brief, dispatch, recall); direct E-STOP path holds robots during a link outage |
| `test_integration_flow.py` | 1 | Event → beacon → radio → gateway → executor information path |
| `test_runtime_integration_guards.py` | 4 | Namespaced Nav2 plugins, byte payloads, declared dependencies |
| `test_robot_models.py` | 4 | Robot model structure |
| `test_writer_entrance.py` | 86 | Entrance virtual wall: rotated-footprint containment, costmap masks, safe home and frontier goals (2 cases need ROS) |
| `test_writer_frontier_policy.py` | 21 | Failed-frontier cooldowns, bounded zone retries, visited-goal suppression |
| `test_writer_goal_watchdog.py` | 22 | Navigation goal watchdog: stalls, rotation grace period, recoveries, timeouts |
| `test_writer_progress.py` | 8 | Progress-window configuration validation |
| `test_writer_watchdog_stuck_integration.py` | 8 | Stuck detection feeding the watchdog |
| `test_writer_hardware_adapter_mocks.py` | 16 | Sensor and beacon adapter contracts: stale data, acknowledgement deadlines, rejections |
| `test_hardware_drivers.py` | 21 | Track mixing and limits, encoder odometry (quadrature, single channel, wrap, reboot), track speed PI loop, LD06/IMU/encoder line parsing, motor channels match `config/hardware/*.yaml`, camera frame voting |
| `test_lora_link.py` | 14 | 34-byte radio frames, telemetry and reserved IDs, heartbeat E-STOP/recall flags, dongle lines, beacon write/resolve/SUSPECT jobs with retries, link quality |
| `test_uplink.py` | 4 | Line codec, outbox persistence, loopback delivery and acknowledgement across an outage |
| `test_hardware_launch_params.py` | 4 | Nav2/SLAM parameters generated for the real platform (footprint, speeds, rates, no simulated time) |
| `test_ros_serialization.py` and 8 Writer node files | 1 each | **Skipped** without ROS (need `rclpy`) |

## Other checks run

| Check | Result |
|---|---|
| `python3 tools/headless_demo.py` | Passes |
| `ruff check --select F,E9,B` | Clean except three `B023` reports in `executor/node.py` (closures used synchronously inside the loop; not a bug) and one intentional unused `importorskip` result |
| `node --check` on `app.js` | Passes |
| Robot ESP32 firmware (`arduino-cli compile`, Writer and Executor builds) | Compiles (25 % / 24 % of flash) |
| ROS build (`colcon build`) | Run on the Ubuntu 24.04 / ROS 2 Jazzy machines (see the implementation guide, step 4) |
