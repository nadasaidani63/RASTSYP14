# Command and control requirements check

> Each command-and-control requirement, where it is implemented and how it is checked.
> ✅ met · ⚠️ met with a deviation · ⛔ not implemented.

## Interfaces between the robots and the outside

| Interface | Implementation | Status |
|---|---|---|
| Beacon frame | 33 bytes, `!BBHHHIhhhHBBBHHH` + CRC-32 (`living_map_beacons/protocol.py`); the same bytes in the LoRa firmware | ✅ |
| Mission brief | `/living_map/inside/mission_brief` (MissionBrief) | ✅ |
| Robot status | `/living_map/inside/{robot_id}_status` (RobotStatus, including `at_entrance` and `return_failed`) | ✅ |
| Seed batch, beacon write and confirmation, map | `inside/<robot>_seed_batch`, `inside/<robot>_beacon_write`, `_beacon_confirmed`, `gateway/map_rx` | ✅ |
| Emergency stop | Two paths: zero `Twist` on each robot's `cmd_vel`, and a latched `/robot_estop` (String JSON `{engaged, robots, request_id}`); a robot obeys only if its ID is listed and stays stopped until released by name ([details](SYSTEM_REFERENCE.md#emergency-stop)) | ✅ |
| Common entrance datum | Simulation: the rescue robots start 2 m from the Writer's origin with their own odometry. Prototype: the Executor localizes with AMCL in the Writer's map from its configured start pose at the entrance | ⚠️ simulation / ✅ prototype |

## Radio and gateway

| Requirement | Implementation | Status |
|---|---|---|
| Protocol encode/decode | `tests/test_protocol.py` | ✅ |
| Serial radio listener | `SerialTransport` (simulation path); `serial_hub` + `lora_bridge` on the prototype | ✅ |
| Serial → gateway | Frames feed the gateway's `on_packet` | ✅ |
| Duplicate suppression | LRU cache of 4096 (beacon, sequence) pairs, shared by the ROS gateway and the standalone simulator | ✅ |
| Link quality (RSSI) | RSSI reaches the dashboard inside the gateway snapshot (`network.last_rssi_dbm`), and the Writer's link quality is published on `radio/writer_link`; a dedicated `/living_map/radio/link_quality` topic is not published | ⚠️ |

## Dispatch

| Requirement | Implementation | Status |
|---|---|---|
| Priority: fire first, then victims by severity and freshness | `MISSION_TYPES = [4, 1]`; end-to-end test checks the order | ✅ |
| Dispatch on operator command or when the Writer reaches HOME | Automatic on HOME in the automatic sequence; in manual mode the operator presses Dispatch | ⚠️ |
| Fire first, rescue robot held at the entrance | The rescue robot is briefed only after the fire robot reports back (or could not, or after a 10 min safety net) | ✅ |
| Telemetry watchdog (15 s → COMMUNICATION_LOST) | ROS node and standalone runtime | ✅ |
| Mock robot for testing | `tools/mock_robot.py` | ✅ |
| Request IDs, 8 s × 5 retries, stale-snapshot rejection | ROS node and standalone runtime; tested | ✅ |
| Fleet defined in `config/fleet.yaml` | ROS node and standalone runtime; tested | ✅ |
| Reassignment on failure | `_try_reassign`; tested | ✅ |

## Map and coordinates

| Requirement | Implementation | Status |
|---|---|---|
| GPS anchor | `config/gps_anchor.yaml` (simulation); `config/hardware/gps_anchor.yaml` surveyed on site with `gps_anchor_tool` from the GY-NEO6MV2 on the LoRa dongle | ✅ |
| SLAM map delivered with TRANSIENT_LOCAL durability | `gateway/map_rx` | ✅ |
| Keep-out radii 2.0 / 1.8 / 0.7 m, lethal cost 100 | Executor policy; the standalone test checks that robots never enter them | ✅ |
| Standoff vector: beacon (10, 5) + 2 m at 0° → event (12, 5) | Explicit test | ✅ |

## Dashboard

| Requirement | Implementation | Status |
|---|---|---|
| Runs without ROS | `python -m living_map_command_post.web --snapshot FILE` (static), `./scripts/run_standalone.sh` (live) | ✅ |
| No simulation controls for operators | `LIVING_MAP_UI_MODE=operations`: harness link, outcome selector and "Run full demo" hidden; the server answers 403/404 to every simulation endpoint | ✅ |
| Telemetry bar (green > 12 V, red < 11.1 V) | Battery estimate per robot, labelled FireBot and RescueBot | ✅ |
| Map markers | Fire pin turns green when resolved, victim triage badge, 2 m gas ring | ✅ |
| E-STOP: zero velocity within 50 ms | Zero `Twist` published before the HTTP answer; the time is shown in the dashboard. Not measured under ROS; on the prototype the checklist measures the full stop | ✅ in code |
| Mission report with print preview | Duration and sequence, detected vs resolved beacons, hazard clearance, robot returns, blank sign-off | ✅ |

## Open points

- Publish RSSI on its own `/living_map/radio/link_quality` topic.
- Dispatch automatically when the Writer reaches HOME outside the automatic sequence.
- Make the simulation use the same entrance datum as the prototype.
