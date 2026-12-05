# System reference

> Packages, interfaces, state machines and configuration, for anyone reading or extending the
> code. The [architecture](architecture.md) explains the design and the reasons behind it; this
> page lists the concrete pieces.

## Packages

| Package | Type | Role |
|---|---|---|
| `living_map_interfaces` | msg/srv | 7 message types and 4 service types: the ROS interface contract |
| `living_map_writer` | Python node | Exploration supervisor: SLAM, frontier exploration, Nav2, goal watchdog, stuck detection, battery-aware return |
| `living_map_events` | Python node | Simulation event sensing from configured zones |
| `living_map_beacons` | Python lib + node | 33-byte beacon protocol (encode/decode/CRC), placement policy, aging, persistent store |
| `living_map_radio` | Python node | Simulated RF mesh: wall-aware propagation, relay topology, RSSI model |
| `living_map_gateway` | Python node | Communication boundary: frame translation, deduplication, GPS conversion, snapshot forwarding, briefing, Writer recall |
| `living_map_link_sim` | Python node | Simulated long-distance link: store-and-forward, seeded loss, bandwidth and latency |
| `living_map_executor` | Python node | Mission inheritance: beacon-graph routes, hazard keep-out, actions, write-back, SUSPECT check |
| `living_map_command_post` | Python node + web | Fleet dispatch, mission controller, FastAPI server, WebSocket telemetry, E-STOP, mission report |
| `living_map_dashboard` | Web assets | Browser UI: map, telemetry bar, harness, mission report |
| `living_map_hardware` | Python nodes | Prototype drivers: `serial_hub`, `base_driver`, `event_fusion`, `victim_camera`, `motor_test`, `gps_anchor_tool` |
| `living_map_lora` | Python node | `lora_bridge`: the real LoRa network behind the same topics as the simulated mesh |
| `living_map_uplink` | Python nodes | `gateway_uplink` / `command_post_uplink`: TCP link with store and forward |
| `living_map_sim` | Assets | Gazebo world (`mine.sdf`), robot models (Writer, Executor, fire robot), RViz configuration |
| `living_map_bringup` | Launch | Simulation (`demo.launch.py`, `navigation.launch.py`) and prototype (`hw_*.launch.py`) launch files, startup guards |
| `living_map_standalone` | Python (not ROS) | ROS-free simulator behind `tools/standalone.py` |

## What changes between simulation and prototype

| Simulation | Prototype | Same interface |
|---|---|---|
| Gazebo LiDAR, IMU, odometry | `serial_hub` (Writer LD06; Executor ToF scanner + MPU-6050; HC-SR04 on both) + `base_driver` (encoders, gyro on the Executor) | `/<robot>/scan`, `/<robot>/odom`, `/<robot>/ultrasonic`, TF |
| `living_map_events` zones | `event_fusion` (gas, heat, blocked path) + `victim_camera` (Pi Camera, YOLO on the Writer's Pi) | `DetectedEvent` |
| `living_map_radio` mesh | `lora_bridge` on every machine + LoRa beacons | `inside/*`, `gateway/*`, `radio/*` topics |
| `living_map_link_sim` | `living_map_uplink` (TCP) | `link/*` topics |
| Instant beacon creation | Beacon placed by hand where the Writer asks + LoRa WRITE confirmed by the beacon | `writer/beacon_job`, `writer/beacon_drop_result` |
| Shared simulated odometry | AMCL in the Writer's map (Executor) | `map` frame |

## Fleet state machine

```
IDLE --> FIRE --> FIRE_RETURN --> RESCUE --> RESCUE_RETURN --> COMPLETE
  |        |          |              |             |
  +--------+----------+--------------+-------------+------> FAILED
  |                                                        |
  +--------------------------------------------------------> HALTED (E-STOP)
```

| State | Meaning |
|---|---|
| FIRE | The fire robot is dispatched; fires are handled before victims |
| FIRE_RETURN | The fire robot returns; its `at_entrance` report is awaited |
| RESCUE | The rescue robot is dispatched to victims in priority order |
| RESCUE_RETURN | The rescue robot returns to the entrance |
| COMPLETE | Objectives processed and robots returned (see [interpreting completion](failure_analysis.md#interpreting-completion)) |
| FAILED | A robot could not complete (stuck, destroyed, communication lost) |
| HALTED | Emergency stop; never resumes by itself |

A watchdog marks a robot `COMMUNICATION_LOST` after 15 s without telemetry. Missions carry a
request ID and are retried every 8 s, up to 5 times. A failed robot's targets can be reassigned to
another capable robot (`config/fleet.yaml`).

On the prototype there is one Executor (`executor`). The fire robot exists only in simulation.

## Emergency stop

```
Dashboard button --> POST /api/estop {engaged: true}       (answers 202 "sent", never "stopped")
  1. Fast path: zero Twist on each robot's cmd_vel, published before the HTTP answer
     (time shown in ms), then streamed at 20 Hz while the stop is latched.
  2. Latched path: the command post cancels automatic sequencing, drops pending commands,
     halts the fleet and sends {kind: "estop", engaged, request_id} over the uplink
     (retried every 3 s with the same ID)
     --> gateway: refuses briefs, start and recall while engaged; publishes /robot_estop
         (String JSON {engaged, robots, request_id}, TRANSIENT_LOCAL) for the robots it can reach.
         On the prototype the same flag travels in the LoRa gateway heartbeat.
       --> Writer: pauses exploration, zero cmd_vel, E_STOPPED
       --> Executor: cancels its Nav2 goal, holds zero cmd_vel, E_STOPPED, mission failed
     <-- acknowledgement "heard by ...; OUT OF REACH: ..." shown in the dashboard banner
```

**Why there are two paths.** A zero `Twist` alone is overridden by the Nav2 controller on its
next cycle and leaves the goal active. The latched path needs a link round trip and only reaches
robots in radio range. Together, the robot stops at once and drops its goal as soon as it hears the
latched stop. On the prototype the fast path is the entrance Wi-Fi. Deeper in the mine the stop
arrives with the next gateway heartbeat (within 5 s). Release is an explicit, confirmed operator
action.

## Dashboard

| View | Content |
|---|---|
| `/`: command post | Live map (occupancy grid, robot trails, beacon memories, hazard zones), telemetry bar (battery estimate, RSSI bars), mission dispatch, E-STOP, mission report |
| `/harness`: simulation harness | Everything above, plus event placement, fault injection (destroy or immobilise the Writer, destroy a beacon, cut or restore the link) and restart with speed and mode |

`LIVING_MAP_UI_MODE=operations` removes the harness link and every simulation control. The
server then refuses those endpoints, which is how the dashboard is run on the prototype.

The **mission report** is printable HTML built only from the telemetry the command post received:
- mission duration and sequence, including any E-STOP;
- beacons detected versus resolved;
- the closest approach of each robot's trail to each hazard, compared with its keep-out radius;
- each robot's own return report;
- a blank evaluator sign-off.

## ROS interface

All nodes except the Gazebo bridges run in the `/living_map` namespace.

### Messages

| Message | Purpose |
|---|---|
| `RobotStatus` | Robot ID, state, pose, heartbeat, detail, battery, `at_entrance`, `return_failed` |
| `BeaconMemory` | A decoded beacon memory |
| `DetectedEvent` | An event sensed by the Writer (zones in simulation, sensors on the prototype) |
| `MissionBrief` | Who goes and what: robot, ordered `target_beacon_ids`, objective |
| `BeaconSeedBatch` | The memories and the Writer's map delivered with a brief |
| `BeaconStatus`, `NetworkStatus` | Defined; mesh state currently travels as JSON on `radio/topology` |

### Services

| Service | Purpose |
|---|---|
| `DeployBeacon` | The Writer asks the beacon node to place a beacon |
| `ResetSystem` | Full reset (beacon node) |
| `StartMission`, `FailRobot` | Defined; missions travel as JSON over the link, and the harness uses std_srvs `writer/fail`, `writer/set_stuck`, `writer/set_enabled` |

### Main topics

| Topic (under `/living_map` unless absolute) | Type | Publisher → subscriber |
|---|---|---|
| `inside/rf_tx` | ByteMultiArray (33-byte frame) | Beacons → radio / `lora_bridge` |
| `gateway/rf_rx` | ByteMultiArray | Radio / `lora_bridge` → gateway |
| `inside/<robot>_status` | RobotStatus | Robot → radio / `lora_bridge` |
| `gateway/robot_status` | RobotStatus | Radio / `lora_bridge` → gateway |
| `gateway/map_rx` | OccupancyGrid (TRANSIENT_LOCAL) | Radio / `lora_bridge` → gateway |
| `radio/metrics`, `radio/topology` | Float32MultiArray / String (JSON) | Radio / `lora_bridge` → gateway |
| `inside/mission_brief` | MissionBrief | Gateway → Executors |
| `inside/<robot>_seed_batch` | BeaconSeedBatch | Gateway → Executor |
| `inside/<robot>_beacon_write`, `inside/<robot>_beacon_confirmed` | ByteMultiArray / UInt16 | Executor ↔ radio / `lora_bridge` |
| `gateway/beacon_confirmed` | UInt16 | `lora_bridge` → gateway (Executor beacon contact, prototype) |
| `writer/beacon_job`, `writer/beacon_drop_result` | String (JSON) | Beacon node ↔ `lora_bridge` (prototype drops) |
| `/living_map/writer_return_request` | Bool (TRANSIENT_LOCAL) | Gateway / `lora_bridge` → Writer |
| `link/gateway_tx`, `link/command_post_tx`, `link/status` | String (JSON) / Bool | Gateway ↔ link (simulated or TCP uplink) ↔ command post |
| `/robot_estop` | String (JSON `{engaged, robots, request_id}`) | Gateway / `lora_bridge` → robots |
| `/<robot>/cmd_vel` | Twist | Nav2 and the command post's E-STOP fast path → robot |
| `/<robot>/wheel_ticks` | Int64MultiArray | `serial_hub` → `base_driver` (prototype) |
| `<ns>/serial/tx`, `<ns>/payload/events` | String | Any node → ESP32 / ESP32 payload → `event_fusion`, `lora_bridge` (prototype) |

## Configuration

| File | Controls |
|---|---|
| `config/events.yaml` | Simulation event positions (victims, gas, fire, blocked paths) |
| `config/fleet.yaml` | Dispatchable robots, capabilities and mission-type priority `[4, 1]` (fire, then victims) |
| `config/gps_anchor.yaml` | Map origin → WGS84 anchor and compass declination |
| `config/link.yaml`, `config/rf.yaml` | Simulated link and RF models |
| `config/serial.yaml` | Serial radio transport (port, baud, reconnect backoff) |
| `config/nav2/`, `config/slam/` | Nav2 and SLAM Toolbox parameters (simulation) |
| `config/hardware/platform.yaml` | Prototype geometry, speeds, Nav2 rates, beacon count; the source of the generated hardware parameters |
| `config/hardware/writer.yaml`, `executor.yaml` | Prototype drivers: serial port, motor pins, encoders, sensors, camera |
| `config/hardware/gateway.yaml`, `gps_anchor.yaml` | Gateway serial port, uplink and GPS anchor on site |

## Design decisions

| Decision | Reason |
|---|---|
| **Memories live in the beacons, not in the Writer** | Losing the Writer must not lose the mission's knowledge |
| **Nothing crosses the radio boundary except through the gateway** | A real mine has no other path; the simulation enforces the same rule so its results mean something |
| **The command post chooses who and what, never the route** | The Executor knows its local situation best; the command post only has delayed snapshots |
| **E-STOP uses two paths** | Speed (zero velocity at once) and reliability (latched stop that cancels goals); see above |
| **Operations mode hides simulation controls** | On the real system an operator must not be able to "destroy" a robot from the dashboard |
| **Return reports come from the robots** (`at_entrance`, `return_failed`) | The command post reports what robots say, not what it assumes; failed returns stay visible |
| **SUSPECT reuses the write-back path** (confidence 0) | The flags byte is full; no frame or firmware change was needed |
| **Robot telemetry and E-STOP travel as beacon frames with reserved IDs** | The beacons relay them with no firmware change |
| **Hardware parameters are generated from one file** (`platform.yaml`) | The simulation parameters stay untouched; one measured footprint and speed set feeds Nav2 and SLAM |
| **Planner fallback only on NO_VALID_PATH** | Dijkstra recovers some A* extraction failures without weakening any safety check ([Writer validation](writer_validation.md)) |
| **SLAM grid-extent fix is opt-in** | It patches an upstream dependency; it is validated in simulation but not enabled by default ([Writer validation](writer_validation.md)) |
