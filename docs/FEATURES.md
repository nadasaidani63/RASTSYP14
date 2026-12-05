# Feature catalogue

> Every feature of LivingMap, grouped by subsystem. The [architecture](architecture.md) explains
> how they fit together, the [test report](TEST_REPORT.md) how they are checked, and the
> [implementation guide](IMPLEMENTATION_GUIDE.md) how the prototype is built.

## Writer robot

| Feature | Description |
|---|---|
| Frontier-based exploration | BFS frontier detection on occupancy grid, goal selection avoiding visited areas |
| SLAM Toolbox integration | LiDAR-based mapping with SLAM Toolbox lifecycle management |
| Nav2 navigation | Full Nav2 stack: controller, planner, behavior server, velocity smoother |
| Stuck detection | Rolling window progress check; ignores rotation-only pauses |
| Battery-aware return | Sortie budget tracking; forces return when budget exhausted |
| Beacon deployment | DeployBeacon service; standoff placement at events, junctions, relays |
| Writer return request | Writer subscribes to `/living_map/writer_return_request` (Bool, TRANSIENT_LOCAL) |
| `at_entrance` reporting | Status field set true when writer state is HOME |
| `return_failed` reporting | Status field set true when return cannot complete |
| Demo fallback mode | `demo_fallback.py` for testing without Nav2 |
| Scan frames tool | `scan_frames.py` for debugging radio frame capture |
| Frontier explorer node | Standalone `frontier_node.py` for exploration without full writer stack |
| Navigation goal watchdog | Cancels a stalled goal (no progress, repeated recoveries, timeout) before the 45 s stuck detector; longer limits for HOME |
| Bounded frontier retries | Failed frontier zones get 3 attempts with 15 s then 30 s cooldowns; map growth re-arms them |
| Planner fallback | Nav2 behaviour tree tries Dijkstra once when A* returns NO_VALID_PATH, before the normal recoveries |
| Entrance virtual wall | Costmap mask and rotated-footprint checks keep the Writer from leaving through the entrance while exploring |
| Explicit termination codes | Exploration complete, battery return, budget return, return failed: each has its own reason code |

## Executor robots (rescue and fire)

| Feature | Description |
|---|---|
| Beacon graph navigation | Builds graph from inherited beacon memories; shortest path with hazard avoidance |
| Hazard keep-out | Gas/fire zones create exclusion radius; spatial edges respect predicates |
| Timed actions | Fire extinguishing and victim assistance are timed actions at standoff |
| Write-back (RESOLVED) | Robot writes RESOLVED flag into beacon memory after completing action |
| SUSPECT check | When consecutive LiDAR scans see a recorded blockage clear, the Executor writes the memory back with confidence 0 (SUSPECT) and stops treating it as blocked |
| Mission brief processing | Receives MissionBrief, selects target, plans route |
| Beacon seed batch | Bulk beacon transfer from gateway for inherited memories |
| Map seed from writer | Receives writer's occupancy grid via MissionBrief |
| `at_entrance` reporting | Set true when homing complete and near entrance |
| `return_failed` reporting | Set true when homing fails |

## Beacon system

| Feature | Description |
|---|---|
| 33-byte frame protocol | Compact binary encoding with protocol version, flags, position, event, chain, TTL |
| CRC32 validation | 4-byte CRC protects frame integrity |
| Protocol v1 to v2 upgrade | Store upgrades v1 memories on read |
| Placement policy | Event standoff, entrance, junction, relay, spacing policies |
| Aging and freshness | Per-event TTL with freshness scoring for target selection |
| Persistent store | File-based store with backup recovery and quarantine for corrupt data |
| Resolve matching | Exact coordinate matching for resolve flag write-back |
| Protocol decode/encode | Full bidirectional codec |
| Standoff bearing | Beacon points at its event with bearing and range |

## Radio mesh

| Feature | Description |
|---|---|
| Wall-aware propagation | Walls attenuate RF signal; segment crossing detection |
| Relay topology | Beacons relay through mesh; destroyed relay routed around or reported unreachable |
| RSSI modelling | Piecewise RF curve with distance and wall attenuation |
| Best route selection | Robot telemetry uses best mesh route to gateway |
| Topology serialization | Network status snapshot is JSON-serializable |
| Reproducible sampling | Seeded random for reproducible mesh behaviour |
| Radio node | ROS node publishing NetworkStatus with hop counts and RSSI |

## Serial radio transport

| Feature | Description |
|---|---|
| FrameParser | Resynchronization after garbage/corrupt frames, bounded buffer, RSSI trailer |
| SerialTransport | pyserial integration with reconnection backoff |
| SimTransport | In-process frame passing for testing |
| Deduplication window | Configurable dedup with optional expiry timeout |
| Frame size validation | Rejects frames not exactly FRAME_SIZE bytes |

## Gateway

| Feature | Description |
|---|---|
| RF frame translation | Decodes radio frames to ROS messages |
| Snapshot deduplication | UUID-based request dedup with stale snapshot rejection |
| Snapshot forwarding | Forwards latest snapshot to command post via link sim |
| Outage recovery | Store-and-forward: delivers all queued snapshots after link restore |
| Coordinate translation | Map frame to gateway-relative ENU to WGS84 GPS |
| Compact mesh snapshot | Efficient topology serialization for link budget |
| Writer return publisher | Publishes Bool on `/living_map/writer_return_request` (TRANSIENT_LOCAL QoS) |
| Return home action handler | Processes `return_home` command; checks robot reachability; publishes return request |

## Long-distance link simulator

| Feature | Description |
|---|---|
| Store-and-forward | Snapshots queued during outages; delivered on restore |
| Seeded packet loss | Reproducible random drops |
| Bandwidth/latency model | Simulated transmission delay and throughput limits |
| Reverse uplink | Mission dispatch uses reverse uplink with latency |
| Link cut/restore | Programmatic or REST API control |

## Command post

| Feature | Description |
|---|---|
| State management | CommandPostState with snapshot/replace |
| Demo controller | Staged FSM: IDLE to FIRE to FIRE_RETURN to RESCUE to RESCUE_RETURN to COMPLETE |
| RobotWatchdog | Telemetry freshness monitoring: LIVE/COMMUNICATION_LOST/UNKNOWN |
| Fleet orchestration | Fire-before-victims priority; rescue not dispatched before firebot confirms return |
| Mission dispatch | UUID request IDs with deduplication |
| Return home action | `return_home` in DemoRequest; validation in demo.py; tick handler transitions EXPLORING to return |
| Emergency stop | Two paths: direct zero `Twist` on each `cmd_vel` before the HTTP answer, streamed while engaged; plus a latched stop over the uplink that the gateway broadcasts on `/robot_estop`, acknowledging which robots heard it; robots cancel Nav2 goals and report E_STOPPED |
| Operations mode | `LIVING_MAP_UI_MODE=operations` hides and refuses simulation controls on the operator page |
| Snapshot viewer | `living_map_command_post.web --snapshot FILE` serves a recorded gateway snapshot (static) |
| Standalone simulation | `tools/standalone.py`: full operator workflow without ROS on the project's own protocol, mesh, gateway, link and command-post code |
| FastAPI web server | create_app() with routes for state, mission, demo, harness, estop |
| WebSocket telemetry | Pushes snapshots at 0.5s interval |
| Scenario API | Validates and serves scenario configuration |
| Bind address helper | `bind_address()` reads LIVING_MAP_COMMAND_POST_HOST/PORT env vars |
| Serve function | `serve()` wraps uvicorn.run for node and standalone use |

## Dashboard frontend

| Feature | Description |
|---|---|
| Canvas map rendering | Live occupancy grid, robot positions, beacon markers, hazard zones |
| WebSocket connection | Auto-reconnect every second |
| Memory cards | Beacon field cards and map tooltips: event type, position, bearing, resolved status |
| Robot tooltips | Hover for state, battery, heartbeat, position |
| Enhanced victim markers | Blue teardrop pin with triage priority badge (P1/P2/P3) |
| Enhanced gas markers | Purple circle with dashed exclusion ring and keepout radius label |
| Enhanced fire markers | Flame icon with inner highlight; turns green when resolved |
| Enhanced checkmark | Contextual color for resolved events |
| Enhanced tooltip | Resolved tags (EXTINGUISHED/ASSISTED/RESOLVED), triage priority |
| Enhanced memory card | Triage badge and EXTINGUISHED badge inline |
| Telemetry bar | Battery voltage estimate (3S Li-ion curve, labelled "est."), RSSI signal bars (0-4) |
| E-STOP button | Toggles engage/release (release is confirmed); red banner names robots that heard it and robots out of reach; floating on phones |
| Mission report | Printable HTML built from received data: measured trail clearance, robot-reported returns, blank verdict |
| View switching | `/` (command post) vs `/harness` (simulation harness); client-side HARNESS detection |
| Placement bar | Click-to-place event positions for victims, gas, fire |
| Fault injection panel | Destroy writer, stuck writer, destroy beacon, cut/restore satellite link |
| Restart panel | Speed (normal/fast/very_fast) and mode (autonomous/guided) selection |
| Return home button | Available when writer is not FAILED/STUCK/HOME; disabled otherwise |

## Events

| Feature | Description |
|---|---|
| Event zone sensing | Configured detection zones in Gazebo world |
| Victim detection | Priority severity (P1/P2/P3) |
| Gas detection | Keepout radius for navigation |
| Fire detection | Timed extinguishing action |
| Blocked path | Recorded as hazard during exploration |

## Simulation

| Feature | Description |
|---|---|
| Gazebo arena world | arena.sdf, generated from config/arena/arena.yaml (the arena at 8:1): rooms, slab, event zones |
| Writer model | X2 chassis with LiDAR, differential drive |
| Executor model | Custom model with LiDAR, skid-steer drive |
| Firebot model | Custom model with extinguishing apparatus |
| RViz config | Pre-configured for LivingMap topics and frames |
| Robot model validation | Tests verify mesh references, wheel actuation, lidar mounts |

## Bringup

| Feature | Description |
|---|---|
| Demo launch | demo.launch.py: Gazebo, all robots, SLAM, Nav2, radio, gateway, link, command post |
| Navigation launch | navigation.launch.py: per-robot Nav2 stacks |
| Clock throttle | C++ node for simulation clock rate control |
| Nav2 guard | Python script ensures Nav2 lifecycle activation |
| Sim guard | Python script retries Gazebo startup on clock failure |
| Config installation | CMakeLists installs config/ into package share |

## Tools

| Tool | Description |
|---|---|
| `headless_demo.py` | Exercises beacon/mesh/gateway/executor information flow without ROS |
| `mock_robot.py` | Mock robot for testing mission dispatch |
| `restart_demo.py` | Script for clean demo restart |
| `test_serial_radio.py` | Serial radio hardware test script |


## Physical prototype (real robots)

| Feature | Description |
|---|---|
| ESP32 serial hub | `serial_hub` reads the robot ESP32 over UART (921600 baud): scans, MPU-6050 gyro, encoders, ultrasonic range, payload sensors, LoRa lines; publishes them as ROS topics |
| Writer scanner | LD06 LiDAR (450 points, 12 m, 10 Hz), for SLAM |
| Executor scanner | 3 VL53L0X time-of-flight sensors 120° apart on a servo, on their own ESP32 (`firmware/scanner_esp32`), which prints one `S` line per servo position; `serial_hub` turns each sweep into a 72-point scan up to 2 m (~1 Hz) for AMCL |
| Base driver | `base_driver` drives the two motors through one L298N (Pi GPIO), turns `cmd_vel` into left/right speeds and publishes odometry |
| Encoder odometry | Optical fork encoders (single channel) counted by the ESP32 hardware counters; quadrature also supported; the Executor fuses the gyro yaw rate |
| Speed control | Per-side PI loop with feed-forward and anti-windup when encoders are fresh; open loop otherwise |
| Ultrasonic front stop | HC-SR04 on each robot (`/<robot>/ultrasonic`): forward speed is slowed below 0.35 m and cut below 0.15 m, independently of Nav2 |
| Event fusion | `event_fusion` turns MQ2 gas, DHT22 heat (fire), victim detections and the scanner into the same `DetectedEvent` messages the simulation uses |
| Victim camera | `victim_camera` runs YOLO person detection on the Writer's Raspberry Pi with the Pi Camera (libcamera/GStreamer; a USB webcam also works), with 3-of-5 frame voting and posture estimation |
| Manual beacon placement | No dispenser: the Writer publishes where each beacon goes on `writer/beacon_drop_result`; a teammate places it and the LoRa WRITE is repeated until the beacon confirms |
| Hardware launch files | `hw_writer`, `hw_executor`, `hw_gateway`, `hw_command_post`: Nav2 and SLAM parameters generated from `config/hardware/platform.yaml` (footprint, speeds, rates) |
| Executor localization | AMCL in the Writer's inherited map |
| Bench tools | `motor_test` (each motor, encoder check), `gps_anchor_tool` (gateway GPS anchor from the NEO-6M on the LoRa dongle) |

## LoRa beacon network (real radio)

| Feature | Description |
|---|---|
| Beacon firmware | ESP32 + Ra-02 (433 MHz): stores memories in flash, advertises, relays each (beacon, sequence) once |
| Gateway dongle | ESP32 + Ra-02 on USB; text line protocol to the gateway computer |
| Radio frame types | ADVERT, WRITE, RESOLVE: 34 bytes on air (type byte + 33-byte frame) |
| LoRa bridge | `lora_bridge` gives the real radio the same ROS topics as the simulated mesh, on the Writer, Executor and gateway |
| Confirmed writes | WRITE and RESOLVE/SUSPECT are resent until the beacon's advertisement confirms them |
| Robot telemetry over LoRa | Robot status travels as ADVERT frames with reserved IDs (0xFF00 and above), relayed by the beacons unchanged |
| Gateway heartbeat | Carries the E-STOP and recall flags to the robots inside the building |
| Store-and-forward uplink | `living_map_uplink`: TCP link between gateway and command post, buffered on both ends during outages |
