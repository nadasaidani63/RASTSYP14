# LivingMap

**Spatial memory for emergency robots: TSYP14 challenge, fire / hazardous building scenario**

> If the Writer is lost, the map is not.

Repository: **https://github.com/nadasaidani63/RASTSYP14**

A **Writer** robot explores a collapsed, burning building without GPS. It builds a map, detects events (victims, fire,
gas, blocked paths) and drops radio **beacons** that remember *what happened, where to go and
when the memory was written*. The beacons relay these memories to a **gateway** at the building
entrance, which converts positions to GPS and forwards them to a distant **command post**.
The command post then briefs an **Executor** robot, which continues the mission using the
inherited map and memories, acts on each target and writes the result back into the beacons.

![LivingMap architecture: Writer and Executors inside the building, beacon mesh, gateway and command post](docs/diagrams/architecture.svg)

## Start here

| I want to… | Read |
|---|---|
| **Build and run the physical prototype** | [docs/IMPLEMENTATION_GUIDE.md](docs/IMPLEMENTATION_GUIDE.md): parts, wiring, flashing, setup, bench tests, calibration, mission run, acceptance checklist |
| **Set up the demonstration arena** (3 m × 3 m map, robot start positions) | [docs/ARENA.md](docs/ARENA.md) |
| **Wire the robots** (Pi, ESP32s, sensors, power) | [Wiring at a glance](#wiring-at-a-glance) below, then [implementation guide, step 1](docs/IMPLEMENTATION_GUIDE.md#step-1-wire-the-robots) |
| **Flash the ESP32 boards** (robots, scanner, beacons, gateway dongle) | [firmware/README.md](firmware/README.md): which sketch goes on which board |
| **Run the full simulation** (Gazebo, ROS 2) | [docs/SIMULATION_GUIDE.md](docs/SIMULATION_GUIDE.md) |
| **See the system without ROS** | [Run it without ROS](#without-ros) below |
| **Follow a live demonstration** | [docs/DEMONSTRATION.md](docs/DEMONSTRATION.md) |
| **Understand the design** | [Documentation index](docs/README.md) |
| **Check the evidence** | [Requirements check](docs/REQUIREMENTS_CHECK.md) · [Recorded runs](docs/results/README.md) · [Test report](docs/TEST_REPORT.md) · [Writer validation](docs/writer_validation.md) |
| **Look up an interface or feature** | [System reference](docs/SYSTEM_REFERENCE.md) · [Feature catalogue](docs/FEATURES.md) |
| **See who built what** (8 Phase 2 teams) | [docs/TEAMS.md](docs/TEAMS.md) |

## The prototype at a glance

| Unit | Hardware | Software that runs on it |
|---|---|---|
| **Writer robot** | 2 motors + L298N + 2 optical fork encoders, Raspberry Pi 4 Model B + Pi Camera, ESP32 + LoRa, LD06 LiDAR, HC-SR04 ultrasonic, MQ2 gas, DHT22 temperature/humidity (also detects fire by heat), 2200 mAh battery | SLAM Toolbox, Nav2, frontier exploration, beacon placement, event fusion, YOLO victim detection (Pi Camera) |
| **Executor robot** | Same base (2 motors, L298N, 2 encoders, Raspberry Pi 4 Model B, ESP32 + LoRa, 2200 mAh battery); scanner made of 3 VL53L0X time-of-flight sensors on a servo, driven by its own ESP32; MPU-6050; HC-SR04 | AMCL in the Writer's map, Nav2, mission execution, beacon write-back |
| **5 beacons** | ESP32 + LoRa + small battery, on perforated boards | Store memories, advertise and relay them (mesh) |
| **Gateway** | Laptop + LoRa USB dongle (ESP32 + LoRa) with the GY-NEO6MV2 GPS | Receives memories, map → GPS conversion, store-and-forward uplink |
| **Command post** | Ubuntu laptop | Mission dispatch, live dashboard, E-STOP and recall |

Victims are detected on the Writer's Raspberry Pi: the Pi Camera feeds a YOLO person detector
(`victim_camera`). Beacons are placed by hand where the Writer asks, since there is no dispenser.

The decision-making software is the same in simulation and on the robots. Only the layer that
touches the world changes (Gazebo ↔ motor/sensor drivers, simulated radio ↔ real LoRa). The
table at the top of the [implementation guide](docs/IMPLEMENTATION_GUIDE.md) lists each swap.

### Wiring at a glance

```
                                   ┌──────── Raspberry Pi 4 ────────┐
 scanner ESP32 (Executor only)     │ GPIO4/17/27 ─► L298N ENA/IN1/IN2 ─► left motor
 3 x VL53L0X + servo               │ GPIO24/22/23 ─► L298N ENB/IN3/IN4 ─► right motor
   IO17 TX2 ──► IO16 RX2           │                                │
                robot ESP32 TX0 ──►│ GPIO15 RXD (pin 10)            │
                robot ESP32 RX0 ◄──│ GPIO14 TXD (pin 8)   921600 baud
                GND ───────────────│ GND (pin 6)                    │
                                   └────────────────────────────────┘
```

| Board | Pins |
|---|---|
| **Robot ESP32** (both robots) | LoRa Ra-02: NSS 5, SCK 18, MISO 19, MOSI 23, RST 14, DIO0 26 · encoders: left 32, right 36 · HC-SR04: TRIG 2, ECHO 35 (through a divider) |
| Robot ESP32, Writer only | LD06: TX → 16, PWM → 17 · MQ2: AO → 34, DO → 27 (through dividers) · DHT22 → 4 |
| Robot ESP32, Executor only | MPU-6050: SDA 21, SCL 22 · scanner link: RX2 16 ← scanner ESP32 IO17 |
| **Scanner ESP32** (Executor) | 3 × VL53L0X: SDA 21, SCL 22, XSHUT 25 / 33 / 15 · servo signal 13 (own 5 V supply) · link TX2 17 |
| **Beacons, gateway dongle** | Ra-02 on the same pins as the robot ESP32 · dongle GPS: TX → 16, RX → 17 |

All grounds are shared; the Ra-02 and every sensor output to an ESP32 stay at 3.3 V.
Full tables, power and checks: [implementation guide, steps 1–3](docs/IMPLEMENTATION_GUIDE.md#step-1-wire-the-robots).

Wiring diagrams of the Executor (labels in French):

| Diagram | Shows |
|---|---|
| [1 · Scanner ESP32](docs/figures/wiring/1_esp32_scanner.png) | 3 × VL53L0X, servo, link to the robot ESP32 |
| [2 · Robot ESP32 + Raspberry Pi 4 + L298N](docs/figures/wiring/2_esp32_robot_raspberry.png) | LoRa, MPU-6050, encoders, HC-SR04, UART to the Pi, motors |
| [3 · Power](docs/figures/wiring/3_power.png) | 3S battery, two 5 V buck converters, servo supply |
| [4 · Raspberry Pi 4 header](docs/figures/wiring/4_raspberry_pi_header.png) | The pins used on the 40-pin connector |

| Board | Flash this sketch |
|---|---|
| Writer ESP32 | `firmware/robot_esp32/` with `ROBOT_IS_WRITER 1` |
| Executor ESP32 | `firmware/robot_esp32/` with `ROBOT_IS_WRITER 0` |
| Executor scanner ESP32 | `firmware/scanner_esp32/` |
| Beacons ×5 | `firmware/lora_network/ready_to_upload/beacon/` |
| Gateway dongle | `firmware/lora_network/ready_to_upload/dongle/` |

### Demonstration arena

The prototype runs in a 3 m × 3 m arena: a collapsed building (maze), a fire room, a victim
room and a home room, linked by closed corridors. Writer and Executor start side by side in the
home room, with the 5 beacons ready to be placed. The arena holds two victims (V01, V02),
one fire (F01) and a blocked path under a collapsed slab (P01); the blue line is the Writer's
route. Its whole layout is one file, [`config/arena/arena.yaml`](config/arena/arena.yaml), used by
the real robots, Gazebo, the ROS-free simulator and the dashboard ([details](docs/ARENA.md)).

![Demonstration arena, 3 m by 3 m: Writer and Executor in the home room, victims V01 and V02, fire F01, blocked path P01 and the Writer route](docs/figures/arena.png)

## Mission workflow

![Six numbered steps: explore, record, relay, translate, brief and resolve; results return to the same beacons](docs/diagrams/data_flow.svg)

1. **Explore.** The Writer maps the arena with LiDAR SLAM along its route through the building.
2. **Record.** On an event, it drops a beacon at a safe standoff and writes a 33-byte memory
   into it (event type, position, bearing and range to the event, severity, time). The beacon
   confirms the write.
3. **Relay.** Beacons advertise their memories and forward each other's, hop by hop, to the
   gateway at the entrance.
4. **Translate.** The gateway converts map coordinates to GPS and forwards the memories, robot
   telemetry and the Writer's map to the command post (buffered during link outages).
5. **Brief.** Whether the Writer returns, gets stuck or is destroyed, the memories survive in the
   beacons. The command post briefs the Executor with the map and the memories, fire first and
   then victims by severity, confidence and freshness.
6. **Resolve.** The Executor localizes in the inherited map, follows the beacon route around
   known hazards, acts on each target and writes `RESOLVED` (or `SUSPECT`, if its LiDAR
   contradicts a "blocked path" memory) back into the beacon, so later readers know.

Throughout the mission the dashboard shows the map, robots, memories and results live. E-STOP and
recall reach the robots through the gateway heartbeat.

## Why this design

- **Memory belongs to the environment.** Beacon records persist independently of the Writer.
- **A beacon describes an event from a safe standoff.** Its position marks a place already reached;
  its bearing and range locate the event.
- **The communication boundary is explicit.** Inside the building, everything travels over the beacon
  radio mesh; there is no direct robot–command-post link.
- **Decisions stay with the right component.** The command post chooses the robot and ordered
  targets. Each Executor plans its own route through inherited beacons and avoids known hazards.
- **Results become shared knowledge.** A confirmed `RESOLVED` write-back tells later readers that
  a fire was extinguished or a victim assisted.

## What a beacon remembers

Each **33-byte beacon frame** stores the event's identity, timestamp, position, guidance and
status, plus chain references, a time-to-live and a CRC integrity check.

![The 33-byte beacon frame: identity, time, position, guidance, event, chain, TTL and CRC fields](docs/diagrams/beacon_frame.png)

[Vector diagram](docs/diagrams/beacon_frame.svg) · [Field definitions and encoding](docs/beacon_protocol.md)

## Evidence

These are **individual recorded runs of the full demonstration on the arena** (standalone
simulator: the real command post, gateway, beacon protocol and radio mesh; grid robot motion).
The Writer drives the arena video route through the four elements (home, maze, fire room, end room)
along their corridors; the middle of the arena is closed off (guided, the default).
In each one the Writer recorded both victims, the fire and the blocked path, the fire was put
out, both victims were assisted, and every robot finished back at the entrance.

![Time to objectives complete on the arena: destroyed Writer 159 s, stuck Writer 159 s, returned Writer 202 s](docs/diagrams/results.svg)

| Writer outcome | Fire resolved | Victims resolved | Objectives complete | Fleet home | Evidence |
|---|---:|---:|---:|---:|---|
| Destroyed | 1 / 1 | 2 / 2 | 159 s | 198 s | [Log](docs/results/arena_destroyed.log) · [snapshot](docs/results/arena_destroyed_state.json) |
| Stuck; radio remains active | 1 / 1 | 2 / 2 | 159 s | 198 s | [Log](docs/results/arena_stuck.log) · [snapshot](docs/results/arena_stuck_state.json) |
| Returns home | 1 / 1 | 2 / 2 | 202 s | 241 s | [Log](docs/results/arena_return.log) · [snapshot](docs/results/arena_return_state.json) |

Simulated seconds, single runs, not averages ([how they were recorded](docs/results/README.md)).
The return run on the arena, north up like the arena video:

![Return run on the arena: walls, beacons, resolved victims and fire, and each robot's retained route](docs/diagrams/mission_maps.svg)

**Automated tests:** 516 pass and 11 are skipped when ROS is absent. They cover:

- **Protocol and memory:** encoding, aging, placement and persistence.
- **Radio and links:** the RF mesh, the LoRa link and the uplink.
- **Position and decisions:** GPS conversion and policies.
- **Hardware drivers:** track mixing, encoder odometry, the speed loop, LiDAR and IMU parsing.
- **End-to-end missions:** every Writer outcome, E-STOP, link outage and beacon loss, run through
  the real command post against the standalone simulator.

See the [test report](docs/TEST_REPORT.md).

## Run it

### Physical prototype

Follow [docs/IMPLEMENTATION_GUIDE.md](docs/IMPLEMENTATION_GUIDE.md) step by step. In short:

```bash
# command post        → ros2 launch living_map_bringup hw_command_post.launch.py
# gateway             → ros2 launch living_map_bringup hw_gateway.launch.py command_post_host:=<laptop IP>
# Writer              → ros2 launch living_map_bringup hw_writer.launch.py
# Executor            → ros2 launch living_map_bringup hw_executor.launch.py
```

### Simulation

Use Ubuntu 24.04, ROS 2 Jazzy and Gazebo Harmonic with a working OpenGL desktop. The suggested
machine has 8 CPU cores and 16 GB of RAM. Installation details are in
[docs/SIMULATION_GUIDE.md](docs/SIMULATION_GUIDE.md).

Gazebo runs the same arena, built at 8:1 (24 m × 24 m) because the simulated robots are bigger
than the real ones (`src/living_map_sim/worlds/arena.sdf`, generated from `arena.yaml` by
`python3 tools/arena_world.py`).

```bash
./scripts/bootstrap.sh     # install dependencies once
./scripts/build.sh
./scripts/test.sh
./scripts/run_demo.sh
```

Open **http://localhost:8081**, choose **Destroyed**, **Stuck** or **Returns** and click
**Run full demo**. The **http://localhost:8081/harness** page places events and injects faults.

### Without ROS

```bash
python3 -m pip install -r requirements-dev.txt
./scripts/run_standalone.sh        # http://127.0.0.1:8081
```

This runs the same dashboard and command post, driven by a lightweight grid simulator. The
simulator uses the project's own beacon protocol, placement policy, radio mesh and gateway models.
It has no physics, SLAM or Nav2, so use it to explore the operator workflow, not navigation.

## Where each challenge requirement is answered

| Challenge requirement | Implementation | Documentation |
|---|---|---|
| Writer autonomy in a GPS-denied environment | LiDAR SLAM, frontier exploration, Nav2, stuck detection, battery-aware return | [Architecture](docs/architecture.md) |
| Beacon placement | Event-standoff, entrance, junction, relay and spacing policies; beacon placed by hand where the Writer asks, with radio-confirmed write | [Beacon design](docs/beacon_protocol.md#2-deciding-what-to-record-and-where) · [Wiring](docs/IMPLEMENTATION_GUIDE.md) |
| Compact messages, RF broadcast and aging | 33-byte CRC-protected frame, LoRa mesh relay, per-event TTL | [Protocol](docs/beacon_protocol.md) |
| Robot coordinates → real-world GPS | Map → gateway-relative ENU → WGS84, with compass bearings and a GPS-anchored gateway | [Coordinate frames](docs/coordinate_frames.md) |
| Outside Network Area; no direct robot–command-post link | Gateway reception, translation, store-and-forward uplink, entrance briefing | [Data flow](docs/data_flow.md) |
| Executor briefing and inherited navigation | Map and memory seed, AMCL in the Writer's map, beacon graph, hazard keep-out, write-back | [Architecture](docs/architecture.md#how-the-executors-move-and-act) |
| Live map at the command post | Occupancy map, memories, routes, robot telemetry, mission status, E-STOP | [Screenshots](docs/screenshots/README.md) |
| Failure cases | Detection, response, evidence and residual limits | [Failure analysis](docs/failure_analysis.md) |
| Physical prototype (two robots, radio, gateway) | Drivers, firmware, launch files and the step-by-step build | [Implementation guide](docs/IMPLEMENTATION_GUIDE.md) |

## Scope and limits

- **Simulation vs. prototype.** In simulation, events come from configured zones; assistance and
  extinguishing are timed actions. The radio, the long-distance link and the batteries are
  explicit models. On the prototype, real sensors and LoRa radios replace them. Their
  performance must be measured with the [acceptance checklist](docs/IMPLEMENTATION_GUIDE.md).
- **Not implemented.** There is one gateway, and there is no gas neutralization.
- **Completion.** `MISSION_COMPLETE` means the robot finished processing its targets. It can
  include skipped targets or an unconfirmed write-back, and it comes before the end of the return
  journey. Judge success from the target results, the `RESOLVED` memories and the return details
  together; see
  [failure analysis](docs/failure_analysis.md#interpreting-completion).

All limits are listed in [docs/LIMITATIONS.md](docs/LIMITATIONS.md).

## Repository map

| Path | Purpose |
|---|---|
| `src/living_map_writer`, `src/living_map_events` | Exploration supervisor, event sensing and Writer autonomy |
| `src/living_map_beacons`, `src/living_map_radio` | Beacon protocol, placement, aging and the RF mesh model |
| `src/living_map_gateway`, `src/living_map_link_sim` | Outside Network Area and long-distance link model |
| `src/living_map_executor` | Mission inheritance, beacon routes, hazard policy, actions and write-back |
| `src/living_map_command_post`, `src/living_map_dashboard` | Dispatch, simulation harness and browser interface |
| `src/living_map_hardware` | Real-robot drivers: ESP32 serial hub, track motor driver with encoder odometry, event fusion, camera victim detection, bench tools |
| `src/living_map_lora` | Bridge between ROS and the LoRa beacon network |
| `src/living_map_uplink` | Gateway ↔ command post TCP link with store and forward |
| `src/living_map_interfaces` | ROS messages and services |
| `src/living_map_sim`, `src/living_map_bringup` | Robot models, arena world, simulation and hardware launch files |
| `src/living_map_standalone` | ROS-free simulator behind `tools/standalone.py` |
| `firmware/` | [What to flash on each board](firmware/README.md) |
| `firmware/robot_esp32` | Robot ESP32: LD06 LiDAR (Writer) or relay of the ToF scanner (Executor), IMU, encoders, ultrasonic, gas and heat sensors, LoRa |
| `firmware/scanner_esp32` | Executor ToF scanner on its own ESP32: 3 VL53L0X on a servo |
| `firmware/lora_network` | Beacon and gateway dongle firmware, shared radio configuration |
| `config/` | Simulation parameters; `config/hardware/` for the prototype; `config/arena/` for the demonstration arena |
| `tests/`, `tools/`, `scripts/` | Automated test suite, standalone and arena tools, setup and run commands |
| `docker/` | ROS 2 Jazzy in Docker, for robots running Raspberry Pi OS |
| `patches/`, `tests/native/` | Opt-in SLAM Toolbox grid-extent fix and native C++ checks ([Writer validation](docs/writer_validation.md)) |
| `docs/` | Implementation and simulation guides, technical documents, team map, figures and recorded evidence |
