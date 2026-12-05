# Limitations and Known Issues

> Honest assessment of what the LivingMap system does and does not do,
> in simulation and on the physical prototype.

## Simulation and prototype

The project runs in two forms that share the same decision-making code:

- **Simulation:** the complete three-robot mission (Writer, fire robot, rescue robot) in Gazebo
  Harmonic with ROS 2 Jazzy, on the demonstration arena at 8:1. The recorded runs in `docs/results/`
  come from the standalone simulator (same mission code, grid motion); Gazebo runs are made on a ROS machine.
- **Physical prototype:** two robots (Writer and Executor), five LoRa beacons, a gateway
  and a command post, built with the [implementation guide](IMPLEMENTATION_GUIDE.md). Its drivers,
  firmware and launch files are unit-tested and compiled. Its real-world performance is measured
  with the guide's acceptance checklist (step 9), on the competition site.

The prototype has a single Executor (`executor`, the rescue robot). The simulation's separate
fire robot is not built, and the prototype carries no extinguisher.

### Odometry

The simulation uses Gazebo's ground-truth odometry and does not model drift. On the prototype the
wheels slip, and the single-channel encoders take the direction from the command. `base_driver`
uses the encoder speed (plus the gyro yaw rate on the Executor, which carries the MPU-6050), and
SLAM (Writer) or AMCL (Executor) corrects the drift. The Executor's ToF scanner sees only about
2 m, about once per second, so AMCL needs walls within that range. The encoder scale must be calibrated on the
real floor (implementation guide, step 6).

### Event sensing uses configured zones

In simulation, events (victims, gas, fire) are detected using configured Gazebo zones:
the `living_map_events` node publishes `DetectedEvent` messages when a robot enters a zone.
On the prototype, `event_fusion` builds the same messages from the MQ2 gas sensor, the DHT22
temperature (fire by heat: only near the source, and slowly) and the LiDAR. Victims are detected
with YOLO on the Writer's Pi Camera, about 2 images per second on a Pi 4. The thresholds, and the victim
distance estimated from the camera box, are approximations to calibrate on site. Beacons are
placed by hand where the Writer asks (no dispenser).

### Timed actions

Fire extinguishing and victim assistance are **timed actions** at a standoff
position. There is no physical interaction with the Gazebo world (no water
spray, no victim extraction animation). The action completes after a configured
duration and writes `RESOLVED` to the beacon.

## Communication model

### Single gateway

There is exactly one gateway at the building entrance. The architecture supports
multiple gateways in principle, but only one is implemented and tested.

### RF model (simulation)

In simulation, the radio mesh uses a piecewise RF curve with wall attenuation. This is a
reasonable model but does not capture multipath fading, interference, antenna
radiation patterns, or real radio hardware behaviour. RSSI values are modelled,
not measured. On the prototype the real LoRa radios replace this model.

### Long-distance link

In simulation, the satellite/microwave link between gateway and command post uses a
store-and-forward model with configurable latency, bandwidth and seeded packet
loss. It does not model real satellite communication characteristics. On the prototype the
link is a TCP connection (`living_map_uplink`) with the same store-and-forward behaviour.

### LoRa capacity

On the prototype, everything inside the arena shares one 433 MHz LoRa channel (SF7): memories,
writes, write-backs, robot telemetry (every 5 s) and the gateway heartbeat. That suits five
beacons and two robots in a demonstration arena. A large building with many beacons would need a
longer advertising period or several channels.

## Fleet limitations

### No gas neutralization

The fleet has no gas neutralization robot. Gas hazards remain active throughout
the mission and are avoided by navigation. The `MISSION_COMPLETE` state can be
reached without gas resolution.

### `MISSION_COMPLETE` interpretation

`MISSION_COMPLETE` currently means the robot finished processing its targets.
It can include skipped targets or an unconfirmed beacon update, and it precedes
the end of the return journey. Success should be assessed from individual target
results, `RESOLVED` memories and return details together. See
[failure analysis](failure_analysis.md#interpreting-completion).

### Limited sensor-based contradiction

The Executor marks a recorded blockage SUSPECT when its LiDAR sees the path clear
([beacon design](beacon_protocol.md#6-message-aging)). Other memories cannot be contradicted
by sensing: a victim who is no longer present, or a fire that went out on its own, stays
trusted until it expires. A fire extinguished by a robot is handled by the `RESOLVED` flag.

### Rescue robot single-target

The rescue robot processes victims in priority order but does not batch-assist
multiple victims in a single sortie. Each victim requires a separate brief and
return cycle (though the fleet state machine handles this).

## Dashboard limitations

### E-STOP: two paths, each with limits

The E-STOP sends zero velocity directly on each robot's `cmd_vel` (fast path)
and a latched stop over the satellite link to the gateway, which broadcasts
`/robot_estop` on the inside radio. Robots that hear the broadcast cancel their
Nav2 goals, hold zero velocity and report `E_STOPPED`. Consequences:

- The **fast path does not cancel goals**. A robot that never hears
  `/robot_estop` is held only while the zero-velocity stream lasts (20 Hz while
  engaged, competing with its Nav2 controller), and can resume its previous
  goal on release. The banner and the release confirmation name such robots.
- Physically the fast path is the entrance Wi-Fi: it only reaches robots in its
  coverage. In simulation it reaches all. Deeper in the building the stop travels in
  the gateway heartbeat over LoRa and arrives within 5 s.
- A robot **out of radio reach does not hear the latched stop**.
- During a **satellite-link outage** the latched stop is queued and retried every
  3 s (same request ID). After ten unacknowledged attempts the dashboard warns
  that robots may still be moving.
- It is a **mission-level stop**, not a certified safety function: there is no
  hardware interlock, and the simulated robots rely on software to stop.
- After release, a halted Executor stays where it is with `MISSION_FAILED`.
  The gateway only briefs robots at the entrance, so a robot halted deep in the
  building cannot currently be recalled from the dashboard; restart the run.
- The 50 ms target of the fast path has not been measured on ROS; the
  command-post logic, gateway decision and standalone simulator are tested.
  The acceptance checklist measures the stop time on the prototype.

### Mission report requires browser print support

The mission report opens in a new browser window and uses `window.print()`
for PDF export. Popup blockers may prevent the new window from opening; the
code falls back to an in-page modal, but print-to-PDF may not work in that mode.

### Telemetry is modelled, not measured

The telemetry bar's battery voltage estimation uses a discharge curve
interpolation from the `battery_percent` field (a 3S Li-ion pack curve). This is a modelled voltage, not
a measured cell voltage. The RSSI bars reflect the mesh simulation's RSSI
values, not real radio signal strength. On the prototype the RSSI comes from the
LoRa radios, but the battery level is still estimated.

### No historical replay

The dashboard shows the current state in real time. It does not support
replaying past mission states or scrubbing through a timeline. Recorded
snapshots exist in `docs/results/` but are not viewable in the dashboard.

## Build and deployment

### Ubuntu 24.04 only

The project is tested on Ubuntu 24.04 LTS with ROS 2 Jazzy and Gazebo Harmonic.
Other Linux distributions, macOS, or Windows are not supported for the full
simulation. The headless demo (`tools/headless_demo.py`) and the test suite
can run on any platform with Python 3.10+.

### GPU required for Gazebo

Gazebo uses GPU-based LiDAR rendering. A desktop session with working OpenGL
is required. Virtual machines need 3D acceleration enabled. Headless servers
cannot run the full simulation.

### Resource requirements

The full three-robot simulation benefits from 8+ CPU cores and 16 GB RAM.
On lower-spec machines, RViz can be disabled (`LIVING_MAP_RVIZ=false`) to
reduce load.

### CI

`.github/workflows/ros-ci.yml` builds the ROS 2 packages and runs the central
pytest suite on GitHub Actions (Ubuntu 24.04, Jazzy). The pure-Python suite is
run locally ([test report](TEST_REPORT.md)).

## Standalone simulation

`tools/standalone.py` runs the whole command post without ROS. It uses the
project's real beacon protocol, placement policy, radio mesh, gateway
translation, link model, command-post controller and dashboard, but robot
motion is a grid simulation: ideal localisation, no physics, no SLAM drift, no
Nav2 recovery behaviour, a LiDAR-like ray cast instead of a laser model, and a
simplified Executor planner (shortest grid path on the inherited map with
keep-out discs, rather than the beacon-graph route of the ROS Executor). It is a
way to exercise and demonstrate the information path and operator workflow, not
evidence about navigation.

## Future work

### Multi-gateway support

The architecture could be extended to support multiple gateways for redundant
communication paths. The protocol and gateway design are amenable to this, but
it is not implemented.

### Gas neutralization

Adding a gas neutralization robot would complete the fleet. The fleet state
machine and beacon protocol support the concept (gas is an event type with
resolve capability), but no robot is implemented.

### Wider sensor-based contradiction

The SUSPECT write-back exists; extending it beyond blocked paths (no flame where
a fire was recorded, no person where a victim was recorded) needs only new
checks on the robot side, not a protocol change.

### Recall of halted Executors

A "return to entrance" command for Executors (relayed over the mesh like the
Writer's recall) would let an operator recover a robot halted deep in the building
after an E-STOP without restarting the run.
