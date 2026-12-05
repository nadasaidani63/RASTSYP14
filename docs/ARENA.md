# The demonstration arena

The Phase 2 demonstration runs on a **3 m × 3 m** arena: a collapsed building, a fire room, a
victim room and a home room, linked by open floor. The two real robots drive on it, and its
layout is in **one file**, [`config/arena/arena.yaml`](../config/arena/arena.yaml). The launch
files read that file, so no number needs to be converted or copied by hand.

![Demonstration arena](figures/arena.png)

*Arena coordinates in metres, origin at the bottom-left floor corner. Redraw after any change
with `python3 tools/arena_map.py`.*

| Zone | Where | In the mission |
|---|---|---|
| Home room | bottom left | Both robots start here (left bay); the 5 beacons wait in the right bay. Exits: north door (0.36–0.75 m) and east door |
| Collapsed building | top left, orange walls | Victim **V01** in its east room. Way in: the south door (0.30–0.75 m) |
| Collapsed slab | between the building and the fire room | Blocked path **P01**: closes the building's east door and the fire room's west door |
| Fire room | top right | Fire **F01**. Way in: the south door (2.39–2.82 m) |
| Victim room | bottom right | Victim **V02**. Way in: the north door (2.28–2.68 m) |

The positions come from the arena animation and are good to about ±10 cm. **Measure the
built arena and correct `arena.yaml`** if a wall or a door is somewhere else; then run
`python3 -m pytest tests/test_arena.py`. It checks, among other things, that a robot of the
size in `config/hardware/platform.yaml` can still reach every victim, the fire and the blocked path
through the doors.

## Setting up before a run

1. **Writer** in the home room's left bay, centre at (0.25 m, 0.25 m), facing **north** (towards
   the corridor and the building). Its start pose is the origin of the map, so place it exactly.
2. **Executor** beside it, centre at (0.55 m, 0.25 m), also facing north.
3. **Gateway** (laptop + LoRa dongle) about 25 cm south of the arena edge, behind the Writer. This is
   `map_x: -0.5, map_y: 0.0` in `config/hardware/gps_anchor.yaml`.
4. The 5 beacons, switched on and erased, with the teammate who follows the Writer.
5. Launch as in the [implementation guide, step 8](IMPLEMENTATION_GUIDE.md#step-8-run-a-mission).
   No start arguments are needed any more: the Executor's start pose comes from `arena.yaml`.

## What the software does with the arena

| From `arena.yaml` | Used by | Effect |
|---|---|---|
| `size_m` + `writer_start` | Writer `frontier_explorer`, `entrance_boundary` | The floor becomes a box in the map frame. The Writer never plans or explores outside it, so it stays on the arena even where the arena has no outer wall |
| `entrance_y` | Writer, beacon manager | The entrance line, just behind the robots |
| `executor_start` | `hw_executor.launch.py` | AMCL initial pose and the Executor's home |
| `events` | `event_sensor` (`hw_writer.launch.py arena_events:=true`, the default) | The Writer reports V01, V02, F01 and P01 when it comes within their detection radius |
| everything | `tools/arena_map.py` | The drawing above |

**Why arena events:** no camera is fitted and the demonstration fire is not hot, so the real
sensors cannot see the victims or the fire. The arena's event markers stand in for them. They
are reported exactly like real detections (same message, same beacon memories). The real sensors
stay on: the MQ2 still reports gas, the DHT22 heat and the HC-SR04 blocked paths. To show only
real detections, launch the Writer with `arena_events:=false`. To turn the arena off completely,
set `arena: enabled: false` in `config/hardware/platform.yaml`.

## Settings scaled to the arena

The rooms are about 1 m wide and the doors about 40 cm, against 17 cm for the robot. These values in
`config/hardware/platform.yaml` were reduced from the large simulated mine:

| Setting | Value | Why |
|---|---|---|
| `robot.inflation_radius_m` | 0.15 | Nav2 must plan through 40 cm doors |
| `executor.keepout_scale` | 0.3 | Hazard keep-out: fire 0.54 m (was 1.8 m), so the route to V02 stays open |
| `executor.target_tolerance_m` | 0.35 | Stop 35 cm from a victim |
| `executor.*clearance*`, `home_tolerance_m`, `pass_waypoint_m` | 0.18–0.25 | Room-sized manoeuvres |
| `beacons.navigation_spacing_m` | 1.0 | About one beacon per metre of route (5 beacons) |

The Gazebo simulation and the ROS-free demo keep the Phase 1 mine (30 m × 20 m). Their robot
models are mine-sized and would not fit through the arena doors.
