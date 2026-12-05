# Documentation guide

LivingMap answers the TSYP14 **fire / hazardous building** scenario, on a 3 m × 3 m demonstration arena. It works both as a full ROS 2
simulation and as a physical prototype with two robots, LoRa beacons, a gateway and a
command post. These documents follow a piece of information from the moment it is created
underground to the moment the next robot uses it.

## Building and running

| Document | Purpose |
|---|---|
| [Implementation guide](IMPLEMENTATION_GUIDE.md) | **Prototype, step by step:** parts, wiring, flashing, computer setup, bench tests, calibration, site configuration, mission run, acceptance checklist, troubleshooting |
| [Simulation guide](SIMULATION_GUIDE.md) | Install, build and run the Gazebo simulation and its dashboard |
| [Demonstration arena](ARENA.md) | The 3 m × 3 m arena the robots drive on: layout, start positions, event markers, scaled settings |
| [Firmware: what to flash](../firmware/README.md) | Which sketch goes on each ESP32 board, libraries, how to change the radio code |
| [Demonstration procedure](DEMONSTRATION.md) | Step-by-step demonstration: full simulation, headless check, ROS-free simulator |

## Who built what

| Document | Purpose |
|---|---|
| [Phase 2 teams](TEAMS.md) | The 8 teams, where each one's work lives in this repository, and what was adapted during integration |

## How it works

| Document | Purpose |
|---|---|
| [Architecture](architecture.md) | Components, Writer autonomy, Executor navigation and actions |
| [Beacon design](beacon_protocol.md) | The 33-byte frame, placement policy, aging, write-back |
| [Coordinate frames](coordinate_frames.md) | Map → gateway-relative ENU → GPS |
| [Data flow](data_flow.md) | What travels where: radio mesh, gateway, uplink, briefing |
| [LoRa network firmware](../firmware/lora_network/README.md) | Beacon and gateway dongle firmware, radio frame types |
| [System reference](SYSTEM_REFERENCE.md) | Packages, ROS interfaces, fleet state machine, E-STOP flow, configuration files, design decisions |
| [Feature catalogue](FEATURES.md) | Every feature, grouped by subsystem, including the prototype drivers and the LoRa network |

## What has been shown, and what has not

| Document | Purpose |
|---|---|
| [Recorded evidence](results/README.md) | Simulation logs and gateway snapshots, with the limits of each recording |
| [Test report](TEST_REPORT.md) | The automated test suite: what it covers and what it does not |
| [Writer validation](writer_validation.md) | Writer reliability, navigation and mapping changes, how each is checked, and their limits |
| [Requirements check](REQUIREMENTS_CHECK.md) | Each command-and-control requirement, where it is implemented, status |
| [Failure analysis](failure_analysis.md) | Failure cases: detection, response, residual risk |
| [Limitations](LIMITATIONS.md) | Scope boundaries and known limits |
| [Screenshots](screenshots/README.md) | Command post dashboard and simulation harness |

## Suggested reading order

1. The [project overview](../README.md): workflow and architecture.
2. The [implementation guide](IMPLEMENTATION_GUIDE.md): how the prototype is built and run.
3. [Architecture](architecture.md) and [beacon design](beacon_protocol.md): the core ideas.
4. The [requirements check](REQUIREMENTS_CHECK.md), [test report](TEST_REPORT.md), [Writer validation](writer_validation.md) and [recorded evidence](results/README.md): what has been verified.
5. [Failure analysis](failure_analysis.md) and [limitations](LIMITATIONS.md): scope boundaries.

## Reading the visuals

The SVG diagrams all use the same palette:

| Color / role | Meaning |
|---|---|
| Blue | Writer, exploration and map coordinates |
| Teal | Beacon memory, RF relays and the gateway |
| Orange | Rescue Executor and victim assistance |
| Red | Fire response or an active hazard |
| Gray | Occupancy geometry, context or hardware |

Labels and shapes accompany the colors. Three figures need a word of explanation:

- The [mission figure](diagrams/mission_maps.svg) draws the arena walls, beacons, resolved events
  and retained trails from the recorded return run.
- The [radio chart](diagrams/radio_model.svg) shows a model curve.
- The [results chart](diagrams/results.svg) shows individual logged runs, not averages.

## Evidence conventions

- **Recorded run:** the scenario has a log and a gateway snapshot in `results/` (arena, standalone simulator).
- **Automated check:** the central `tests/` suite checks the behavior.
- **Prototype check:** the [acceptance checklist](IMPLEMENTATION_GUIDE.md) verifies the behavior on
  the real robots.

Objective completion, confirmed beacon write-back and completed return journeys are separate
outcomes. [Failure analysis](failure_analysis.md#interpreting-completion) explains how to read each
one.

## Figure sources

All figures are plain, editable SVG files in `diagrams/`. A PNG copy of the
[beacon frame](diagrams/beacon_frame.png) is also included, for display in the README.
