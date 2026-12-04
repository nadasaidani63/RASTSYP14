# Phase 2 teams: who built what, and where it lives

Phase 2 split the physical prototype between 8 teams. Each team worked in its own
repository; this repository is the **integrated version** that runs on the robots. The table
shows where each team's work ended up, so a reviewer can trace any part of the system back
to the team that owns it.

| # | Team | Job | Where it lives in this repository | Team repository |
|---|---|---|---|---|
| 1 | Robot base | Both robot bodies: motors, encoders, LiDAR / ToF scanner, IMU, battery, E-STOP | `firmware/robot_esp32/`, `src/living_map_hardware/` (`base_driver`, `serial_hub`, `ld06`, `tof_scan`), `config/hardware/` | (worked in this repository) |
| 2 | Radio and protocol (LoRa) | LoRa link, 33-byte frame + CRC32, flooding relay, range tests, USB dongle | `firmware/lora_network/` (`lib/`, `firmware/dongle/`, `test_vectors/`, `docs/`), `src/living_map_lora/` | [motaz8805-netizen/LoRa1](https://github.com/motaz8805-netizen/LoRa1) |
| 3 | Beacon | 5 battery beacons: store, advertise, relay, accept write-back | `firmware/lora_network/firmware/beacon/` | [motaz8805-netizen/LoRa1](https://github.com/motaz8805-netizen/LoRa1) |
| 4 | Writer autonomy | Frontier exploration, HOME / STUCK / DESTROYED endings, battery turn-back, beacon policy | `src/living_map_writer/`, `src/living_map_beacons/`, `config/nav2/writer.yaml`, `config/slam/` | [iyedmadhkour/tsyp_RAS_ph1, branch `feature/team4-writer-dependencies-and-footprint-boundary`](https://github.com/iyedmadhkour/tsyp_RAS_ph1/tree/feature/team4-writer-dependencies-and-footprint-boundary) |
| 5 | Writer payload | Gas and fire (heat) sensing, event messages | `firmware/robot_esp32/` (MQ2, DHT22), `src/living_map_hardware/` (`event_fusion`, `events`, optional `victim_camera`) | [hibat-allah-hosni/rescue-rover-sensors-flame-gas-victim-detection](https://github.com/hibat-allah-hosni/rescue-rover-sensors-flame-gas-victim-detection) |
| 6 | Gateway | CRC and duplicate checks, GPS conversion, atomic storage, store-and-forward uplink | `src/living_map_gateway/`, `src/living_map_uplink/`, `config/hardware/gateway.yaml`, `config/hardware/gps_anchor.yaml` | [nadabchir772-code/GATEWAY_team6](https://github.com/nadabchir772-code/GATEWAY_team6) |
| 7 | Executor autonomy | Briefing, beacon graph, hazard keep-out, SUSPECT check, write-back | `src/living_map_executor/`, `config/nav2/executor.yaml` | [wassim-tk/executer](https://github.com/wassim-tk/executer) |
| 8 | Command post | Dashboard, WHO/WHAT mission decisions, E-STOP, mission report | `src/living_map_command_post/`, `src/living_map_dashboard/` | [BacemGarrouch/LivingMapCommandras-](https://github.com/BacemGarrouch/LivingMapCommandras-) |

Phase 1 (simulation, report): [ieee01/tsyp_RAS_ph1](https://github.com/ieee01/tsyp_RAS_ph1).

## What was adapted during integration

The team repositories were written before the final parts list was fixed. Integration kept
every behavior and adapted the hardware layer to the parts actually fitted (see
[implementation guide, step 0](IMPLEMENTATION_GUIDE.md)):

- **Robot base:** Raspberry Pi 4 Model B, 2 motors on 1 L298N, single-channel optical
  encoders, HC-SR04 front stop. The Writer has the LD06 LiDAR; the Executor has a ToF
  scanner (3 × VL53L0X on a servo) and the MPU-6050.
- **Writer payload:** MQ2 gas and DHT22 heat (fire) are read by the robot ESP32. No IR flame
  sensor, no camera and no dispenser are fitted: beacons are placed by hand where the Writer
  asks, and victim detection runs only if a camera is added.
- **Gateway:** Team 6's storage, duplicate and acknowledged-retry logic runs as ROS nodes
  (`living_map_gateway`, `living_map_uplink`); the GPS receiver is on the LoRa dongle.
- **Executor:** the team's micro-ROS motor sketch (BNO055, quadrature encoders) is replaced by
  the shared robot ESP32 firmware; its planning code is kept, with E-STOP and status added.
- **Fire robot:** Phase 2 builds no fire robot. `firebot` remains only in the simulation.
