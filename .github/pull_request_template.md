## What and why

<!-- One or two sentences. Name the requirement or document section it serves, if any. -->

## Area

- [ ] Radio, protocol, gateway (`living_map_gateway`, `living_map_beacons`, `living_map_lora`, `firmware/lora_network`)
- [ ] Dispatch and command post (`living_map_command_post`, `living_map_uplink`)
- [ ] Coordinates, map, keep-outs (`coordinate.py`, `map_codec.py`, `policy.py`, `config/gps_anchor.yaml`)
- [ ] Dashboard (`living_map_dashboard`, `web.py`)
- [ ] Robots: Writer, Executor, drivers, firmware (`living_map_writer`, `living_map_executor`, `living_map_hardware`, `firmware/robot_esp32`)
- [ ] Interfaces changed (topics, messages)? Then update `docs/SYSTEM_REFERENCE.md`

## How it was checked

- [ ] `python -m pytest -q`
- [ ] `./scripts/run_standalone.sh` and tried in the browser
- [ ] Run under ROS 2 / Gazebo (say what you ran)
- [ ] Run on the robots (say which steps of `docs/IMPLEMENTATION_GUIDE.md`)
