#!/usr/bin/env python3
"""Run LivingMap in the browser without ROS 2, Gazebo or Nav2.

    python3 tools/standalone.py [--port 8081] [--speed fast] [--time-scale 2]

Needs only the Python packages in requirements-dev.txt. The command post,
gateway logic, beacon protocol, radio mesh and satellite-link models are the
project's real code; robot motion is a simplified grid simulation.
"""
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
for package in ("living_map_beacons", "living_map_radio", "living_map_gateway", "living_map_executor",
                "living_map_writer", "living_map_link_sim", "living_map_command_post", "living_map_standalone"):
    sys.path.insert(0, str(ROOT / "src" / package))

from living_map_standalone.server import main  # noqa: E402

if __name__ == "__main__":
    main()
