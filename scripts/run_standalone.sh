#!/usr/bin/env bash
# LivingMap in the browser without ROS 2, Gazebo or Nav2.
# Usage: ./scripts/run_standalone.sh [--port 8081] [--speed fast] [--time-scale 3] [--navigation guided|autonomous]
set -euo pipefail
cd "$(dirname "$0")/.."
python3 -c "import fastapi, uvicorn, yaml" 2>/dev/null || {
  echo "Missing Python packages. Run: python3 -m pip install -r requirements-dev.txt"; exit 2; }
exec python3 tools/standalone.py "$@"
