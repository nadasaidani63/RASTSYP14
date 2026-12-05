#!/usr/bin/env bash
# Start the ROS 2 Jazzy container on a robot Raspberry Pi running Raspberry Pi OS.
#   ~/RASTSYP14/docker/run_robot.sh            # shell with the workspace built and sourced
#   ~/RASTSYP14/docker/run_robot.sh writer     # straight into the Writer launch (camera off)
#   ~/RASTSYP14/docker/run_robot.sh executor   # straight into the Executor launch
# Host network (ROS 2 discovery with the laptops), the serial port and the GPIO chips
# (motors) pass through. The repository is mounted, so a git pull on the Pi is enough.
set -euo pipefail
REPO="$(cd "$(dirname "$0")/.." && pwd)"
IMAGE=livingmap:jazzy
if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
  docker build -t "$IMAGE" "$REPO/docker"
fi
case "${1:-shell}" in
  writer)   LAUNCH="ros2 launch living_map_bringup hw_writer.launch.py camera:=false" ;;
  executor) LAUNCH="ros2 launch living_map_bringup hw_executor.launch.py" ;;
  *)        LAUNCH="exec bash" ;;
esac
exec docker run -it --rm --name livingmap --net=host --ipc=host --privileged \
  -v /dev:/dev -v "$REPO":/ws -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}" "$IMAGE" \
  bash -c "source /opt/ros/jazzy/setup.bash && cd /ws && \
           colcon build --symlink-install --packages-skip living_map_sim && \
           source install/setup.bash && $LAUNCH"
