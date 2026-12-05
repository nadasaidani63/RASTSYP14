# ROS 2 Jazzy for the robots' Raspberry Pi when it runs Raspberry Pi OS (Debian), where ROS 2
# Jazzy has no ready-made packages. Same packages as Step 4.3 of the implementation guide.
#   docker build -t livingmap:jazzy ~/RASTSYP14/docker
FROM ros:jazzy-ros-base

RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-nav2-amcl \
      python3-colcon-common-extensions python3-serial python3-yaml python3-lgpio \
    && rm -rf /var/lib/apt/lists/*

ENV ROS_DOMAIN_ID=42
WORKDIR /ws
CMD ["bash"]
