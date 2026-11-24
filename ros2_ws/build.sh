#!/usr/bin/env bash
# Build the ROS 2 workspace inside the running container.
set -euo pipefail
cd /ws/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select finger_interfaces \
    finger_joints finger_vision finger_sim finger_bringup "$@"
source /ws/ros2_ws/install/setup.bash
echo "built: $(colcon list --names-only | tr '\n' ' ')"
