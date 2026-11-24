#!/usr/bin/env bash
# Record the bench topics into a bag (run inside the container).
set -euo pipefail
source /opt/ros/jazzy/setup.bash
source /ws/ros2_ws/install/setup.bash
NAME=${1:-run-$(date +%Y%m%d-%H%M%S)}
OUT=/ws/ros2_ws/bags/$NAME
mkdir -p /ws/ros2_ws/bags
echo "recording -> $OUT"
ros2 bag record -o "$OUT" \
    /finger/joints /finger/tags /finger/sim/ground_truth \
    /finger/imu/link1 /finger/imu/link2 /finger/imu/link3 /finger/imu/link4 \
    /finger/camera/image_raw
