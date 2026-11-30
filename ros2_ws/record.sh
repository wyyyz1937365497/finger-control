#!/usr/bin/env bash
# Record the bench topics into a bag (run inside the container).
#
# Both camera messages are recorded: the pair carries the acquisition stamp
# the estimator uses.  /finger/controller/joints is the applied simplified
# model state (header stamp preserved from /finger/joints); it is what
# analyze_bag.py compares with bracketing ground truth.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source "${FINGER_WS_SETUP:-/ws/ros2_ws/install/setup.bash}"
set -u
NAME=${1:-run-$(date +%Y%m%d-%H%M%S)}
OUT=/ws/ros2_ws/bags/$NAME
mkdir -p /ws/ros2_ws/bags
echo "recording -> $OUT"
ros2 bag record -o "$OUT" \
    /finger/camera/image_rect /finger/camera/camera_info \
    /finger/tags /finger/joints /finger/controller/joints \
    /finger/sim/ground_truth \
    /finger/imu/link1 /finger/imu/link2 /finger/imu/link3 /finger/imu/link4 \
    /finger/motors/state
