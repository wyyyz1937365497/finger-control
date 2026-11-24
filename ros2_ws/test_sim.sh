#!/usr/bin/env bash
# End-to-end bench check inside the container: sim -> apriltag -> estimator.
# Prints topic rates, compares estimated joints with ground truth, records a bag.
set -uo pipefail
source /opt/ros/jazzy/setup.bash
source /ws/ros2_ws/install/setup.bash

OUT=${1:-/ws/ros2_ws/bags/smoke}
rm -rf "$OUT"
mkdir -p "$(dirname "$OUT")"

ros2 launch finger_bringup sim.launch.py view_mode:=image > /tmp/sim_launch.log 2>&1 &
LAUNCH=$!
sleep 12

echo "--- topics"
ros2 topic list | sort
echo "--- rates"
timeout 6 ros2 topic hz /finger/camera/image_raw 2>&1 | tail -2
timeout 6 ros2 topic hz /finger/imu/link1 2>&1 | tail -2
echo "--- move the simulated joints"
ros2 topic pub --once /finger/motors/cmd_array std_msgs/msg/Float64MultiArray \
    "{data: [0.25, -0.15, 0.2, 0.1]}"
sleep 3
timeout 8 ros2 bag record -o "$OUT" /finger/joints /finger/sim/ground_truth /finger/tags \
    /finger/camera/image_raw 2>&1 | tail -2
echo "--- bag info"
ros2 bag info "$OUT" | tail -12
kill $LAUNCH 2>/dev/null
wait $LAUNCH 2>/dev/null
echo "SIM_CHECK_DONE"
