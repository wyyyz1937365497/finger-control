# ROS 2 workspace (finger-control)

Everything runs in the `finger-ros` container. **The host is Arch and ROS 2
ships Ubuntu binaries only**, so the container is not optional.

## Layout

```
ros2_ws/
  Dockerfile            ros:jazzy + apriltag_ros + cv_bridge + mujoco
  docker-compose.yml    ros container (host network, /dev passthrough) + micro-ROS agent
  build.sh              colcon build inside the container
  src/
    finger_interfaces/  TagCorners, TagDetectionArray, MotorCommand, MotorState
    finger_vision/      camera_node (usb | jetson rtsp | file | gst)
    finger_joints/      joint_estimator (adjacent tags + 4 gyros), solver, fusion
    finger_sim/         hardware_sim (bench emulator), joint_view (display)
    finger_bringup/     launch files, apriltag config, joint_reference.json
```

## Bring up

- `relative` is an opt-in baseline: it measures signed hinge angles from
  optical rotations between adjacent tags, with no CAD solver or IMU
## Single-joint J4 IMU–AprilTag fusion

`j4_experiment` is independent of the CAD and optical-only estimators. It
publishes `/finger/j4/estimate` (`JointState`, J4 only) and
`/finger/j4/diagnostics` (visual angle and noise, gyro-only integral, gyro
bias, innovation, covariance, and update status). Joint angles are radians;
positive J4 follows the calibrated positive motor command. The fixed-upstream
fixture is required: link3 IMU motion invalidates the estimate rather than
subtracting unmatched sensor coordinate axes.

The filter predicts angle and gyro bias from timestamped link4 rates. The
adjacent ID3/ID4 poses give an absolute twist relative to an archived,
operator-confirmed mechanical zero. Reprojection error, marker pixel size,
branch disagreement and off-axis rotation affect validity or noise.
The default ±5° visual interval prevents a repeated unresolved reading
from cancelling small gyro motion. Outside it, visual innovations correct
angle and bias. Large disagreements need three consistent frames and
correction is limited to 2° per frame. During visual dropout the estimate
continues with rising uncertainty; motors require fresh vision. Gravity is
reported as an end-of-run cross-check, not fused or used for control.

Run in the ROS container with the live camera and micro-ROS agent connected:

```bash
ref=/ws/simulation/results/physical-motion/ros-apriltag-zero-20261129-150210
ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
ros2 run finger_joints j4_experiment \
  --zero "$ref/zero-reference.json" \
  --trial "$ref/direct-trials/j4-1.json" \
  --trial "$ref/direct-trials/j4--1.json" \
  --trial "$ref/direct-trials/big-j4-1.json"
```

The command is read-only unless `--execute-zero` is added. That opt-in mode
commands short J4-only pulses from the host using the existing firmware
interface. Each pulse ends with acknowledged STOP/disarm before checking
fresh IMU and vision; firmware model position is not angle feedback. The
software return criterion is not an independent certification of mechanical
zero. Absolute error inside the visual resolution interval is not observable
from these two inputs alone.

```bash
cd ros2_ws
sudo docker compose up -d ros            # first time builds the image
sudo docker exec -it finger-ros bash -lc '/ws/ros2_ws/build.sh'
```

Simulated bench (no ESP32, no Jetson):

```bash
sudo docker exec -it finger-ros bash -lc \
  'source /ws/ros2_ws/install/setup.bash && ros2 launch finger_bringup sim.launch.py view_mode:=image'
```

Real bench:

```bash
sudo docker exec -it finger-ros bash -lc \
  'source /ws/ros2_ws/install/setup.bash && ros2 launch finger_bringup real.launch.py source:=usb device:=/dev/video0'
```

Record: `ros2 bag record -o /ws/bags/run1 /finger/joints /finger/tags /finger/sim/ground_truth`.
View: `ros2 run foxglove_bridge foxglove_bridge` and open Foxglove Studio.

## Topics

`/finger/imu/link1..4`, `/finger/camera/image_raw`, `/finger/camera/camera_info`,
`/finger/tags`, `/finger/joints`, `/finger/motors/cmd_array`,
`/finger/sim/ground_truth`, `/finger/viz/image`.
