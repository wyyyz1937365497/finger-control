# ROS 2 workspace (finger-control)

ROS 2 Jazzy host stack for the four-joint finger. The host is Arch and Jazzy
ships Ubuntu binaries only, so the nodes run in the `finger-ros` container.
Firmware and the offline `simulation/` tools are separate projects; they share
models and topic contracts.

The simulated route needs no physical rig: `sim.launch.py` runs MuJoCo as the
bench and `test_sim.sh` verifies the full CAD estimator/display pipeline
headless. `real.launch.py` runs the camera/AprilTag provider against a camera
and ESP32 when the rig is present; it never commands motors and runs the CAD
display only with `estimator:=true`.

The real motor path is the separate `control.launch.py` supervised control
plane. It is the only launch that publishes motor commands, and only for axes
with explicitly checked travel. See [BRINGUP.md](BRINGUP.md) for the bench
procedure and [SPEC.md](SPEC.md) for the topic contracts.

## Pipeline

```
MuJoCo hardware_sim (sim)                   ESP32-S3 micro-ROS + camera (real)
  /finger/camera/image_rect  ──┐              /finger/camera/image_rect
  /finger/camera/camera_info ──┤ same snapshot│  /finger/camera/camera_info
  /finger/imu/link1..4 ────────┤ Unix stamp  │  /finger/imu/link1..4
                               ▼             ▼
                         apriltag_ros (36h11)
                               │ /finger/tags
                               ▼
                    finger_joints joint_estimator
                    full-chain CAD reprojection + differential-gyro fusion
                               │ /finger/joints (J1..J4, rad)
                               ▼
                    joint_view: simplified kinematics-only MuJoCo
                               │ /finger/controller/joints
                               ▼
                    display / robot_state_publisher only

/finger/sim/ground_truth is simulated truth: verification only.
```

The estimator orders data by Unix acquisition stamp, never by arrival order.
Camera and CameraInfo are one snapshot pair; detections copy the image stamp.
The CAD estimate is played out at `now - fusion_lag_s` (default 0.20 s) so a
camera frame and the bracketing IMU samples are fused chronologically.

The estimator never reads ground truth and never commands motors. `joint_view`
reproduces the applied estimator state in a second, deliberately simple MuJoCo
model; `/finger/controller/joints` is that applied state, not encoder feedback
and not a motor command.

## Packages

| package | contents |
|---|---|
| `finger_bringup` | `sim.launch.py`, `sim_control.launch.py`, `real.launch.py`, `control.launch.py`, AprilTag config |
| `finger_vision` | rectified camera sources (`camera_node`) |
| `finger_joints` | CAD estimator, per-axis controller, pose controller |
| `finger_sim` | MuJoCo bench, tag renderer, trajectory, display, accuracy |

`build.sh` builds these four packages. ROS 2 Jazzy and the dependencies are in
`Dockerfile`; there is no host ROS installation.

## Build and run

```bash
cd ros2_ws
docker compose up -d ros          # add sudo only if your docker setup needs it
docker exec -it finger-ros bash -lc '/ws/ros2_ws/build.sh'
```

The container uses host networking, bind-mounts the repository at `/ws`, and
defaults `ROS_DOMAIN_ID=42`. Set the same domain on the container, micro-ROS
agent and firmware when you change it. `docker compose up -d agent` starts the
micro-ROS agent when a board is attached.

Simulated bench, no hardware:

```bash
docker exec -it finger-ros bash -lc \
  'source /ws/ros2_ws/install/setup.bash && \
   ros2 launch finger_bringup sim.launch.py view_mode:=headless'
```

`sim.launch.py` starts `hardware_sim`, `apriltag_ros`, the CAD estimator, the
deterministic sim motion driver, `joint_accuracy` and `joint_view`. The motion
driver uses only the sim command namespace, so no manual `ros2 topic pub` is
needed. `render3d:=false` keeps the flat background with projected tags when
offscreen rendering is CPU-bound.

Simulated closed-loop sequential pose control (`J1 → J2 → J3 → J4`, one-way, no hardware):

```bash
# Terminal 1: MuJoCo plant + AprilTag + 4 CAD-calibrated joint_controllers + pose_controller
docker exec -it finger-ros bash -lc \
  'source /ws/ros2_ws/install/setup.bash && \
   ros2 launch finger_bringup sim_control.launch.py view_mode:=headless render3d:=false'

# Terminal 2: send one target pose in degrees (.nan skips an axis)
docker exec -it finger-ros bash -lc \
  'source /ws/ros2_ws/install/setup.bash && \
   ros2 topic pub --once /finger/pose/target \
     std_msgs/msg/Float64MultiArray "{data: [20.0, 10.0, 30.0, 15.0]}"'
```

`sim_control.launch.py` restricts all motor, arm, stop and motor-state endpoints
exclusively to `/finger/sim/*` (never touching real `/finger/motor/J1..J4`,
`/finger/arm` or `/finger/stop`), and accepts `view_mode:=headless|image|window`,
`render3d`, `tolerance_deg`, `move_timeout_s`, `motor_torque_limit`,
`loose_shaft_coast_s` and `stall_joint`.

Real camera + optional CAD display (no motor commands):

```bash
docker exec -it finger-ros bash -lc \
  'source /ws/ros2_ws/install/setup.bash && \
   ros2 launch finger_bringup real.launch.py \
     source:=usb device:=/dev/video0 estimator:=true \
     intrinsics:=/ws/<measured-camera-profile>.json'
```

`view_mode` is `headless` (default), `image` (`/finger/viz/image`) or `window`.
`camera:=false` expects an external provider to own the rectified camera pair.
Jetson H.264 (`source:=jetson-tcp`) and external ROS sources (`source:=ros`)
remain supported; see [BRINGUP.md](BRINGUP.md).

### Launch arguments

`sim.launch.py`: `repo`, `view_mode`, `render3d`, `camera_hz`,
`marker_layout` (empty = manifest markers), `fusion_lag_s` (0.20), `manifest`,
`imu_mount`, `description`, `tags_config`, `joints_config`.

`real.launch.py`: `repo`, `source` (`usb` | `jetson` | `jetson-tcp` | `file` |
`gst` | `ros`), `device`, `file`, `gst_pipeline`, `intrinsics`, `frame_id`
(`camera_optical_frame`), `width`, `height`, `fps`, `loop`, `stamp_delay_s`,
`input_image_topic`, `marker_layout`, `fusion_lag_s`, `view_mode`, `camera`,
`estimator` (`false`; `true` enables the CAD estimator and `joint_view`),
`robot_state_publisher`, `manifest`, `imu_mount`, `description`,
`tags_config`, `joints_config`.

`intrinsics` is mandatory for every built-in capture path and must be measured
for the actual camera and resolution; there is no nominal fallback. Legacy
H.264 sources have no recoverable exposure clock, so their stamps are receive
time plus the explicit `stamp_delay_s` correction.

## Acceptance test

```bash
docker exec -it finger-ros bash -lc '/ws/ros2_ws/test_sim.sh'
# optional: test_sim.sh [duration_s] [warmup_s]
```

It starts `sim.launch.py view_mode:=headless`, listens for a deadline, and
exits non-zero on any contract violation. It does not command the plant and
does not record a bag. It checks:

- `/finger/camera/image_rect` and `camera_info` share one Unix acquisition
  stamp and the `camera_optical_frame` frame; detections copy that stamp;
- all four IMUs publish Unix stamps;
- `/finger/sim/ground_truth` moves every joint independently;
- `/finger/controller/joints` versus truth **interpolated to the controller
  header stamp**: per-joint absolute p95 ≤ 2° after a 4 s warmup, over 14 s of
  motion;
- controller availability ≥ 90 % at the expected 50 Hz over the truth-backed
  post-warmup window (0.3 s end guard covers the ~200 ms playout).

Set `FINGER_WS_SETUP=/tmp/finger-install/setup.bash` to test an isolated build
without touching the installed tree. Set `FINGER_TEST_RENDER3D=false` if the
offscreen renderer is too slow.

End-to-end MuJoCo sequential one-way pose-control test:

```bash
docker exec -it finger-ros bash -lc 'FINGER_TEST_RENDER3D=false /ws/ros2_ws/test_sim_pose.sh'
```

`test_sim_pose.sh` starts `sim_control.launch.py` headless and runs
`test_sim_pose_control.py` to verify `/finger/sim/*` namespace isolation,
strict `J1 → J2 → J3 → J4` sequential execution, NaN-skipped axes, strict
one-way non-reversal (including a loose-shaft overshoot coast scenario), manual
`/finger/pose/stop` disarm/release, and per-axis timeout `incomplete` abort.

Record and analyse a run:

```bash
docker exec -it finger-ros bash -lc '/ws/ros2_ws/record.sh run1'
docker exec -it finger-ros bash -lc \
  'python3 /ws/ros2_ws/analyze_bag.py /ws/ros2_ws/bags/run1'
```

`analyze_bag.py` aligns `/finger/controller/joints` with bracketing
`/finger/sim/ground_truth` by header acquisition stamp and prints RMSE, p95,
max, 2° coverage and overall coverage.

## Topics

| topic | type | producer | notes |
|---|---|---|---|
| `/finger/camera/image_rect` | `sensor_msgs/Image` | hardware_sim / camera_node | rectified, reliable, `camera_optical_frame` |
| `/finger/camera/camera_info` | `sensor_msgs/CameraInfo` | same | identical stamp/frame as the image |
| `/finger/tags` | `apriltag_msgs/AprilTagDetectionArray` | apriltag_ros | copies image header |
| `/finger/imu/link1..4` | `sensor_msgs/Imu` | hardware_sim / firmware | 100 Hz, best effort, `linkN_imu` |
| `/finger/joints` | `sensor_msgs/JointState` | joint_estimator | 50 Hz CAD J1..J4 radians, fusion target stamp |
| `/finger/controller/joints` | `sensor_msgs/JointState` | joint_view | applied simplified-model state, input header preserved |
| `/finger/sim/ground_truth` | `sensor_msgs/JointState` | hardware_sim | truth only, 50 Hz |
| `/finger/sim/motors/command` | `sensor_msgs/JointState` | joint_trajectory / operator | sim only, J1..J4 rad, reliable depth 1 |
| `/finger/sim/motor/J1..J4` | `std_msgs/Float64` | sim operator | sim only, per-axis target |
| `/finger/sim/arm` | `std_msgs/Bool` | sim driver / operator | sim only |
| `/finger/sim/stop` | `std_srvs/Trigger` | operator | sim only |
| `/finger/motor/J1..J4` | `std_msgs/Float64` | joint controllers | real only; independent model rad; NaN releases one axis |
| `/finger/pose/target` | `std_msgs/Float64MultiArray` | operator | one absolute J1..J4 goal in FWD-positive degrees; NaN releases an axis |
| `/finger/pose/setpoint` | `sensor_msgs/JointState` | pose controller | J1..J4 absolute radians; stamp is the command ID; renewed at 20 Hz while active |
| `/finger/pose/stop` | `std_msgs/Bool` | operator | manual `true` releases the group and calls `/finger/stop` |
| `/finger/pose/status` | `std_msgs/String` | pose controller | volatile inspection JSON |
| `/finger/pose/result` | `std_msgs/String` | pose controller | last terminal disposition; reliable, transient-local |
| `/finger/jN/target_status` | `std_msgs/String` | joint controllers | per-axis JSON, including `blocked`/`resumed` |
| `/finger/motors/state` | `sensor_msgs/JointState` | firmware | 20 Hz, dead-reckoned model, not pose feedback |
| `/finger/motors/armed` | `std_msgs/Bool` | firmware | best effort, arm latch |
| `/finger/motors/fault` | `std_msgs/Bool` | firmware | best effort, latched run fault |
| `/finger/arm` | `std_msgs/Bool` | pose controller / operator | real only |
| `/finger/stop` | `std_srvs/Trigger` | operator | real only |
| `/finger/viz/image` | `sensor_msgs/Image` | joint_view | `view_mode:=image` |

The simulated and real command paths never cross. The sim trajectory uses
`/finger/sim/motors/command`; only the ESP32 consumes `/finger/motor/J1..J4`.
Arm and STOP also use separate namespaces.

## Design notes and limits

- **Detector.** `apriltag_ros` runs only the 36h11 family with
  `pose_estimation_method: ""`, so it publishes corners, no per-tag pose and no
  `tag0..tag4` TF. There is no static ID allowlist; the manifest or
  `marker_layout` selects the meaningful IDs.
- **Marker layout.** `marker_layout` is a JSON object whose `markers` entries
  carry `id`, `body`, `marker_size_m` and `T_body_marker`. Empty means the
  manifest markers. A real rig needs measured mounts for the printed tags and
  the measured black-square size; the CAD/sim values are not a measurement.
  Existing offline zero-reference captures at a confirmed mechanical zero
  convert with
  `T_body_marker = inverse(T_base_body(q_zero)) @ T_base_baseTag @ T_baseTag_marker`.
- **Printed tags.** Use AprilTag 36h11 images from
  <https://github.com/AprilRobotics/apriltag-imgs>, then measure the black
  square and mounts before filling `marker_layout`.
- **Camera calibration.** Every real path takes a measured intrinsics JSON.
  `simulation/results/jetson-camera-intrinsics-nominal.json` is explicitly
  uncalibrated and must not be used as a measurement.
- **USB timing.** V4L2 captures use the driver buffer timestamp when available,
  converted to Unix UTC; otherwise the node warns and uses host receipt.
- **H.264 limitation.** The legacy Jetson stream cannot recover source exposure
  time. The host stamps at receive time; `stamp_delay_s` applies only an
  explicit measured transport-delay correction.
- **Time base.** All stamps are Unix UTC nanoseconds; `/clock` is not used.
  The ESP32 does one NTP sync per boot and suppresses IMU/state and arming
  until it succeeds. Keep both sides on NTP or CAD fusion rejects stale/future
  IMU samples.
- **Control is separate.** `/finger/joints` from the display is never a motor
  target. Only `control.launch.py` owns the real motor path, for axes with
  checked travel and fresh armed/fault confirmation.

## References

- `apriltag_ros` (Jazzy): <https://index.ros.org/p/apriltag_ros/#jazzy>
- AprilTag: <https://github.com/AprilRobotics/apriltag>
