# ROS 2 migration contract

All nodes run in the `finger-ros` container (ROS 2 Jazzy, host networking).
Messages carry Unix UTC acquisition stamps; `/clock` is not used. The estimator
and every consumer order data by header stamp, never by arrival order.

## Frames

`base` → `link1` → `link2` → `link3` → `link4` → `tcp`

`camera_optical_frame` is the optical frame of the rectified camera. The
simulated and real cameras use the same frame name, so the estimator and URDF
do not change between them.

## Camera contract

| topic | type | QoS | contract |
|---|---|---|---|
| `/finger/camera/image_rect` | `sensor_msgs/Image` | reliable | rectified image, `camera_optical_frame` |
| `/finger/camera/camera_info` | `sensor_msgs/CameraInfo` | reliable | **same** `header.stamp` and `frame_id` as the image |

The pair is one snapshot: a consumer holding an image stamp must find the
CameraInfo with that exact stamp. `real.launch.py` requires a measured
intrinsics JSON (`intrinsics:=...`) for every built-in source; there is no
nominal fallback. The current measured Jetson profile is
`ros2_ws/calibration/2026-11-30/camera-jetson-1632x1232.json`. USB uses the
V4L2 capture timestamp when available and warns on receipt-time fallback. The
legacy Jetson H.264 stream has no recoverable exposure timestamp;
`stamp_delay_s` applies an explicit correction to receipt time. `source:=ros`
preserves the external image stamp.

`camera:=false` disables the built-in camera node and expects an external ROS
provider to publish the same pair on the same topics.

## Detections

`apriltag_ros` 3.4.0 subscribes `image_rect`/`camera_info` and publishes
`/finger/tags` (`apriltag_msgs/AprilTagDetectionArray`) for the 36h11 family.
It copies the triggering image `header.stamp` and `frame_id` verbatim and runs
with `pose_estimation_method: ""`: it publishes corners, no per-marker pose and
no `tag0..tag4` TF. There is no static ID allowlist; the manifest or
`marker_layout` selects which IDs are meaningful.

Corners are in pixels. AprilTag 3 reports them in decoded tag winding; the
solver reverses them to the CAD/OpenCV winding.

## Marker layout

`marker_layout` is a JSON file (or the empty string, meaning the manifest) of
the form:

```json
{
  "markers": [
    {
      "id": 1,
      "body": "link1",
      "marker_size_m": 0.014,
      "T_body_marker": [[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]]
    }
  ]
}
```

`marker_size_m` is the black square side and `T_body_marker` is a rigid
body←marker transform. At least one marker must be on `base`. A real rig needs
measured mounts, the actual printed IDs and the measured black-square size;
the CAD/sim values are not a measurement. Existing offline zero-reference
captures at a confirmed mechanical zero convert with

```
T_body_marker = inverse(T_base_body(q_zero)) @ T_base_baseTag @ T_baseTag_marker
```

The default tags are AprilTag 36h11 images from
<https://github.com/AprilRobotics/apriltag-imgs>. The manifest values remain
CAD/simulation references, not a claim that the physical rig was measured.

## Joint estimator

Inputs: `/finger/tags`, CameraInfo, manifest, marker layout, and the four
IMUs plus `imu_mount`. Output: `/finger/joints`, `sensor_msgs/JointState`,
names exactly `J1..J4` in manifest order, radians, frame `base`.

The estimator has one mode, the strict CAD estimator:

1. Full-chain reprojection of all visible marker corners through the serial
   chain with a robust `soft_l1` loss. A planar tag has two nearly equal PnP
   solutions; fitting the whole chain with a bounded, previous-solution seed
   keeps the branch continuous.
2. A frame is rejected when the reprojection RMSE exceeds
   `max_reprojection_px`, the Jacobian is rank deficient, or an unobservable
   joint's sigma exceeds 3°.
3. Optical angles are fused with chronological differential-gyro integration:
   each link's gyro is rotated into its body frame, projected on the hinge
   axis, and the parent link's projection is subtracted. The fixed base needs
   no IMU. Camera corrections update angle and gyro bias; without a gyro the
   angle is held and its covariance grows.
4. The estimate is played out at `now - fusion_lag_s` so the camera frame and
   the bracketing IMU samples are processed in timestamp order. The published
   header stamp is that target time, not the publish time. Output is clamped
   to the manifest software range and published at `publish_hz`.

This mode is only as good as the measured marker mounts: a manufactured tag
mount that differs from CAD produces a persistently high reprojection RMSE and
the frame is rejected rather than silently accepted.

### Parameters (ROS names, node `joint_estimator`)

| parameter | default | meaning |
|---|---|---|
| `manifest` | `simulation/models/manifest.json` | CAD chain, bodies, axes, limits |
| `marker_layout` | `""` | marker JSON; empty uses the manifest markers |
| `imu_mount` | `simulation/imu_mount_cad_20261123.json` | `R_body_sensor` per link |
| `fusion_lag_s` | `0.20` | playout lag; must be in `(0, 1)` s |
| `min_decision_margin` | `20.0` | AprilTag decision-margin gate |
| `max_reprojection_px` | `2.0` | per-marker corner RMSE gate |
| `publish_hz` | `50.0` | output rate |

## Applied state and truth

`/finger/controller/joints` (`joint_view`) is the state after applying
`/finger/joints` to a **separate, simplified kinematics-only MuJoCo model**.
It preserves the input JointState header verbatim (including the Unix
acquisition stamp) and its names (`J1..J4`). `robot_state_publisher` consumes
it as its `joint_states` input. It is a display/reprojection, not encoder
feedback, and it never subscribes to ground truth. The real launch uses the
same node, so the topic exists there too; it remains display-only.

`/finger/sim/ground_truth` (`hardware_sim`) is MuJoCo truth at 50 Hz: names
`J1..J4`, position `qpos`, velocity `qvel`, Unix snapshot stamp. It is for
verification only. No estimator or controller node may read it.

## Commands

The simulated and real command paths are deliberately separate; there is no
bridge, remap or fallback between them.

| path | topic | type | notes |
|---|---|---|---|
| sim | `/finger/sim/motors/command` | `sensor_msgs/JointState` | names exactly `J1..J4`, radians, reliable keep-last depth 1 |
| sim | `/finger/sim/motor/J1..J4` | `std_msgs/Float64` | per-axis target, sim only |
| sim | `/finger/sim/arm` | `std_msgs/Bool` | `true` arms, `false` stops/disarms |
| sim | `/finger/sim/stop` | `std_srvs/Trigger` | stop and disarm |
| real | `/finger/motor/J1..J4` | `std_msgs/Float64` | per-axis absolute motor-model rad; NaN releases only that axis; reliable depth 1 |
| real | `/finger/arm` | `std_msgs/Bool` | `true` arms, `false` stops/disarms; one request per validated pose goal |
| real | `/finger/stop` | `std_srvs/Trigger` | stop and disarm |
| real | `/finger/pose/target` | `std_msgs/Float64MultiArray` | one absolute J1..J4 goal, FWD-positive degrees, NaN releases an axis |
| real | `/finger/pose/setpoint` | `sensor_msgs/JointState` | absolute radians, stamp is the command ID; renewed at 20 Hz while active |
| real | `/finger/pose/stop` | `std_msgs/Bool` | manual `true` releases the group and calls `/finger/stop` |

The sim aggregate validates names, count, finite values and a Unix stamp
within 250 ms past / 50 ms future. The real firmware requires an explicit arm
and a valid NTP clock; the host pose node makes that request once for a
validated group goal, never at boot or reconnect. A 150 ms per-axis watchdog
releases only an axis that stops receiving commands. Real motor state is a
dead-reckoned model, not an angle measurement. State (20 Hz), armed and fault
are best effort.

`control.launch.py` supervises one pose target router and four independent
joint nodes on real hardware. Each joint publishes a `JointState` every 20 ms
(`NaN` when unavailable) and, when verified travel is configured, runs a 20 Hz
one-way feedback loop: it locks its initial travel direction from fresh agreeing
feedback, takes bounded model steps only in that direction, and immediately
releases the motor upon reaching tolerance or crossing past the target without
reversing or holding. The router accepts one group of four absolute FWD-positive
degree targets, validates each finite value against that axis's configured
travel, and dispatches the requested axes sequentially in `J1 → J2 → J3 → J4`
order on `/finger/pose/setpoint` under one stamped command ID (publishing a
finite target only for the currently active axis and `NaN` for all others,
renewed at 20 Hz). Advancing to the next requested axis requires the active axis
to report `reached` with the current command ID; a timeout or interruption ends
the entire pose without starting later axes. A valid group goal received while
the firmware reports disarmed queues for at most about 3 s, publishes one `true`
on `/finger/arm` once a subscriber is matched, reports `arming`, and dispatches
only after a fresh subsequent armed-true/fault-false status. Invalid, all-NaN,
read-only or faulted goals never arm. Manual STOP, an all-NaN release or
expiry drops the pending goal. Completion requires every requested axis to
report `reached` with the current command ID. Arrival clears the goal and
releases the motor instead of holding the pose; a later goal is evaluated from
the newest measured angle. No arm request or target is replayed on startup,
after disarm, host restart or agent reconnect, and no finish, timeout, disarm,
fault or feedback loss requests firmware STOP; only an explicit
`/finger/pose/stop` does.

The deterministic sim motion driver (`joint_trajectory`) publishes on the sim
namespace only. It arms via `/finger/sim/arm` and disarms on shutdown. The real
launch has no trajectory publisher.

## Verification contract

`ros2_ws/test_sim.sh` starts `sim.launch.py view_mode:=headless` and listens
for a deadline. It never publishes commands and never records a bag. It fails
non-zero unless:

- camera image and CameraInfo share one Unix acquisition stamp and the
  `camera_optical_frame` frame, and AprilTag detections copy that stamp;
- every IMU link publishes Unix stamps;
- truth moves every joint by at least 2° peak-to-peak and no two joints are
  identical;
- for each `/finger/controller/joints` sample after a 4 s warmup, truth
  linearly interpolated between the two bracketing stamps differs by ≤ 2° at
  p95 per joint over 14 s of motion;
- controller availability is at least 90 % of the expected 50 Hz messages over
  the truth-backed post-warmup window, ending 0.3 s before the latest truth
  sample to allow for the ~200 ms playout. This fails a frozen or intermittent
  controller; per-joint tolerance coverage is reported for diagnosis.

`analyze_bag.py` performs the same header-stamp alignment offline from a bag;
rosbag reception stamps are ignored.

## Time, network and safety

- `ROS_DOMAIN_ID` defaults to 42 for the ROS container, the micro-ROS agent and
  the firmware. Change all three together; the setting is optional only when
  the network is isolated.
- The firmware does one NTP sync per boot; the server is configurable. It does
  not fake uptime. A drifting ESP32 clock makes the estimator reject stale or
  future IMU samples, so keep both sides on NTP.
- The real display modes' `/finger/joints` never command motors. The separate
  calibrated control launch owns motor output only for axes with explicitly
  verified travel, and still needs fresh vision and fresh armed/fault
  confirmation; a valid group goal requests that arm once. Firmware has no
  joint-angle measurement or physical limit protection.
- The real camera's H264 path cannot recover source exposure time; the host
  receive stamp is the only timestamp, optionally corrected by `stamp_delay_s`.

## References

- `apriltag_ros` Jazzy: <https://index.ros.org/p/apriltag_ros/#jazzy>
- AprilTag: <https://github.com/AprilRobotics/apriltag>
