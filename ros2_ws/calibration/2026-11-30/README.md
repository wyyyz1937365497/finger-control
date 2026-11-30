# Finger bench calibration, version 2026-11-30

Tracked projection of the physical J1..J4 AprilTag/IMU bench calibration.
`finger_bringup/launch/control.launch.py` defaults its `ref` argument to this
directory, so a clean checkout no longer depends on `simulation/results/`.

The projection contains exactly the fields `Calibration` in
`ros2_ws/src/finger_joints/finger_joints/single_joint_fusion.py` reads. The
sources are the ignored captures used by the working bench; `manifest.json`
records every source path and SHA-256 so the mapping can be checked and
replayed against those captures.

## Tracked files and ignored sources

| Tracked file | Source under `simulation/results/` |
| --- | --- |
| `j1/zero.json` | `physical-motion/ros-apriltag-zero-20261129-150210/zero-reference.json` |
| `j1/pulse-fwd.json` | `physical-motion/ros-apriltag-zero-20261129-150210/trials/recheck-j1-1.json` |
| `j1/pulse-rev.json` | `physical-motion/ros-apriltag-zero-20261129-150210/trials/recheck-j1--1.json` |
| `j2/zero.json` | `physical-motion/j2-zero-20261130T032725Z.json` |
| `j2/pulse-fwd.json` | `physical-motion/ros-apriltag-zero-20261129-150210/trials/recheck-j2-1.json` |
| `j2/pulse-rev.json` | `physical-motion/ros-apriltag-zero-20261129-150210/trials/recheck-j2--1.json` |
| `j3/zero.json` | `physical-motion/ros-apriltag-zero-20261129-150210/zero-reference.json` |
| `j3/pulse-fwd.json` | `physical-motion/ros-apriltag-zero-20261129-150210/direct-trials/map-j3-1.json` |
| `j3/pulse-rev.json` | `physical-motion/ros-apriltag-zero-20261129-150210/direct-trials/map-j3--1.json` |
| `j4/zero.json` | `physical-motion/ros-apriltag-zero-20261129-150210/zero-reference.json` |
| `j4/pulse-fwd.json` | `physical-motion/ros-apriltag-zero-20261129-150210/direct-trials/j4-1.json` |
| `j4/pulse-rev.json` | `physical-motion/ros-apriltag-zero-20261129-150210/direct-trials/j4--1.json` |
| `j4/pulse-big-fwd.json` | `physical-motion/ros-apriltag-zero-20261129-150210/direct-trials/big-j4-1.json` |
| `camera-jetson-1632x1232.json` | `jetson-camera-intrinsics.json` |

J1, J3 and J4 share the AprilTag zero capture but each zero file carries only
the two tags and IMU links that `Calibration` reads for that hinge. J2 uses its
separate operator-indicated stationary zero and the relative-tag vision block.

## Projection rules

* Shared zero: `reference`, `camera.p`, `camera.width`, `camera.height`,
  `camera.frame_id`, the selected `imu.linkN.gyro_bias_sensor_rad_s` and
  `gravity_sensor_m_s2`, and the selected `tags.ID.black_side_m` and
  `T_id0_from_tag`.
* J2 zero: `reference`, the same camera fields, `imu.link{1,2}` bias/gravity
  under `gyro_bias_rad_s`/`gravity_m_s2`, `vision.black_side_m` for IDs 1 and 2,
  and `vision.pose_hypotheses_by_reprojection[0].T_ID1_from_ID2`.
* Pulses: `reference`, `joint`, `command_sign`, `stop_ack`,
  `modeled_delta_rad`, `switch_ns`, `stop_ns`, and the child link gyro rows whose
  `stamp_ns` lies inside `(switch_ns - 0.65 s, stop_ns + 0.45 s)`. Each row keeps
  only `stamp_ns` and `gyro_rad_s`; this is the same half-open window
  `Calibration` applies before deriving the signed axis.
* Removed: camera frames, `motor_model`, non-child IMUs, accelerometer and
  board-receipt stamps, holdout/reprojection statistics, tag corner pixels and
  the host capture metadata. The camera profile keeps the measured pinhole
  model and fit statistics but no capture timestamps.

The data is genuine measured bench data, not synthesized. `manifest.json`
records `source.path`, `source.sha256`, the copied field list and the gyro
window. Re-projecting the same source files with that manifest reproduces these
files.

## Verification

The launch preflight only parses the JSON. During projection, each tracked
joint was also built with `Calibration` from `single_joint_fusion.py` and
compared against the ignored source. The camera matrix, signed axis, gravity
plane, relative tag zero, optical axis, travel-independent limits, and
parent/child IMU biases were identical for all four joints, and the copied
pulse rows were byte-for-byte the rows `Calibration` selects from the source.

Motor control still needs the operator-confirmed travel from
`control.launch.py`; this directory only records zero, axis polarity and
camera/IMU data. It establishes no mechanical stop.
