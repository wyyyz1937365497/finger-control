# ROS 2 migration contract

All nodes run in the `finger-ros` container (host network). Every message is
stamped with sensor time; logs also carry Unix seconds.

## Frames

`base` → `link1` → `link2` → `link3` → `link4` → `tcp`
`camera` (fixed, from `simulation/models/manifest.json` → `world_from_camera_cv`)
`tag0` … `tag4` (published by apriltag_ros when tag ids/frames are configured)

## Tags

Printed markers are **AprilTag 36h11** (reprint requirement; the CAD manifest
still records the old ArUco 4x4_50 layout for the legacy tools). ID0 is the
30 mm calibration board, ID1..ID4 are the 14 mm link tags.

`apriltag_ros` publishes `float64[8] corners` in **pixels**, TL/TR/BR/BL order,
copied straight from the detector. The joint solver consumes those corners and
does its own PnP because a planar tag has two nearly equal solutions and the
branch must stay continuous over time.

## Topics

| topic | type | producer |
|---|---|---|
| `/finger/camera/image_raw` | sensor_msgs/Image (reliable) | finger_camera / hardware_sim |
| `/finger/camera/camera_info` | sensor_msgs/CameraInfo | finger_camera / hardware_sim |
| `/finger/tags` | apriltag_msgs/AprilTagDetectionArray | apriltag_ros |
| `/finger/imu/link1` … `link4` | sensor_msgs/Imu @100 Hz | micro-ROS firmware / hardware_sim |
| `/finger/joints` | sensor_msgs/JointState @50 Hz | finger_joints |
| `/finger/motors/cmd_array` | std_msgs/Float64MultiArray (J1..J4 rad) | trajectory / operator |
| `/finger/arm` | std_msgs/Bool (true=armed, false=stop+disarm) | operator |
| `/finger/stop` | std_srvs/srv/Trigger | operator |
| `/finger/sim/ground_truth` | sensor_msgs/JointState | mujoco_hardware_sim |
| `/finger/viz/image` | sensor_msgs/Image | mujoco_joint_view |

## Nodes

- `apriltag_ros` (community): image + camera_info → detections. `detector:=aruco`
  switches to the local `aruco_node` for the currently printed ArUco tags.
- `finger_joints`: detections + 4 gyros → `/finger/joints`. No released
  package turns adjacent planar tags into hinge angles, so this stays local.
- `finger_vision`: `camera_node` (usb / jetson-tcp / file / gst), `aruco_node`
  (legacy detector).
- `mujoco_hardware_sim`: MuJoCo bench emulator — physics, 4 IMUs with measured
  noise, mount error and gyro bias, and a rendered camera view with the same
  tags the printer makes.
- `mujoco_joint_view`: `/finger/joints` → MuJoCo display (window or
  `/finger/viz/image`), display only, never commands motors.
- `joint_accuracy`: estimate vs simulated truth; silent on the real bench.

## Record

```bash
ros2 bag record -o /ws/ros2_ws/bags/run /finger/joints /finger/tags \
  /finger/sim/ground_truth /finger/imu/link1 /finger/imu/link2 \
  /finger/imu/link3 /finger/imu/link4
```
