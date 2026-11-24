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
