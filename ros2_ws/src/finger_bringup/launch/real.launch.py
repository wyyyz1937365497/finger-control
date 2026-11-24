"""Real bench: ESP32 IMUs over micro-ROS, Jetson or USB camera, estimator.

  ros2 launch finger_bringup real.launch.py source:=usb device:=/dev/video0
  ros2 launch finger_bringup real.launch.py source:=jetson-tcp device:=127.0.0.1:8081
  ros2 launch finger_bringup real.launch.py detector:=aruco

The ESTIMATED joints drive ``joint_view`` only. Motors are never commanded by
this launch file.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

REPO = "/ws"


def generate_launch_description():
    manifest = f"{REPO}/simulation/models/manifest.json"
    reference = f"{REPO}/ros2_ws/src/finger_bringup/config/joint_reference.json"
    tags_config = f"{REPO}/ros2_ws/src/finger_bringup/config/tags36h11.yaml"
    aruco_config = f"{REPO}/ros2_ws/src/finger_bringup/config/aruco.yaml"
    joints_config = f"{REPO}/ros2_ws/src/finger_bringup/config/joints.yaml"
    urdf = f"{REPO}/simulation/models/finger.urdf"
    detector = LaunchConfiguration("detector")
    return LaunchDescription([
        DeclareLaunchArgument("source", default_value="usb"),
        DeclareLaunchArgument("device", default_value="/dev/video0"),
        DeclareLaunchArgument("intrinsics", default_value=""),
        DeclareLaunchArgument("view_mode", default_value="window"),
        DeclareLaunchArgument("detector", default_value="apriltag"),
        Node(package="finger_vision", executable="camera_node", output="screen",
             parameters=[{"source": LaunchConfiguration("source"),
                          "device": LaunchConfiguration("device"),
                          "intrinsics": LaunchConfiguration("intrinsics")}]),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             arguments=[urdf], output="log"),
        Node(package="apriltag_ros", executable="apriltag_node", output="screen",
             name="apriltag", parameters=[tags_config],
             remappings=[("image_rect", "/finger/camera/image_raw"),
                         ("camera_info", "/finger/camera/camera_info"),
                         ("detections", "/finger/tags")],
             condition=IfCondition(PythonExpression(["'", detector, "' == 'apriltag'"]))),
        Node(package="finger_vision", executable="aruco_node", output="screen",
             parameters=[aruco_config],
             condition=IfCondition(PythonExpression(["'", detector, "' == 'aruco'"]))),
        Node(package="finger_joints", executable="joint_estimator", output="screen",
             parameters=[joints_config,
                         {"manifest": manifest, "joint_reference": reference}]),
        Node(package="finger_sim", executable="joint_view", output="screen",
             parameters=[{"manifest": manifest,
                          "mode": LaunchConfiguration("view_mode")}]),
    ])
