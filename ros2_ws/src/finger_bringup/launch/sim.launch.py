"""Full hardware bench: MuJoCo physics, tags, estimator, display.

Use this when neither the ESP32 nor the Jetson is connected. It produces the
same topics the hardware does.

  ros2 launch finger_bringup sim.launch.py                     # AprilTag 36h11
  ros2 launch finger_bringup sim.launch.py detector:=aruco tag_family:=DICT_4X4_50
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

REPO = "/ws"


def generate_launch_description():
    manifest = f"{REPO}/simulation/models/manifest.json"
    reference = f"{REPO}/ros2_ws/src/finger_bringup/config/joint_reference_sim.json"
    tags_config = f"{REPO}/ros2_ws/src/finger_bringup/config/tags36h11.yaml"
    aruco_config = f"{REPO}/ros2_ws/src/finger_bringup/config/aruco.yaml"
    joints_config = f"{REPO}/ros2_ws/src/finger_bringup/config/joints.yaml"
    urdf = f"{REPO}/simulation/models/finger.urdf"
    detector = LaunchConfiguration("detector")
    tag_family = LaunchConfiguration("tag_family")
    return LaunchDescription([
        DeclareLaunchArgument("view_mode", default_value="image"),
        DeclareLaunchArgument("detector", default_value="apriltag"),
        DeclareLaunchArgument("tag_family", default_value="36h11"),
        Node(package="finger_sim", executable="hardware_sim", output="screen",
             parameters=[{"manifest": manifest, "tag_family": tag_family}]),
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
                         {"manifest": manifest, "joint_reference": reference,
                          # The emulator reference is fitted with CAD-positive
                          # forward, so no sign flip applies here.
                          "sign": [1.0, 1.0, 1.0, 1.0]}]),
        Node(package="finger_sim", executable="joint_trajectory", output="screen"),
        Node(package="finger_sim", executable="joint_accuracy", output="screen"),
        Node(package="finger_sim", executable="joint_view", output="screen",
             parameters=[{"manifest": manifest,
                          "mode": LaunchConfiguration("view_mode")}]),
    ])
