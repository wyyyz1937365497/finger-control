"""Real bench: micro-ROS IMUs, a rectified camera, AprilTag 36h11, estimator.

The estimator runs the strict CAD mode: full-chain reprojection of the
AprilTag 36h11 corners plus per-link IMU fusion. It needs measured
``marker_layout`` mounts and ``imu_mount`` for the actual rig; the CAD
manifest is not a measurement.

Examples::

  # USB camera, measured profile for that camera/resolution
  ros2 launch finger_bringup real.launch.py source:=usb device:=/dev/video0 \\
      intrinsics:=/ws/<usb-camera-intrinsics>.json

  # Jetson H.264 through the existing SSH tunnel
  ros2 launch finger_bringup real.launch.py source:=jetson-tcp \\
      device:=127.0.0.1:8081 \\
      intrinsics:=/ws/ros2_ws/calibration/2026-11-30/camera-jetson-1632x1232.json

  # External ROS camera driver publishing a raw image; finger rectifies it
  ros2 launch finger_bringup real.launch.py source:=ros \\
      input_image_topic:=/camera/image_raw intrinsics:=/ws/<camera-profile>.json

  # Already-rectified external ROS camera provider; do not start camera_node
  ros2 launch finger_bringup real.launch.py camera:=false

The camera pair is ``/finger/camera/image_rect`` + ``/finger/camera/camera_info``
(reliable, identical stamp, ``camera_optical_frame``). The measured
``finger-camera-intrinsics-1`` profile is mandatory for every built-in source;
there is no nominal fallback. ``stamp_delay_s`` is an explicit constant latency
correction for sources without a recoverable capture clock (legacy H.264).
``source:=ros`` preserves the external image stamp.

This launch never publishes trajectories or motor commands. The CAD estimator
and ``joint_view`` are off by default; pass ``estimator:=true`` for the optical
display. With the display off, this launch is the camera/AprilTag provider for
``control.launch.py``. Estimated ``/finger/joints`` only drives the display;
``/finger/controller/joints`` is the applied-joint input of
``robot_state_publisher``. Run providers separately with ``camera:=false``
(external rectified provider), ``estimator:=false`` or
``robot_state_publisher:=false``.

``marker_layout`` defaults to the manifest markers. Strict CAD mode needs
measured mounts for the printed tags; the manifest values are not a real
calibration.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def _as_bool(value):
    return str(value).strip().lower() in ("1", "true", "yes", "on")


def _launch_setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    tags_config = value("tags_config")
    joints_config = value("joints_config")
    camera = Node(
        package="finger_vision", executable="camera_node", output="screen",
        condition=IfCondition(LaunchConfiguration("camera")),
        parameters=[{
            "source": value("source"),
            "device": value("device"),
            "file": value("file"),
            "gst_pipeline": value("gst_pipeline"),
            "intrinsics": value("intrinsics"),
            "frame_id": value("frame_id"),
            "width": int(value("width")),
            "height": int(value("height")),
            "fps": float(value("fps")),
            "loop": _as_bool(value("loop")),
            "stamp_delay_s": float(value("stamp_delay_s")),
            "input_image_topic": value("input_image_topic"),
        }])
    description = Node(
        package="robot_state_publisher", executable="robot_state_publisher",
        arguments=[value("description")], output="log",
        condition=IfCondition(LaunchConfiguration("robot_state_publisher")),
        remappings=[("joint_states", "/finger/controller/joints")])
    apriltag = Node(
        package="apriltag_ros", executable="apriltag_node", name="apriltag",
        output="screen", parameters=[tags_config],
        remappings=[("image_rect", "/finger/camera/image_rect"),
                    ("camera_info", "/finger/camera/camera_info"),
                    ("detections", "/finger/tags")])
    estimator = Node(
        package="finger_joints", executable="joint_estimator", output="screen",
        condition=IfCondition(LaunchConfiguration("estimator")),
        parameters=[joints_config, {
            "manifest": value("manifest"),
            "marker_layout": value("marker_layout"),
            "imu_mount": value("imu_mount"),
            "fusion_lag_s": float(value("fusion_lag_s")),
        }])
    viewer = Node(
        package="finger_sim", executable="joint_view", output="screen",
        condition=IfCondition(LaunchConfiguration("estimator")),
        parameters=[{"manifest": value("manifest"),
                     "mode": value("view_mode")}])
    return [camera, description, apriltag, estimator, viewer]


def generate_launch_description():
    share = get_package_share_directory("finger_bringup")
    repo = LaunchConfiguration("repo")
    declared = [
        DeclareLaunchArgument("repo", default_value="/ws"),
        DeclareLaunchArgument("source", default_value="usb",
                              choices=["usb", "jetson", "jetson-tcp", "file", "gst", "ros"]),
        DeclareLaunchArgument("device", default_value="/dev/video0"),
        DeclareLaunchArgument("file", default_value=""),
        DeclareLaunchArgument("gst_pipeline", default_value=""),
        DeclareLaunchArgument(
            "intrinsics", default_value="",
            description="measured finger-camera-intrinsics-1 JSON for internal capture; "
                        "required, no nominal fallback"),
        DeclareLaunchArgument("frame_id", default_value="camera_optical_frame"),
        DeclareLaunchArgument("width", default_value="960"),
        DeclareLaunchArgument("height", default_value="720"),
        DeclareLaunchArgument("fps", default_value="15.0"),
        DeclareLaunchArgument("loop", default_value="true"),
        DeclareLaunchArgument("stamp_delay_s", default_value="0.0",
                              description="explicit constant latency correction, seconds"),
        DeclareLaunchArgument("input_image_topic", default_value="/camera/image_raw",
                              description="raw image topic for source:=ros"),
        DeclareLaunchArgument("marker_layout", default_value="",
                              description="measured marker JSON; empty = manifest markers"),
        DeclareLaunchArgument("fusion_lag_s", default_value="0.20",
                              description="CAD playout lag, seconds"),
        DeclareLaunchArgument("view_mode", default_value="headless",
                              choices=["headless", "image", "window"]),
        DeclareLaunchArgument("camera", default_value="true",
                              description="false = external provider owns image_rect+camera_info"),
        DeclareLaunchArgument("estimator", default_value="false",
                              description="true = CAD estimator + joint_view display; "
                                          "off for the camera/detector provider used by control.launch.py"),
        DeclareLaunchArgument("robot_state_publisher", default_value="true"),
        DeclareLaunchArgument(
            "manifest",
            default_value=PathJoinSubstitution([repo, "simulation/models/manifest.json"])),
        DeclareLaunchArgument(
            "imu_mount",
            default_value=PathJoinSubstitution(
                [repo, "simulation/imu_mount_cad_20261123.json"])),
        DeclareLaunchArgument(
            "description",
            default_value=PathJoinSubstitution([repo, "simulation/models/finger.urdf"])),
        DeclareLaunchArgument("tags_config",
                              default_value=os.path.join(share, "config", "tags36h11.yaml")),
        DeclareLaunchArgument("joints_config",
                              default_value=os.path.join(share, "config", "joints.yaml")),
    ]
    return LaunchDescription(declared + [
        OpaqueFunction(function=_launch_setup),
    ])
