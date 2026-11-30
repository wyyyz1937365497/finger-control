"""Full bench emulator: MuJoCo physics, rendered 36h11 tags, estimator, display.

Use this when neither the ESP32 nor the Jetson is connected. It produces the
same rectified camera pair the real stack produces and runs the same CAD
estimator.

Examples::

  ros2 launch finger_bringup sim.launch.py                 # headless, 36h11
  ros2 launch finger_bringup sim.launch.py view_mode:=image
  ros2 launch finger_bringup sim.launch.py view_mode:=window
  ros2 launch finger_bringup sim.launch.py render3d:=false  # CPU-bound box

The rendered family is always AprilTag 36h11, matching ``tags36h11.yaml``.
"""
import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def _yaml_value(path, node_name, key, default):
    try:
        data = yaml.safe_load(Path(path).read_text()) or {}
    except (OSError, yaml.YAMLError):
        return default
    section = data.get(node_name) or data.get("/**") or {}
    return section.get("ros__parameters", {}).get(key, default)


def _as_bool(value):
    return str(value).strip().lower() in ("1", "true", "yes", "on")


def _launch_setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    tags_config = value("tags_config")
    joints_config = value("joints_config")
    family = _yaml_value(tags_config, "apriltag", "family", "36h11")
    if "36h11" not in family.lower():
        raise RuntimeError(
            f"sim.launch.py renders tag36h11, but tags_config selects {family!r}")

    hardware = Node(
        package="finger_sim", executable="hardware_sim", output="screen",
        parameters=[{"manifest": value("manifest"),
                     "imu_mount": value("imu_mount"),
                     "render3d": _as_bool(value("render3d")),
                     "camera_hz": float(value("camera_hz"))}])
    description = Node(
        package="robot_state_publisher", executable="robot_state_publisher",
        arguments=[value("description")], output="log",
        remappings=[("joint_states", "/finger/controller/joints")])
    apriltag = Node(
        package="apriltag_ros", executable="apriltag_node", name="apriltag",
        output="screen", parameters=[tags_config],
        remappings=[("image_rect", "/finger/camera/image_rect"),
                    ("camera_info", "/finger/camera/camera_info"),
                    ("detections", "/finger/tags")])
    estimator = Node(
        package="finger_joints", executable="joint_estimator", output="screen",
        parameters=[joints_config, {
            "manifest": value("manifest"),
            "marker_layout": value("marker_layout"),
            "imu_mount": value("imu_mount"),
            "fusion_lag_s": float(value("fusion_lag_s")),
        }])
    trajectory = Node(package="finger_sim", executable="joint_trajectory", output="screen")
    accuracy = Node(package="finger_sim", executable="joint_accuracy", output="screen")
    viewer = Node(
        package="finger_sim", executable="joint_view", output="screen",
        parameters=[{"manifest": value("manifest"),
                     "mode": value("view_mode")}])
    return [hardware, description, apriltag, estimator, trajectory, accuracy, viewer]


def generate_launch_description():
    share = get_package_share_directory("finger_bringup")
    repo = LaunchConfiguration("repo")
    declared = [
        DeclareLaunchArgument("repo", default_value="/ws"),
        DeclareLaunchArgument("view_mode", default_value="headless",
                              choices=["headless", "image", "window"]),
        DeclareLaunchArgument("render3d", default_value="true"),
        DeclareLaunchArgument("camera_hz", default_value="10.0"),
        DeclareLaunchArgument("marker_layout", default_value="",
                              description="calibrated marker JSON; empty = manifest markers"),
        DeclareLaunchArgument("fusion_lag_s", default_value="0.20"),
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
