"""MuJoCo simulation experiment stack for sequential one-way pose control.

Runs the full closed loop in MuJoCo with NO physical hardware connected:

* ``hardware_sim`` (MuJoCo physics, 100 Hz IMUs, rendered 36h11 AprilTags,
  per-joint firmware-style drive/release/watchdog on ``/finger/sim/*``)
* ``apriltag_ros`` (36h11 tag corner detector on ``/finger/tags``)
* four ``finger_joints joint_controller`` nodes calibrated from the CAD
  manifest + IMU mounts (strict one-way pass, release on arrival/overshoot,
  motor output restricted exclusively to ``/finger/sim/motor/J1..J4``)
* one ``finger_joints pose_controller`` node in ``--sim`` mode (sequential
  ``J1 -> J2 -> J3 -> J4`` dispatch, arm/stop restricted exclusively to
  ``/finger/sim/arm`` and ``/finger/sim/stop``)
* ``joint_view`` + ``robot_state_publisher`` displaying ``/finger/pose/state``

Safety boundary: no node in this launch publishes on ``/finger/motor/J1..J4``,
``/finger/arm``, or calls ``/finger/stop``.

Examples::

  # Headless (e.g. CI / automated experiments)
  ros2 launch finger_bringup sim_control.launch.py

  # CPU-bound host without 3D mesh rendering (projected tags still active)
  ros2 launch finger_bringup sim_control.launch.py render3d:=false

  # Visual mode (Foxglove image stream or interactive MuJoCo viewer window)
  ros2 launch finger_bringup sim_control.launch.py view_mode:=image
  ros2 launch finger_bringup sim_control.launch.py view_mode:=window

Then send a target pose from another terminal::

  ros2 topic pub --once /finger/pose/target \\
    std_msgs/msg/Float64MultiArray '{data: [20.0, 10.0, 30.0, 15.0]}'
"""
import json
from math import degrees, isfinite
import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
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


def _fmt(value):
    return f"{value:.12g}"


def _parse_travel(name, raw):
    text = raw.strip()
    if not text:
        return None
    fields = text.split()
    if len(fields) != 2:
        raise RuntimeError(
            f"{name}:={raw!r} must be one quoted 'LOW HIGH' pair of degrees")
    try:
        low, high = (float(field) for field in fields)
    except ValueError as exc:
        raise RuntimeError(
            f"{name}:={raw!r} has non-numeric travel endpoints") from exc
    if not (isfinite(low) and isfinite(high) and -170 < low <= 0 <= high < 170 and low < high):
        raise RuntimeError(
            f"{name}:={raw!r} must satisfy -170 < LOW <= 0 <= HIGH < 170 with LOW < HIGH")
    return low, high


def _load_json_object(path: Path):
    if not path.is_file():
        raise RuntimeError(f"required JSON input is missing: {path}")
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise RuntimeError(f"required JSON input is unreadable: {path}: {exc}") from exc
    if not isinstance(data, dict):
        raise RuntimeError(f"required JSON input is not a JSON object: {path}")
    return data


def _launch_setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    tags_config = value("tags_config")
    family = _yaml_value(tags_config, "apriltag", "family", "36h11")
    if "36h11" not in family.lower():
        raise RuntimeError(
            f"sim_control.launch.py renders tag36h11, but tags_config selects {family!r}")

    manifest_path = Path(value("manifest")).expanduser()
    imu_mount_path = Path(value("imu_mount")).expanduser()
    manifest = _load_json_object(manifest_path)
    _load_json_object(imu_mount_path)

    manifest_ranges = {}
    for joint in manifest.get("joints", []):
        name = str(joint.get("name", ""))
        if name.startswith("J") and name[1:].isdigit():
            lo, hi = joint["range_rad"]
            manifest_ranges[int(name[1:])] = (degrees(float(lo)), degrees(float(hi)))

    travel = {}
    for joint in (1, 2, 3, 4):
        override = _parse_travel(f"j{joint}_travel_deg", value(f"j{joint}_travel_deg"))
        if override is not None:
            travel[joint] = override
        elif joint in manifest_ranges:
            travel[joint] = manifest_ranges[joint]
        else:
            raise RuntimeError(f"manifest missing range_rad for J{joint}")

    tolerance_deg = float(value("tolerance_deg"))
    move_timeout_s = float(value("move_timeout_s"))

    hardware = Node(
        package="finger_sim", executable="hardware_sim", output="screen",
        parameters=[{
            "manifest": str(manifest_path),
            "imu_mount": str(imu_mount_path),
            "render3d": _as_bool(value("render3d")),
            "camera_hz": float(value("camera_hz")),
            "per_joint_mode": True,
            "motor_torque_limit": float(value("motor_torque_limit")),
            "joint_frictionloss": float(value("joint_frictionloss")),
            "loose_shaft_coast_s": float(value("loose_shaft_coast_s")),
            "stall_joint": int(value("stall_joint")),
        }])

    apriltag = Node(
        package="apriltag_ros", executable="apriltag_node", name="apriltag",
        output="screen", parameters=[tags_config],
        remappings=[("image_rect", "/finger/camera/image_rect"),
                    ("camera_info", "/finger/camera/camera_info"),
                    ("detections", "/finger/tags")])

    joint_nodes = []
    for joint in (1, 2, 3, 4):
        lo, hi = travel[joint]
        joint_nodes.append(Node(
            package="finger_joints", executable="joint_controller",
            arguments=[
                "--joint", str(joint),
                "--sim-manifest", str(manifest_path),
                "--imu-mount", str(imu_mount_path),
                "--verified-travel-deg", _fmt(lo), _fmt(hi),
                "--tolerance-deg", _fmt(tolerance_deg),
            ],
            output="screen"))

    pose_arguments = [
        "--sim",
        "--manifest", str(manifest_path),
        "--move-timeout", _fmt(move_timeout_s),
    ]
    for joint in (1, 2, 3, 4):
        lo, hi = travel[joint]
        pose_arguments += ["--travel-deg", str(joint), _fmt(lo), _fmt(hi)]
    pose = Node(
        package="finger_joints", executable="pose_controller",
        arguments=pose_arguments, output="screen")

    viewer = Node(
        package="finger_sim", executable="joint_view", output="screen",
        parameters=[{
            "manifest": str(manifest_path),
            "mode": value("view_mode"),
        }],
        remappings=[("/finger/joints", "/finger/pose/state")])

    description = Node(
        package="robot_state_publisher", executable="robot_state_publisher",
        arguments=[value("description")], output="log",
        remappings=[("joint_states", "/finger/controller/joints")])

    return [hardware, apriltag, *joint_nodes, pose, viewer, description]


def generate_launch_description():
    share = get_package_share_directory("finger_bringup")
    repo = LaunchConfiguration("repo")
    declared = [
        DeclareLaunchArgument("repo", default_value="/ws"),
        DeclareLaunchArgument("view_mode", default_value="headless",
                              choices=["headless", "image", "window"]),
        DeclareLaunchArgument("render3d", default_value="true"),
        DeclareLaunchArgument("camera_hz", default_value="10.0"),
        DeclareLaunchArgument("tolerance_deg", default_value="2.5"),
        DeclareLaunchArgument("move_timeout_s", default_value="20.0"),
        DeclareLaunchArgument("motor_torque_limit", default_value="0.015",
                              description="sim actuator torque cap (N*m) in per-joint mode"),
        DeclareLaunchArgument("joint_frictionloss", default_value="0.03",
                              description="passive gearbox dry friction (N*m) holding released joints"),
        DeclareLaunchArgument("loose_shaft_coast_s", default_value="0.0",
                              description="sim post-release coast duration (s) to emulate loose shafts"),
        DeclareLaunchArgument("stall_joint", default_value="0",
                              description="0=none, 1..4 locks that simulated joint actuator for timeout tests"),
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
    ]
    for joint in (1, 2, 3, 4):
        declared.append(DeclareLaunchArgument(
            f"j{joint}_travel_deg", default_value="",
            description=f"optional J{joint} sim travel override as 'LOW HIGH' degrees (default: manifest range)"))
    return LaunchDescription(declared + [OpaqueFunction(function=_launch_setup)])
