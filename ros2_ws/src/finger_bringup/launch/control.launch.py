"""Dedicated supervised joint-control launch for the fixed-upstream bench.

This launch starts only the host-side control plane:

* one ``finger_joints joint_controller`` node per joint, each with its own
  tracked zero/pulse calibration, estimator, EKF and bounded feedback
  controller;
* one ``finger_joints pose_controller`` node that accepts one absolute group
  goal, validates it against the configured verified bench travel, and routes
  one stamped ``JointState`` setpoint to the four independent joint nodes.

It does not start the camera, the detector, the estimator display, the
micro-ROS agent or any firmware. Run an existing camera/vision provider in a
separate session; the control nodes consume the already-defined topics
``/finger/camera/camera_info``, ``/finger/tags``, ``/finger/imu/link1..4``,
``/finger/motors/state``, ``/finger/motors/armed`` and
``/finger/motors/fault``. No topic is remapped here.

Every node defaults to read-only estimation. ``bench_motors:=true`` opts in
to the operator's recorded travel on this rig. An explicit
``jN_travel_deg:="LOW HIGH"`` overrides the recorded range for that axis, or
enables just that axis if the bench preset is off. The recorded calibration
files themselves do not establish mechanical stops or combined clearance.

Examples::

  # Read-only estimates for all four joints (no motor publishers exist).
  ros2 launch finger_bringup control.launch.py

  # Enable checked travel on J3 only; J1, J2 and J4 remain read-only.
  # Pose entries for disabled axes must be NaN (release), not degrees.
  # Set the variables from the endpoints checked by hand for this rig.
  read -r J3_LOW J3_HIGH
  ros2 launch finger_bringup control.launch.py \\
      j3_travel_deg:="$J3_LOW $J3_HIGH"

  # Two axes. The value is one quoted argument: "LOW HIGH", never two.
  read -r J1_LOW J1_HIGH
  read -r J2_LOW J2_HIGH
  ros2 launch finger_bringup control.launch.py \\
      j1_travel_deg:="$J1_LOW $J1_HIGH" \\
      j2_travel_deg:="$J2_LOW $J2_HIGH"

  # Calibration root other than the tracked version.
  ros2 launch finger_bringup control.launch.py \\
      repo:=/ws ref:=/ws/ros2_ws/calibration/other-version

Motor control needs ``RMW_IMPLEMENTATION=rmw_fastrtps_cpp`` in every session
that shares these topics, so the firmware STOP service gets a reply. Launching
with travel while another RMW is selected fails during preflight, before any
node is spawned. Without travel the launch is read-only and has no such
requirement.

The four calibration sets are fixed by the recorded bench evidence and are
now tracked, so they survive a clean checkout; this launch only checks that
they exist and parse as JSON before spawning nodes:

* J1: ``<ref>/j1/zero.json`` and ``<ref>/j1/pulse-{fwd,rev}.json``
* J2: ``<ref>/j2/zero.json`` and ``<ref>/j2/pulse-{fwd,rev}.json``
* J3: ``<ref>/j3/zero.json`` and ``<ref>/j3/pulse-{fwd,rev}.json``
* J4: ``<ref>/j4/zero.json`` and ``<ref>/j4/pulse-{fwd,rev,big-fwd}.json``

``ref`` defaults to ``<repo>/ros2_ws/calibration/2026-11-30``, the tracked
projection of the AprilTag zero capture and its confirmed STOP pulses. It does
not point at the current camera stream. Neither the zero nor the pulse files
are measured against this boot; they are the recorded calibration evidence.
The version directory's ``manifest.json`` and ``README.md`` map every tracked
file back to the ignored capture and record the copied fields. Pass ``ref`` to
run a different tracked version without editing this launch.

``manifest`` defaults to ``<repo>/simulation/models/manifest.json``. The
control plane reads only the ordered J1–J4 hinge names from it, so its joint
list matches the existing pose topics; its topics and status carry that joint
list only. The standalone simulator and the joint display keep their own use
of the same manifest in their own launches. The launch checks only that the
manifest exists and parses as a JSON object, exactly like the calibration
inputs.
"""
import json
import os
from math import isfinite
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node

CALIBRATION = "ros2_ws/calibration/2026-11-30"
REQUIRED_RMW = "rmw_fastrtps_cpp"
BENCH_TRAVEL = {1: (-90, 90), 2: (-10, 30), 3: (0, 90), 4: (-90, 90)}


def _calibrations(ref):
    """Return the tracked (zero, trials) pair for each joint."""
    return {
        1: (ref / "j1/zero.json",
            [ref / "j1/pulse-fwd.json",
             ref / "j1/pulse-rev.json"]),
        2: (ref / "j2/zero.json",
            [ref / "j2/pulse-fwd.json",
             ref / "j2/pulse-rev.json"]),
        3: (ref / "j3/zero.json",
            [ref / "j3/pulse-fwd.json",
             ref / "j3/pulse-rev.json"]),
        4: (ref / "j4/zero.json",
            [ref / "j4/pulse-fwd.json",
             ref / "j4/pulse-rev.json",
             ref / "j4/pulse-big-fwd.json"]),
    }


def _parse_travel(name, raw):
    """Parse one ``"LOW HIGH"`` launch argument; empty means read-only."""
    text = raw.strip()
    if not text:
        return None
    fields = text.split()
    if len(fields) != 2:
        raise RuntimeError(
            f"{name}:={raw!r} must be one quoted 'LOW HIGH' pair of degrees; "
            "leave it empty to keep the axis read-only")
    try:
        low, high = (float(field) for field in fields)
    except ValueError as exc:
        raise RuntimeError(
            f"{name}:={raw!r} has non-numeric travel endpoints") from exc
    if not (isfinite(low) and isfinite(high)):
        raise RuntimeError(f"{name}:={raw!r} needs finite travel endpoints")
    # This mirrors the interval guard in both nodes. It is not a mechanical
    # limit for any axis: it only rejects a nonsensical or non-zero-crossing
    # interval before the node would reject it.
    if not (-170 < low <= 0 <= high < 170 and low < high):
        raise RuntimeError(
            f"{name}:={raw!r} must be an increasing finite interval in degrees "
            "that contains mechanical zero: -170 < LOW <= 0 <= HIGH < 170")
    return low, high


def _preflight(paths):
    """Fail the launch before spawning anything when an input is unusable."""
    for path in paths:
        if not path.is_file():
            raise RuntimeError(f"required JSON input is missing: {path}")
        try:
            with path.open("r", encoding="utf-8") as stream:
                value = json.load(stream)
        except (OSError, ValueError) as exc:
            raise RuntimeError(
                f"required JSON input is unreadable: {path}: {exc}") from exc
        if not isinstance(value, dict):
            raise RuntimeError(
                f"required JSON input is not a JSON object: {path}")


def _fmt(value):
    """Format a degree value without exponent surprises for argparse."""
    return f"{value:.12g}"


def _launch_setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    repo = Path(value("repo")).expanduser()
    ref = Path(value("ref")).expanduser()
    manifest = Path(value("manifest")).expanduser()
    bench = value("bench_motors") == "true"
    travel = {
        joint: (_parse_travel(f"j{joint}_travel_deg", value(f"j{joint}_travel_deg"))
                or (BENCH_TRAVEL[joint] if bench else None))
        for joint in (1, 2, 3, 4)
    }
    calibrations = _calibrations(ref)
    _preflight([
        path
        for zero, trials in calibrations.values()
        for path in (zero, *trials)
    ] + [manifest])

    actuating = [joint for joint, interval in travel.items() if interval is not None]
    if actuating and os.environ.get("RMW_IMPLEMENTATION") != REQUIRED_RMW:
        raise RuntimeError(
            "motor control needs Fast DDS for the firmware STOP service: "
            f"export RMW_IMPLEMENTATION={REQUIRED_RMW} in every session "
            "(current environment: "
            f"{os.environ.get('RMW_IMPLEMENTATION', '<unset>')}); "
            "leave bench_motors false and omit all travel overrides for read-only estimation")

    nodes = []
    for joint in (1, 2, 3, 4):
        zero, trials = calibrations[joint]
        arguments = ["--joint", str(joint), "--zero", str(zero)]
        for trial in trials:
            arguments += ["--trial", str(trial)]
        interval = travel[joint]
        if interval is not None:
            arguments += ["--verified-travel-deg",
                          _fmt(interval[0]), _fmt(interval[1])]
        nodes.append(Node(
            package="finger_joints", executable="joint_controller",
            arguments=arguments, output="screen",
            respawn=True, respawn_delay=2.0))

    pose_arguments = ["--manifest", str(manifest)]
    for joint, interval in travel.items():
        if interval is not None:
            pose_arguments += ["--travel-deg", str(joint),
                               _fmt(interval[0]), _fmt(interval[1])]
    nodes.append(Node(
        package="finger_joints", executable="pose_controller",
        arguments=pose_arguments, output="screen",
        respawn=True, respawn_delay=2.0))
    return nodes


def generate_launch_description():
    repo = LaunchConfiguration("repo")
    declared = [
        DeclareLaunchArgument(
            "repo", default_value="/ws",
            description="repository root visible inside the ROS container"),
        DeclareLaunchArgument(
            "ref",
            default_value=PathJoinSubstitution([repo, CALIBRATION]),
            description="tracked zero/pulse calibration directory"),
        DeclareLaunchArgument(
            "manifest",
            default_value=PathJoinSubstitution(
                [repo, "simulation/models/manifest.json"]),
            description=(
                "manifest supplying the ordered J1..J4 hinge names")),
        DeclareLaunchArgument(
            "bench_motors", default_value="false", choices=["false", "true"],
            description="opt in to the operator-confirmed travel for all four bench axes"),
    ]
    for joint in (1, 2, 3, 4):
        declared.append(DeclareLaunchArgument(
            f"j{joint}_travel_deg", default_value="",
            description=(
                f"independently checked J{joint} free travel as one quoted "
                "'LOW HIGH' pair in FWD-positive degrees; empty = use bench preset if enabled")))
    return LaunchDescription(declared + [OpaqueFunction(function=_launch_setup)])
