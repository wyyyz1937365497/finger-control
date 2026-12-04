# Bench bring-up (real hardware)

This page is the real-hardware control path: one camera/vision provider session,
the ESP32-S3 IMUs and motors over micro-ROS, and the supervised
`control.launch.py` with four independent joint controllers and one pose
dispatcher. The simulated bench and its acceptance test are in `README.md`;
they need no hardware. These commands reproduce the documented setup, not a
claim that a fresh physical run has passed.

## 1. What runs where

```
camera/vision provider (separate session)          firmware / micro-ROS agent
  /finger/camera/image_rect + camera_info            /finger/imu/link1..4
  /finger/tags                                       /finger/motors/state
            │                                        /finger/motors/armed,fault
            │                                        /finger/stop (service)
            ▼                                                 │
  control.launch.py                                           │
    j1_controller … j4_controller  ── /finger/motor/J1..J4 ──┘
      /finger/jN/estimate, /finger/jN/diagnostics, /finger/jN/target_status
    pose_controller
      /finger/pose/target, /finger/pose/stop, /finger/pose/status,
      /finger/pose/result (last terminal, transient-local)
      /finger/pose/setpoint (J1..J4 radians, stamped command ID)
```

`control.launch.py` starts only the host-side control plane. It does not start
the camera, AprilTag detector, estimator display, micro-ROS agent or firmware,
and it applies no ROS remappings. The camera/vision provider runs unchanged in
a separate session and publishes the existing contract topics.

Each `joint_controller` owns one calibrated estimator, one EKF and one bounded
feedback controller, and reads only that joint's calibration. The four axes are
independent: one axis can be read-only while another has checked travel
enabled. `pose_controller` owns no motor interface; it routes one absolute
group goal as a stamped `JointState` setpoint to the joint nodes.

## 2. Build the host workspace

The host is Arch with ROS 2 Jazzy in the `finger-ros` container. The container
uses host networking and bind-mounts the repository at `/ws`.

```bash
cd ros2_ws
docker compose up -d ros agent
docker exec -it finger-ros bash -lc '/ws/ros2_ws/build.sh'
```

The entrypoint starts no ROS nodes. Use the same `ROS_DOMAIN_ID` (default
**42**) on the container, micro-ROS agent and firmware. Use the same
`RMW_IMPLEMENTATION` in every ROS session: the default container value is
Cyclone DDS, but motor control needs Fast DDS so the firmware's `/finger/stop`
Trigger receives a reply. The control launch checks this before spawning
actuating nodes. Read-only estimation has no such requirement, but mixing RMW
implementations between the camera provider and control session can hide
topics and services.

The ESP32 does one NTP sync per boot; it does not fake or re-sync time. Keep
the host on NTP. A drifted ESP32 clock makes samples stale/future and the
estimators reject them.

## 3. Firmware and micro-ROS agent

The firmware project is `firmware/microros_esp32s3/`; configuration (WiFi,
agent address, domain, NTP, IMU mapping, motor mapping, direction signs,
dead-reckoned speed) is in its `include/config.h`. Motor mapping is
operator-confirmed M4=J1, M1=J2, M3=J3, M2=J4; the remaining values are
placeholders until measured.

The local machine has no ESP32 toolchain. Use the existing remote build helper
over SSH/rsync, then fetch and verify the artifacts:

```bash
python3 tools/fingerctl.py remote-build \
  --project firmware/microros_esp32s3

python3 tools/fingerctl.py fetch \
  --project firmware/microros_esp32s3 \
  --artifacts-dir artifacts/esp32s3_n16r8
```

Override the remote location with `--remote-dir` when the remote checkout is
elsewhere. `remote-build` syncs and builds over the existing SSH path; `fetch`
downloads only a successful, checksummed build. Neither command arms a motor
or flashes a board; flashing and arming remain explicit operator actions.

Start the agent:

```bash
./agent.sh start
./agent.sh status
```

Firmware behavior the host relies on:

- It boots **disarmed** and never arms itself. `/finger/arm`
  (`std_msgs/Bool`) with `true` is the explicit arm request; it is refused
  while the NTP clock is invalid or the fault latch is set. `false` stops and
  disarms. `/finger/stop` (`std_srvs/Trigger`) stops immediately and drops the
  arm latch. The host pose node is the only automatic caller: for a validated
  group goal it publishes one `true` while disarmed, waits for fresh
  `armed=true` and `fault=false`, then dispatches. Boot, launch startup, host
  restart and agent reconnect never arm, revive a pending goal or replay an
  old target.
- `/finger/motor/J1..J4` are four independent reliable `Float64` channels in
  absolute motor-model radians. A NaN releases only that axis. Infinities
  (and doubles that cannot be represented as float) are rejected without
  changing the axis. Each axis has its own **150 ms receipt watchdog**: missing
  messages release only that axis and leave the arm latch and other axes
  untouched. Commands are ignored unless armed.
- `/finger/motors/state` is a 20 Hz dead-reckoned model, not pose feedback.
  `/finger/motors/armed` and `/finger/motors/fault` are best-effort state
  reports. The firmware has no invented degree limits in that model; it follows
  finite targets, so the host's checked travel is the only software travel
  bound.
- `/finger/imu/link1..4` carry Unix stamps in `linkN_imu`. Consumers order by
  stamp, never by arrival order.

Check the read-only status flags with best-effort QoS:

```bash
ros2 topic echo --once /finger/motors/armed --qos-reliability best_effort
ros2 topic echo --once /finger/motors/fault --qos-reliability best_effort
```

Do not arm merely to test the launch. The default control launch is read-only.

## 4. Camera and vision provider (separate session)

Run the existing camera path exactly as before. `control.launch.py` does not
change it, start it, or remap its topics. The provider must publish:

- `/finger/camera/image_rect` and a matching `/finger/camera/camera_info`
  (identical `header.stamp`, `camera_optical_frame`);
- `/finger/tags` (`apriltag_msgs/AprilTagDetectionArray`) from apriltag_ros;
- whichever IMU topics the firmware/agent already provides.

USB camera with a measured profile for that camera and resolution:

```bash
docker exec -it finger-ros bash -lc '
  export ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  source /ws/ros2_ws/install/setup.bash
  ros2 launch finger_bringup real.launch.py \
    source:=usb device:=/dev/video0 \
    intrinsics:=/ws/<measured-usb-camera-profile>.json'
```

Existing Jetson camera over the existing SSH tunnel. The
`--half-resolution` mode keeps the full sensor field of view and halves both
dimensions on the Jetson:

```bash
JETSON_IP=192.168.123.27  # observed; replace with the current LAN address
scp simulation/scripts/stream_jetson.sh "wyyyz@$JETSON_IP:~/stream_jetson.sh"
ssh -tt -L 127.0.0.1:18081:127.0.0.1:8081 "wyyyz@$JETSON_IP" \
  'bash ~/stream_jetson.sh --half-resolution'

# Another shell in the host-networked ROS container:
docker exec -it finger-ros bash -lc '
  export ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  source /ws/ros2_ws/install/setup.bash
  ros2 launch finger_bringup real.launch.py \
    source:=jetson-tcp device:=127.0.0.1:18081 fps:=8.0 fusion_lag_s:=0.35 \
    intrinsics:=/ws/ros2_ws/calibration/2026-11-30/camera-jetson-1632x1232.json'
```

`intrinsics` must be measured for the actual camera and resolution. The
tracked `ros2_ws/calibration/2026-11-30/camera-jetson-1632x1232.json` is the
current measured Jetson profile. If an external provider already publishes the
rectified pair and AprilTag detections, keep using it; do not add remappings
to fit this launch. Keep one provider per topic: stop the old one before
starting another.

## 5. Start the supervised control launch

Terminal B, with the same domain and RMW as terminal A:

```bash
docker exec -it finger-ros bash -lc '
  export ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  source /ws/ros2_ws/install/setup.bash
  ros2 launch finger_bringup control.launch.py'
```

This starts four `joint_controller` processes and one `pose_controller`, all
with `respawn=True` (2 s delay). The default is read-only. On the calibrated
bench, `bench_motors:=true` enables the operator-confirmed ranges below.
A read-only joint creates no `/finger/motor/JN` publisher, and
`pose_controller` rejects every finite pose entry for it.

Launch arguments:

| argument | default | meaning |
|---|---|---|
| `repo` | `/ws` | repository root inside the container |
| `ref` | `<repo>/ros2_ws/calibration/2026-11-30` | tracked zero/trial directory |
| `manifest` | `<repo>/simulation/models/manifest.json` | ordered J1..J4 hinge names |
| `bench_motors` | `false` | `true`: measured bench travel on all four axes; still requires fresh armed/fault confirmation |
| `j1_travel_deg` | empty | J1 checked travel as one quoted `"LOW HIGH"` pair |
| `j2_travel_deg` | empty | J2 checked travel, same form |
| `j3_travel_deg` | empty | J3 checked travel, same form |
| `j4_travel_deg` | empty | J4 checked travel, same form |

The travel value is one argument, not two. Read the endpoints you checked by
hand into shell variables first, then quote the expansion so the space stays
inside one launch argument. Overrides replace the preset for that axis:

```bash
# One axis; the two numbers come from the hand check on this rig.
read -r J2_LOW J2_HIGH
ros2 launch finger_bringup control.launch.py \
  j2_travel_deg:="$J2_LOW $J2_HIGH"

# Two axes; J1 and J4 stay read-only.
read -r J3_LOW J3_HIGH
read -r J4_LOW J4_HIGH
ros2 launch finger_bringup control.launch.py \
  j3_travel_deg:="$J3_LOW $J3_HIGH" \
  j4_travel_deg:="$J4_LOW $J4_HIGH"
```

For every enabled axis the launch passes `--verified-travel-deg LOW HIGH` to
that joint controller and one `--travel-deg N LOW HIGH` to
`pose_controller`. Axes not listed are absent from both; pose NaN entries for
them still release/hold the axis as usual.

Preflight runs before any node is spawned. It checks every required archive
exists and parses as a JSON object, then fails the whole launch with the
offending path. It also refuses actuating travel unless
`RMW_IMPLEMENTATION=rmw_fastrtps_cpp` is set. Fix the path/environment; do not
bypass the check.

## 6. Calibration sources

The default `ref` is the tracked, versioned bench calibration
`ros2_ws/calibration/2026-11-30`, not an ignored capture. Its `manifest.json`
and `README.md` list the source capture path and SHA-256 for every file.

| joint | zero | signed trials |
|---|---|---|
| J1 | `<ref>/j1/zero.json` | `<ref>/j1/pulse-fwd.json`, `<ref>/j1/pulse-rev.json` |
| J2 | `<ref>/j2/zero.json` | `<ref>/j2/pulse-fwd.json`, `<ref>/j2/pulse-rev.json` |
| J3 | `<ref>/j3/zero.json` | `<ref>/j3/pulse-fwd.json`, `<ref>/j3/pulse-rev.json` |
| J4 | `<ref>/j4/zero.json` | `<ref>/j4/pulse-fwd.json`, `<ref>/j4/pulse-rev.json`, `<ref>/j4/pulse-big-fwd.json` |

These files establish the camera intrinsics, IMU biases, gravity reference and
signed hinge axes used by the estimators. They are recorded evidence, not a
fresh measurement of the rig at this boot, and they do not establish mechanical
stops.

To use another versioned directory, point `ref` at it:

```bash
ros2 launch finger_bringup control.launch.py \
  repo:=/ws ref:=/ws/ros2_ws/calibration/<version>
```

## 7. Estimate contract and optical fallback

Every `jN_controller` runs a steady 50 Hz timer and always publishes
`/finger/jN/estimate` (`sensor_msgs/JointState`, one name `JN`):

- `position[0]` is finite when a usable source exists; otherwise it is NaN.
- `header.stamp` is the real source stamp: the 50 Hz playout target for the
  fused gyro branch, or the optical frame stamp for an optical-only sample.
- `velocity[0]` is finite only for the fused branch; optical-only output uses
  NaN velocity because the archived gyro calibration does not apply while the
  upstream joint moves.
- `/finger/jN/diagnostics` carries `estimate_source` and the detailed
  vision/EKF values. The status identifies `optical only`,
  `gyro prediction only`, or `no valid estimate`.

Source precedence is deliberate:

1. **fused** — the parent IMU is fresh and quiet, the EKF has a recent optical
   correction, and the child gyro branch is fresh. Only this branch propagates
   the archived gyro calibration.
2. **optical** — when the upstream joint moves (or its IMU is stale), the gyro
   branch is reset/not propagated, but a recent adjacent-tag observation is
   still a valid independent hinge angle. The node publishes that optical
   angle stamped at the camera frame. It remains available while the raw
   optical frame is at most 0.4 s old (the 0.65 s motion gate minus the 0.25 s
   playout), so an axis stays observable while its parent moves.
3. **unavailable** — no fresh gyro chain and no fresh optical frame. The node
   still publishes at 50 Hz, with NaN position and diagnostics marked stale.

The feedback controller never drives from an unavailable or stale value. It
also refuses to drive if the fused EKF and raw optical angle disagree by more
than 12°, or if the optical sample is older than 0.65 s. Those gates are
separate from the firmware watchdog.

## 8. Pose command

Motion uses one absolute group command, not offsets from the current pose.
The firmware boots disarmed and never arms itself. Send the group goal while
disarmed and the pose node validates it first, publishes one `/finger/arm`
(`std_msgs/Bool`, `true`) once an arm subscriber is matched, and reports
`arming`; it dispatches only after fresh `armed=true` and `fault=false` status,
reporting `accepted`. It never arms at boot, after a host restart or after an
agent reconnect, and a pending goal expires after about 3 s without reviving.
Start the control launch with `bench_motors:=true`, or with each commanded
axis's independently checked travel override, so every finite target has a
calibrated travel bound. Do not guess travel endpoints.

With the control launch running, in an SSH session into the container with the
workspace sourced and the same domain/RMW, send exactly one absolute goal:

```bash
ros2 topic pub --once /finger/pose/target \
  std_msgs/msg/Float64MultiArray '{data: [30.0, 0.0, 30.0, 30.0]}'
```

The four values are absolute FWD-positive degrees in J1–J4 order, not relative
offsets. A `publishing #1` line confirms DDS delivery, not acceptance.
`accepted` means validation passed and the group setpoint was dispatched; a
completed move is reported only after each requested axis returns `reached`
with the matching command ID. NaN skips and releases that axis; a finite entry
is rejected unless that axis has checked travel and the value is inside it.
The pose node accepts the group once and executes the requested axes
sequentially in `J1 → J2 → J3 → J4` order: at any moment `/finger/pose/setpoint`
carries a finite target for only the currently active axis (and `NaN` for
skipped, completed, and queued axes), renewed at 20 Hz under one command ID.
Each joint controller runs a strict one-way feedback pass—locking its initial
direction of travel, stepping only in that direction from fresh feedback, and
immediately releasing the motor upon entering tolerance or crossing past the
target without ever reversing or holding. When the active axis reports `reached`
with the matching command ID, the pose node advances to the next requested axis
and resets the per-axis timeout; if an axis times out or is interrupted, the
whole pose finishes as `incomplete` or `interrupted` and releases without
advancing to later axes. A later command, including the same angles after drift
or a re-arm, is evaluated from the newest measured angles.

Monitor `/finger/pose/status` and `/finger/jN/target_status` JSON to inspect
`arming`, `accepted`, `released`, `tracking`, `reached`, `interrupted` or
`rejected` and the per-axis matching `command_id`. Status is for inspection
only, not a handshake for sequencing further motion; there is no
motion-sequencing script. Completion requires each requested axis to report
`reached` with the command ID from the current setpoint stamp.

The pose node keeps the last terminal disposition on `/finger/pose/result`
(`std_msgs/String`, reliable, transient-local). Only `rejected`, `reached`,
`interrupted`, `incomplete` and `released` are published there; `arming`,
`accepted` and `tracking` never replace it. A late subscriber can read the
outcome after the operation:

```bash
ros2 topic echo --once /finger/pose/result std_msgs/msg/String \
  --qos-durability transient_local
```

The record uses the same base keys as status: `state`, `message`, `target_deg`
and `results` (J1–J4). A rejected pending arm carries the requested
`target_deg`: each requested axis has `results[J].state == "not_dispatched"`
with its contemporaneous `estimate_deg` and `error_deg`, while a NaN axis is
`"skipped"`. A dispatched result carries the command ID; an `incomplete`
result marks each remaining axis `"blocked"` and includes its diagnostic
`reason`. Only a matching command ID counts, and `blocked` never counts as
`reached`.

A paused joint reports the change once on `/finger/jN/target_status`:
`{"joint": "JN", "state": "blocked", "command_id": ..., "message": "...",
"estimate_deg": ...}` (`estimate_deg` only when known). The next
`{"state": "resumed"}` clears that reason; updates are sent on change only,
not periodically. Group status and result keep blocked reasons separate from
`reached`/`skipped`, and completion still requires every requested axis to
report `reached` with the matching command ID.

`/finger/pose/state` (`sensor_msgs/JointState`) reports the latest measured
J1–J4 angles in radians, `NaN` for a stale axis. `/finger/pose/status`
includes `start_deg` and `delta_deg` only when every requested axis has fresh
feedback. The control plane exposes that joint list only, and the checked
physical ranges remain authoritative. `control.launch.py` reads just the
ordered J1–J4 hinge names from its manifest; the standalone simulator keeps
its own model in its own launch. Before requesting arm or dispatching, the
pose node needs a fresh estimated angle for every requested axis; axes skipped
with NaN do not block the active ones.

Finishing, a move timeout, disarm, fault or lost feedback releases the group
and never requests firmware STOP. Only an explicit `/finger/pose/stop`
(`std_msgs/Bool`, `true`) releases all four axes and calls `/finger/stop`; if
the service is unavailable the release still happens and status says the STOP
was unconfirmed. A manual STOP or an all-NaN release also drops any pending
arm request. The firmware's 150 ms per-axis watchdog remains the backstop.

Each enabled joint runs a 20 Hz bounded feedback step and publishes on
`/finger/motor/JN` (`Float64`, reliable, absolute motor-model radians). It
publishes only while driving; at arrival or when feedback becomes unusable it
sends a final NaN release if it had been driving, then stops publishing.
Stopping publication is not a STOP and does not change the arm latch. Direct
writes to `/finger/motor/JN` remain an operator escape hatch: NaN releases
exactly that axis, infinities are rejected, and a missing message stops only
that axis. Arming, fault and STOP latches stay firmware-owned: the pose node
requests arm for one validated goal but cannot bypass a fault or STOP.

## 9. Operator sequence and limits

1. Build the workspace and start the agent/firmware. Confirm the firmware is
   disarmed and `/finger/motors/state` is publishing.
2. Start the camera/vision provider in terminal A and confirm the camera pair,
   `/finger/tags` and all four IMU streams.
3. Start `control.launch.py` with no travel. Confirm four estimates and
   diagnostics. Keep motor power off or the firmware disarmed.
4. Verify the path has sufficient clearance on this rig. Use the recorded
   bench travel with `bench_motors:=true` or pass measured overrides.
5. Keep `/finger/pose/stop` or the firmware STOP service immediately
   available. Send one validated group goal; the pose node requests arm once
   and reports `arming` until fresh armed/fault confirmation, then `accepted`.
   A rejected or expired goal is not retried: fix the cause and send a new
   goal.

Limits and stale claims:

- Bench travel in FWD-positive degrees: J1 −90..90, J2 −10..30, J3 0..90,
  J4 −90..90. These are per-axis software bounds; they do not establish
  clearance for a combined pose on every setup.
- The firmware's dead-reckoned model has no invented angle limit. It follows
  finite targets and applies the per-axis 150 ms watchdog. Mechanical safety
  therefore depends on checked travel, small targets and STOP.
- Older notes said the firmware arms itself and that the launch files never
  publish motor commands. Both are obsolete. The firmware stays disarmed
  until an explicit arm request; the pose node makes that request once per
  validated goal, never at boot or reconnect. The control launch can command
  four independent motor channels when travel is supplied.
- This repository does not claim that a physical closed-loop run has passed.
  Calibration files, launch preflight and diagnostics are evidence about the
  software contract, not a measurement of the current rig.

## 10. Troubleshooting

- **Launch aborts before any node starts:** read the preflight message. It
  names the missing/unreadable archive. Check the `/ws` bind mount and `repo`.
- **`RMW_IMPLEMENTATION` refusal:** export `rmw_fastrtps_cpp` in every session
  or omit all `jN_travel_deg` arguments for read-only estimation.
- **Node respawns repeatedly:** its calibration schema is wrong for that joint
  (for example, J2's zero is the separate operator-indicated capture). The
  respawn is a supervisor, not a substitute for valid archives.
- **Estimates are NaN / diagnostics say stale:** no fresh optical frame and no
  fresh parent/child gyro chain. Check the camera pair stamps, `/finger/tags`,
  `/finger/imu/linkN`, NTP time and whether the parent joint is moving.
- **Pose is rejected:** the axis has no travel, the value is outside it, the
  firmware is not armed/fault-free, arm/fault status is stale, another arm
  request is already pending, or a joint target consumer is missing. A pending
  goal expires after about 3 s; send a new goal instead of replaying it.
- **STOP reports unconfirmed:** the Trigger was discovered without a response;
  use Fast DDS consistently and verify the service call.
