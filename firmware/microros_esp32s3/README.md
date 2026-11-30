# micro-ROS firmware for the finger (ESP32-S3 N16R8)

Standalone PlatformIO project: four MPU6050 IMUs behind a TCA9548A are published
over micro-ROS (WiFi UDP) and four TB6612-driven joints accept independent
absolute model targets. It owns its pin map, IMU/TB6612 code and transport; no
other firmware project is required.

## Contract

| entity | type | notes |
|---|---|---|
| `/finger/imu/link1` … `/finger/imu/link4` | `sensor_msgs/msg/Imu` | 100 Hz, best effort; `frame_id` `link1_imu`…`link4_imu`; `angular_velocity` [rad/s] and `linear_acceleration` [m/s^2] in the sensor frame; `orientation_covariance[0] = -1`, all other covariances zero; `header.stamp` = the acquisition time of that snapshot (`esp_timer` timestamp mapped through the frozen NTP offset); nothing is published while the clock is invalid |
| `/finger/imu/status` | `std_msgs/msg/UInt32MultiArray` | out, ~1 Hz, best effort, keep last, depth 1; fixed 16-element `data`, row-major CH0..CH3 × `[state, address, who, sequence]`; `layout.dim` is `channel` 4×4 then `field` 4×1; **no `header`**, published even while the NTP clock is invalid (diagnostics, not measurement data) |
| `/finger/motor/J1` … `/finger/motor/J4` | `std_msgs/msg/Float64` | in, **reliable, keep last, depth 1**, one independent axis each; absolute target in motor-model radians (boot-referenced frame, operator mapping M4=J1, M1=J2, M3=J3, M2=J4); **NaN releases that axis immediately**; infinities and values not representable as `float` are rejected without changing the axis |
| `/finger/motors/state` | `sensor_msgs/msg/JointState` | out, 20 Hz, best effort, keep last, depth 1; `name` `J1..J4`, `position` = dead-reckoned joint positions [rad], stamped at publish time; `velocity`/`effort` empty; suppressed while the clock is invalid |
| `/finger/motors/armed` | `std_msgs/msg/Bool` | out, best effort, depth 1; arm latch; published on change and at 1 Hz |
| `/finger/motors/fault` | `std_msgs/msg/Bool` | out, best effort, depth 1; latched servo fault; published on change and at 1 Hz |
| `/finger/arm` | `std_msgs/msg/Bool` | reliable, keep last, **depth 1**; `true` = arm, `false` = immediate stop + disarm. A topic, not a service (see below) |
| `/finger/stop` | `std_srvs/srv/Trigger` | immediate stop, drops the arm latch, clears a latched fault; `success = true` |

Node name `finger_esp32`, ROS 2 **domain 42** (set explicitly in the firmware
with `rcl_init_options_set_domain_id`; the agent must run with the same
`ROS_DOMAIN_ID=42`, and host shells need `ROS_DOMAIN_ID=42`).

`/finger/imu/status` `state` values (per channel): **0** ok, **1** waiting for a
sample, **2** mux select/close failure, **3** no ACK, **4** dual ACK, **5**
WHO_AM_I read failure, **6** wrong WHO_AM_I, **7** configuration failure, **8**
sample read failure. `address` is the MPU6050 7-bit I2C address, `who` the last
WHO_AM_I byte, `sequence` the acquisition sample counter. The payload is always
16 values, so a consumer can reshape it to 4×4 without reading the layout.

All publishers are best effort: a reliable publish in micro-ROS blocks until
the agent confirms delivery, which must never stall the motor loop. The arm
topic and the four motor target topics are reliable depth 1 because they carry
commands; `/finger/stop` is a reliable service.

### Time base: one NTP sync per boot

At startup (once WiFi is up) the firmware starts SNTP with
`cfg::NTP_SERVERS` (1..3 servers, DNS names or IPs). The sync notification
callback captures the pair (server Unix time, `esp_timer_get_time()`) and stores
`offset = unix - monotonic`. That offset is **frozen for the rest of the boot**
and SNTP is stopped after the first sync, so the clock never steps and never
re-syncs.

Consequences:

* Every stamp is `offset + snapshot_monotonic_us`, i.e. the acquisition time of
  the sample — not the publish time and not the receive time.
* There is **no uptime or arrival-time fallback**. Until the first sync the
  clock is invalid: IMU and `/finger/motors/state` are not published and
  `/finger/arm` refuses to arm (console:
  `refused (clock invalid: no NTP sync yet)`). The motor target topics carry no
  stamp and are judged by their local receipt time, so they do not need the
  clock — but they are ignored while disarmed.
* `/finger/imu/status` is the deliberate exception: it carries no `header` and
  is published even while the clock is invalid, because it reports acquisition
  state, not measurement data.
* The offset drifts with the board crystal (tens of ppm). Consumers must not
  assume sub-millisecond UTC accuracy over a long session.

### Per-joint targets and the receipt watchdog

Each `/finger/motor/JN` message addresses exactly one axis. There is no
aggregate command topic and no cross-axis message validation: one malformed
value never disturbs another joint.

* A finite value is an absolute target in the same boot-referenced model frame
  that `/finger/motors/state` reports. There are no software angle limits: the
  model follows any finite target, so real end stops and motor power remain the
  operator's responsibility.
* **NaN** releases that axis immediately: its motor is stopped and its setpoint
  and target are reset to its modeled position. No other axis changes.
* **±Infinity** (and finite doubles that overflow `float`) is rejected without
  changing that axis; the console logs the rejection at most once per second.
* Commands are ignored while disarmed or while a fault is latched.
* Each axis has its own **150 ms** receipt watchdog. A fresh message for one
  joint does not extend any other joint's deadline. If an axis receives no
  message for 150 ms its motor is released and its setpoint/target are reset to
  its modeled position; the arm latch stays and the other axes keep running.
* A later command while still armed moves that axis again.

### Arming is a topic, not a service

`/finger/arm` is a `std_msgs/msg/Bool` topic (reliable, depth 1) so the firmware
needs only the one service (`/finger/stop`) the stock micro-ROS library can
host. The firmware **never arms itself** and never auto-arms after a reconnect.

* Arm: publish `true` — `ros2 topic pub --once /finger/arm std_msgs/msg/Bool "{data: true}"`.
  Arming re-references every target to the current modeled pose, so the finger
  does not move until new motor targets arrive.
* A repeated `true` while already armed is a no-op: it does not re-reference
  the targets and does not cancel an active motion.
* Disarm and stop: publish `false` on the same topic, or call
  `/finger/stop` with a Fast DDS client (see below). A Cyclone DDS client can
  discover the service without receiving its reply.
* There is no reply. An *arm refusal* (clock invalid or fault latched) cannot be
  reported to the caller; it is only printed on the firmware console.
  `/finger/motors/armed` reports the resulting latch state, so a subscriber can
  confirm that arming actually happened.

## Build

Local PlatformIO:

```bash
cd firmware/microros_esp32s3
pio run -e esp32s3_n16r8
```

In this repository the firmware is normally built on the remote build host via
`tools/fingerctl.py`. The micro-ROS project is the default `--project`, so the
commands below need no selector; `--project firmware/microros_esp32s3` is still
accepted and selects the same nested PlatformIO project and remote directory
`/home/wyyyz/WS/stm32-platformio/finger-control/firmware/microros_esp32s3`:

```bash
python3 tools/fingerctl.py remote-build
python3 tools/fingerctl.py fetch
python3 tools/fingerctl.py flash --port /dev/serial/by-id/… --motor-power-off
```

`remote-build` first mirrors the local project directory with `rsync -a`
(incremental overlay, **no `--delete`**), then runs PlatformIO on the remote
copy. The sync is not Git-based: untracked and gitignored files, including
`include/network_config.local.h`, are copied to the build host. Editing the
local network header therefore requires another `remote-build` before
`fetch`/`flash`. Because the sync never deletes, deleting the local header does
not remove an older copy already on the build host; clear that file or the
remote directory explicitly if credentials must disappear remotely.

`fetch` downloads the four images and validates the remote manifest/`sha256`
plus timestamps, refusing failed or stale builds. `flash` uses those local
artifacts and additionally requires `--motor-power-off`. No build or flashing is
part of normal testing.

Host check of the pure `JointServo` logic (no ESP32 toolchain needed):

```bash
cd firmware/microros_esp32s3
g++ -std=c++17 -Wall -Wextra -Isrc -Iinclude \
  test/test_joint_servo.cpp src/joint_servo.cpp -o /tmp/test_joint_servo
/tmp/test_joint_servo
```

## Agent

```bash
docker run -it --rm --net=host -e ROS_DOMAIN_ID=42 microros/micro-ros-agent:jazzy \
  udp4 --port 8888 -v4
```

Smoke checks on the host (with `export ROS_DOMAIN_ID=42`):

```bash
ros2 node list                                  # finger_esp32
ros2 topic hz /finger/imu/link1                 # ~100 (add --qos-reliability best_effort if needed)
ros2 topic echo /finger/imu/link2 --qos-reliability best_effort
ros2 topic hz /finger/imu/status                # ~1
ros2 topic echo /finger/imu/status
ros2 topic hz /finger/motors/state              # ~20
ros2 topic echo /finger/motors/armed            # false until armed
ros2 topic echo /finger/motors/fault
ros2 topic pub --once /finger/arm std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once /finger/arm std_msgs/msg/Bool "{data: false}"
RMW_IMPLEMENTATION=rmw_fastrtps_cpp ros2 service call /finger/stop std_srvs/srv/Trigger
```

Exercise one axis with a finite Float64 target, then release it with NaN:

```bash
ros2 topic pub --once /finger/motor/J1 std_msgs/msg/Float64 "{data: 0.1}"
ros2 topic pub --once /finger/motor/J1 std_msgs/msg/Float64 "{data: .nan}"
```

A single message is followed by the 150 ms watchdog, so a controller must
re-send its target at least every 150 ms while motion is wanted (the host
controller uses 20 Hz). Keep targets near the currently reported state; the
dead-reckoned model has no endpoint feedback.

## Configuration

Network deployment values are **not tracked**. Copy the example once and fill
it in:

```bash
cd firmware/microros_esp32s3/include
cp network_config.example.h network_config.local.h
$EDITOR network_config.local.h
```

`network_config.local.h` is gitignored. It holds only `FINGER_WIFI_SSID`,
`FINGER_WIFI_PASSWORD`, `FINGER_AGENT_IP` and `FINGER_NTP_SERVERS` (exactly
three slots; use `""` for an unused server). Keep it out of commits and out of
logs.

With no local header (or empty SSID/agent address) the tracked fallbacks in
`config.h` are empty strings, so the project still compiles offline without
credentials: the firmware boots disarmed and never calls `WiFi.begin()`, starts
SNTP or opens the agent transport. A real deployment needs the header locally
and, for a remote build, the rsync copy described above.

Everything else is in `include/config.h`, with a comment block on how to fill
each placeholder: agent port, ROS domain id, IMU channel→link mapping and mount
rotation, motor→joint mapping and per-joint direction sign, dead-reckoned joint
speed, PWM duty, watchdog, state cadence and console log throttle. The IMU I2C
bus runs at **100 kHz**, the rate proven on the bench; `/finger/imu/status` is
published at 1 Hz (`IMU_STATUS_PERIOD_MS`).

## Safety behaviour

* Boots disarmed; the TB6612 outputs stay dead (STBY low, PWM 0, IN low). No
  automatic arming at boot, connect or reconnect.
* Arming is refused until NTP has synced (no trustworthy UTC → no motion arm).
* Motor targets are ignored unless armed; NaN releases only its axis, infinity
  and invalid values are rejected, and neither changes any other joint.
* `false` on `/finger/arm` and `/finger/stop` stop the motors and disarm at once.
* One 150 ms receipt watchdog per axis: a silent axis is released on its own and
  the arm latch stays; the other axes are unaffected.
* Liveness: three consecutive missed agent pings drop an armed session;
  an unarmed session also requires at least 10 s since the last successful
  ping. Probe timeouts stay at 50 ms armed and 150 ms disarmed. The 150 ms
  motor-command watchdog remains independent. WiFi loss and executor errors
  still disconnect and disarm at once.
* No software angle limits and no per-run cap. The dead-reckoned model follows
  any finite target until a new target or the watchdog releases that axis; hard
  end stops are the operator's responsibility (cut power).
* `/finger/motors/fault` stays false; it is kept for topic compatibility.

## Known issues and limits

1. **No joint-angle feedback in the firmware.** DC motors and IMUs only: while a
   motor runs, `JointServo` integrates `MOTOR_MODEL_RAD_S` into its position
   model (never past the remaining setpoint error) and releases the motor when
   the model reaches the setpoint. The measured joint angle lives in the host
   (`/finger/joints`); targets are absolute in the boot-referenced frame, so the
   host must re-issue corrected targets to close the loop.
   `/finger/motors/state` exposes the model, not a measurement.
   `MOTOR_MODEL_RAD_S` is a placeholder until measured.
2. **The 100 Hz cadence is bounded by the loop.** `rclc_executor_spin_some`
   waits up to 2 ms, so the loop runs well inside the 10 ms IMU period. IMU
   publishing is scheduled at 100 Hz and each acquisition sequence is published
   at most once per agent session, so a repeated or slow sweep cannot duplicate
   a sample. The 1 s agent liveness ping still blocks for one RTT (bounded by
   50 ms while armed, 150 ms while disarmed), which can cost a few IMU frames
   per second.
3. **The frozen clock drifts.** One NTP sync per boot means no steps, but the
   `esp_timer` crystal drifts (tens of ppm). Consumers must not assume
   sub-millisecond UTC accuracy; reboot to re-sync when needed.
4. **Arm/stop over a topic is fire-and-forget.** There is no service reply for
   `/finger/arm`; a refusal is only visible on the firmware console, and a dropped
   `true` message leaves the finger disarmed (safe, but silent). Use
   `/finger/motors/armed` to confirm.
5. **IMU mount calibration is not verified on the hardware.** `IMU_MOUNT_ROT` is
   identity (raw MPU axes), matching the host-side estimator, which applies its
   own `R_body_sensor`; the channel→link mapping comes from the 2026-11-23
   hand measurement and still needs a bench check.
6. **Bench validation is incomplete.** The motor direction signs and
   dead-reckoned speed are still placeholders and the mechanism has not been run
   with motor power. Check `/finger/imu/*` freshness and `/finger/imu/status`
   with motor power off, confirm `/finger/motors/state` appears only after the
   console prints the NTP sync, then arm and test one joint at a time with a
   small target and targets near the reported state.
