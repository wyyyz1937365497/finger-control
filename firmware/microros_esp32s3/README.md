# micro-ROS firmware for the finger (ESP32-S3 N16R8)

Standalone PlatformIO project: four MPU6050 IMUs behind a TCA9548A are published
over micro-ROS (WiFi UDP) and four TB6612-driven joints accept target angles.
It does not touch the serial firmware in the repository root; the two projects
share only the pin map and the IMU/TB6612 code (copied here).

## Contract

| entity | type | notes |
|---|---|---|
| `/finger/imu/link1` … `/finger/imu/link4` | `sensor_msgs/msg/Imu` | 100 Hz, best effort; `frame_id` `link1_imu`…`link4_imu`; `angular_velocity` [rad/s] and `linear_acceleration` [m/s^2] in the sensor frame; `orientation_covariance[0] = -1`, all other covariances zero; `header.stamp` from `rmw_uros_epoch_nanos()` after one `rmw_uros_sync_session(100)` at startup (no PTP: the offset drifts, the host should stamp by arrival) |
| `/finger/motors/cmd_array` | `std_msgs/msg/Float64MultiArray` | 4 doubles = J1..J4 target angles [rad] (operator mapping M4=J1, M1=J2, M3=J3, M2=J4); setpoint slew + joint-limit clamp inside the firmware |
| `/finger/arm` | `std_msgs/msg/Bool` | reliable, keep last, **depth 1**; `true` = arm, `false` = immediate stop + disarm. A topic, not a service (see below) |
| `/finger/stop` | `std_srvs/srv/Trigger` | immediate stop, drops the arm latch, clears a latched fault; `success = true` |

Node name `finger_esp32`. IMU publishers are best effort (sensor-data QoS, matches
`qos_profile_sensor_data` subscribers such as `finger_joints`); the command/arm
subscriptions and the stop service are reliable.

### Arming is a topic, not a service

`/finger/arm` used to be a `std_srvs/srv/Trigger` service. It is now a
`std_msgs/msg/Bool` topic (reliable, depth 1) so the firmware needs only the one
service (`/finger/stop`) that the stock micro-ROS library can host. Consequences
for the management side:

* Arm: publish `true` once — `ros2 topic pub --once /finger/arm std_msgs/msg/Bool "{data: true}"`.
  `ros2 service call /finger/arm ...` no longer exists.
* Disarm and stop: publish `false` on the same topic, or call
  `/finger/stop` (`ros2 service call /finger/stop std_srvs/srv/Trigger`).
* There is no reply. `true` is best effort in the sense that an *arm refusal*
  (fault latched, or the modeled pose outside the joint limits) cannot be
  reported to the caller; it is only printed on the firmware console
  (`topic /finger/arm: refused (...)`). Treat "armed" as unconfirmed unless the
  console or a subsequent motion says otherwise.
* `ros2_ws/SPEC.md` still lists `/finger/arm` as a service; any host node must
  use a publisher with reliable QoS on this topic instead.

## Build

```bash
cd firmware/microros_esp32s3
pio run -e esp32s3_n16r8
```

In this repository firmware is normally built on the remote build host (the
local machine has no ESP32 toolchain, see the root `README.md` §5.2):

```bash
rsync -a --exclude='.pio/' firmware/microros_esp32s3/ \
  wyyyz@10.126.126.10:/home/wyyyz/WS/stm32-platformio/finger-control/firmware/microros_esp32s3/
ssh wyyyz@10.126.126.10 'cd /home/wyyyz/WS/stm32-platformio/finger-control/firmware/microros_esp32s3 && \
  env PLATFORMIO_CORE_DIR=/home/wyyyz/WS/stm32-platformio/.platformio \
  /home/wyyyz/WS/stm32-platformio/.venv/bin/pio run \
  -d /home/wyyyz/WS/stm32-platformio/finger-control/firmware/microros_esp32s3 -e esp32s3_n16r8'
```

Verified on 2026-11-24 (PlatformIO 6.2.0, `espressif32@6.12.0`, Arduino core
2.0.17, `micro_ros_arduino` `v2.0.8-jazzy`), clean build, no warnings from the
project sources:

```text
RAM:   [===       ]  25.3% (used 82740 bytes from 327680 bytes)
Flash: [=         ]  12.7% (used 835201 bytes from 6553600 bytes)
========================= [SUCCESS] Took 5.08 seconds =========================
```

`firmware.bin` is 835568 bytes; the `default_16MB.csv` application slot is
6.5 MB, so micro-ROS fits without a custom partition table.

Not flashed: the board still runs the serial firmware.

## Agent

```bash
docker run -it --rm --net=host microros/micro-ros-agent:jazzy udp4 --port 8888 -v4
```

Smoke checks on the host:

```bash
ros2 node list                                  # finger_esp32
ros2 topic hz /finger/imu/link1                 # ~100 (add --qos-reliability best_effort if needed)
ros2 topic echo /finger/imu/link2 --qos-reliability best_effort
ros2 topic pub --once /finger/arm std_msgs/msg/Bool "{data: true}"
ros2 topic pub -r 20 /finger/motors/cmd_array std_msgs/msg/Float64MultiArray \
  "{data: [0.0, 0.0, 0.0, 0.0]}"
ros2 topic pub --once /finger/arm std_msgs/msg/Bool "{data: false}"
ros2 service call /finger/stop std_srvs/srv/Trigger
```

## Configuration

Everything is in `include/config.h`, with a comment block on how to fill each
placeholder: WiFi SSID/password, agent IP/port, IMU channel→link mapping and
mount rotation, motor→joint mapping and per-joint direction sign, joint limits,
dead-reckoned joint speed, PWM duty, watchdog and run-time caps.

## Safety behaviour

* Boots disarmed; the TB6612 outputs stay dead (STBY low, PWM 0, IN low).
* `cmd_array` is ignored unless armed; non-finite values reject the whole message.
* `false` on `/finger/arm` and `/finger/stop` stop the motors and disarm at once.
* 500 ms command watchdog: without fresh `cmd_array` messages the motors are
  released (the arm latch stays; only `/finger/stop`, `/finger/arm` = false or a
  link loss drops it).
* Link loss (WiFi or agent) or any executor error: motors stopped, disarmed,
  entities destroyed, reconnect attempted.
* Per-joint hard cap on one uninterrupted run (`MAX_CONTINUOUS_RUN_MS`) latches
  a fault that only `/finger/stop` (or `/finger/arm` = false) clears.
* Targets are clamped to `JOINT_MIN_RAD`/`JOINT_MAX_RAD`; arming is refused when
  the modeled pose is outside them.

## Known issues and limits

1. **No joint-angle feedback in the firmware.** DC motors and IMUs only: while a
   motor runs, `JointServo` integrates `MOTOR_MODEL_RAD_S` into its position
   model and releases the motor when the model reaches the setpoint. The measured
   joint angle lives in the host (`/finger/joints`); targets are absolute in the
   boot-referenced frame, so the host must re-issue corrected targets to close
   the loop. `MOTOR_MODEL_RAD_S` is a placeholder until measured.
2. **100 Hz is bounded by the loop.** `rclc_executor_spin_some` waits up to
   10 ms, so the publish cadence is 100 Hz only while an iteration stays below
   10 ms. The 1 s agent liveness ping (`rmw_uros_ping_agent`) briefly blocks
   the loop (usually one RTT, bounded by 50 ms), which costs a few IMU frames
   per second.
3. **Time stamps are ESP32 time.** `rmw_uros_sync_session(100)` runs once after
   the first successful connection; without PTP the offset drifts and is not
   re-synced. Consumers must use arrival time (as specified).
4. **Arm/stop over a topic is fire-and-forget.** There is no service reply for
   `/finger/arm`; a refusal is only visible on the serial console, and a dropped
   `true` message leaves the finger disarmed (safe, but silent).
5. **IMU mount calibration is not verified on the hardware.** `IMU_MOUNT_ROT` is
   identity (raw MPU axes), matching the host-side estimator, which applies its
   own `R_body_sensor`; the channel→link mapping comes from the 2026-11-23
   hand-measured manifest and still needs a bench check.
6. **Not validated on hardware.** Nothing in this project has been flashed; the
   motor direction signs, dead-reckoned speed and joint limits are placeholders.
   First bench run: motor power off, check `/finger/imu/*` freshness, then arm and
   test one joint at a time with a small target.
