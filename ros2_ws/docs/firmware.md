# ESP32 micro-ROS firmware

The firmware in `firmware/microros_esp32s3/` is a standalone PlatformIO
project. It publishes the four IMU streams and one dead-reckoned motor state,
and accepts independent absolute joint targets over WiFi/UDP. It owns its pin
map, IMU/TB6612 code and transport.

## Network

Everything must be on the dedicated router:

| device | role |
|---|---|
| host (ROS container) | `finger-agent`, UDP 8888, host network |
| ESP32-S3 | WiFi client, agent IP = host LAN IP |
| Jetson Nano | optional, camera stream only |

`ROS_DOMAIN_ID` defaults to **42** in the firmware config and in the container.
Set the same value on the ROS container, the agent and the firmware; a mismatch
makes all topics disappear silently.

```bash
docker compose up -d agent          # microros/micro-ros-agent:jazzy udp4 --port 8888
```

## Configure

Network deployment values are not tracked. Copy the example and fill it in:

```bash
cd firmware/microros_esp32s3/include
cp network_config.example.h network_config.local.h
$EDITOR network_config.local.h
```

`network_config.local.h` is gitignored and holds the WiFi SSID/password, the
agent host IP and 1..3 NTP servers. Never commit it or paste its values into
logs. With no local header (or an empty SSID/agent address) the tracked
fallbacks in `config.h` are empty strings: the project compiles offline without
credentials, boots disarmed and never starts WiFi, SNTP or the agent transport.

Everything else stays in `config.h`:

```c
constexpr uint16_t AGENT_PORT  = 8888;
constexpr size_t ROS_DOMAIN_ID = 42;               // must match host/agent
constexpr uint32_t MOTOR_WATCHDOG_MS = 150;        // per-axis receipt watchdog
```

Find the host address with `ip -4 addr show | grep inet` on the interface
connected to the router.

The firmware performs **one NTP sync per boot** after the first successful
connection, then stamps with `offset + esp_timer_get_time()`; the offset is
frozen for the rest of the boot. It does not fake uptime, fall back to arrival
time or re-sync periodically. Until the first sync the clock is invalid: IMU
and motor state are suppressed and arming is refused. If the offset drifts,
consumers see stale/future IMU samples; configure reachable NTP servers (up to
three) and keep the host on the same time base.

## Flash

The remote build path uses `fingerctl`; the micro-ROS project is the default
`--project`, and `--project firmware/microros_esp32s3` remains valid as an
explicit selector. It resolves the matching remote directory
`/home/wyyyz/WS/stm32-platformio/finger-control/firmware/microros_esp32s3`:

```bash
python3 tools/fingerctl.py remote-build
python3 tools/fingerctl.py fetch
python3 tools/fingerctl.py flash --port /dev/serial/by-id/… --motor-power-off
```

`remote-build` mirrors the local working tree with `rsync -a` (incremental
overlay, no `--delete`) and then builds the remote copy. The gitignored
`include/network_config.local.h` is copied too because sync is not Git-based;
rerun `remote-build` after editing it. A local deletion does not delete the
remote copy, so clear the remote file if credentials must be removed there.

`fetch` verifies the remote build manifest/`sha256` and refuses failed or stale
builds. `flash` uses the local artifacts and additionally requires
`--motor-power-off`: confirm the motor VM 5 V supply is physically disconnected
and only USB powers the board. The local PlatformIO path is also available:

```bash
cd firmware/microros_esp32s3
pio run -e esp32s3_n16r8
```

Neither command is part of normal ROS testing.

## Topics and services

| name | type | direction | contract |
|---|---|---|---|
| `/finger/imu/link1..4` | `sensor_msgs/Imu` | out | 100 Hz, best effort, `linkN_imu`, Unix stamps, `orientation_covariance[0] = -1` |
| `/finger/motors/state` | `sensor_msgs/JointState` | out | 20 Hz, best effort, stamped dead-reckoned model (`J1..J4` rad), **not** pose feedback |
| `/finger/motors/armed` | `std_msgs/Bool` | out | best effort, arm latch (on change and once per second) |
| `/finger/motors/fault` | `std_msgs/Bool` | out | best effort, latched servo fault |
| `/finger/motor/J1..J4` | `std_msgs/Float64` | in | independent absolute model targets (rad), reliable keep-last depth 1; NaN releases that axis; infinity rejected |
| `/finger/arm` | `std_msgs/Bool` | in | reliable keep-last depth 1: `true` arms, `false` stops and disarms |
| `/finger/stop` | `std_srvs/Trigger` | service | immediate stop, drops the arm latch, clears a fault |

There is no aggregate motor command topic. Each `/finger/motor/JN` message is
independent:

- a finite value replaces that axis' absolute target in the boot-referenced
  model frame, with no software angle clamp;
- **NaN** stops that axis immediately and resets its setpoint/target to its
  modeled position; no other axis changes;
- **±infinity** (and finite doubles that overflow `float`) is rejected without
  changing the axis;
- commands are ignored while disarmed or while a fault is latched;
- each axis has its own **150 ms receipt watchdog**. A stale axis is released
  and re-referenced on its own; the arm latch stays and every other axis keeps
  its target. One fresh message does not extend another axis' deadline.

The host controller must re-send targets at least every 150 ms while motion is
wanted (the joint nodes use 20 Hz). A dropped publisher therefore stops only
the affected axis instead of holding a stale target.

The firmware never arms itself: no automatic arming at boot, agent connect or
reconnect. `/finger/arm = true` re-references every target to the current
modeled pose, so the finger stays still until motor targets arrive. A repeated
`true` while already armed is a no-op and does not cancel an active motion.
`/finger/arm` is a topic, not a service: there is no reply. A refusal (clock
invalid or fault latched) is printed on the console only. Treat "armed" as
unconfirmed until `/finger/motors/armed` says so.

The firmware applies its setpoint slew and direction mapping;
`/finger/motors/state` reports the model it is integrating, not an encoder
measurement. The model never integrates past the remaining setpoint error, so a
long loop interval cannot overshoot the target.

## Simulated vs real commands

Only one producer may own a command path. The firmware consumes the real
namespace only:

```text
/finger/motor/J1..J4   /finger/motors/state   /finger/stop   (ESP32)
/finger/sim/motor/J1..J4   /finger/sim/motors/state   /finger/sim/stop   (MuJoCo)
```

The MuJoCo emulator publishes `/finger/sim/motors/armed` and
`/finger/sim/motors/fault`. There is no bridge or remap between the two
namespaces. The MuJoCo emulator publishes the same IMU topic names, so stop one
side before starting the other.

## Safety behaviour

- Boots disarmed; TB6612 outputs stay dead (STBY low, PWM 0, IN low).
- No automatic arming, ever.
- Motor targets are ignored unless armed; NaN, infinity and invalid targets are
  handled per axis without disturbing the other joints.
- `false` on `/finger/arm` and `/finger/stop` stop the motors and disarm at
  once.
- One 150 ms receipt watchdog per axis; a silent axis stops alone and the arm
  latch is unaffected.
- Link loss (WiFi or agent) or an executor error stops the motors, disarms and
  attempts a reconnect.
- `/finger/motors/fault` stays false; it is kept for topic compatibility. There
  are no software angle limits or run-time caps, so hard end stops and motor
  power protection remain the operator's responsibility.

## Verify

```bash
docker exec -it finger-ros bash -lc \
  'source /ws/ros2_ws/install/setup.bash && ros2 topic hz /finger/imu/link1 --qos-reliability best_effort'
ros2 topic echo /finger/motors/state --qos-reliability best_effort
ros2 topic echo /finger/motors/armed --qos-reliability best_effort
ros2 topic pub --once /finger/arm std_msgs/msg/Bool "{data: true}"
# One axis: finite target, then an explicit NaN release. The target must be
# re-sent at least every 150 ms while motion is wanted; the joint controller
# does that at 20 Hz.
ros2 topic pub --once /finger/motor/J1 std_msgs/msg/Float64 "{data: 0.1}"
ros2 topic pub --once /finger/motor/J1 std_msgs/msg/Float64 "{data: .nan}"
ros2 topic pub --once /finger/arm std_msgs/msg/Bool "{data: false}"
RMW_IMPLEMENTATION=rmw_fastrtps_cpp ros2 service call /finger/stop std_srvs/srv/Trigger
```

The nominal IMU publishing target is 100 Hz and the motor state target is
20 Hz. The stamps are Unix after the boot NTP sync; if the offset drifts, the
host estimator treats the samples as stale. Use Fast DDS for `/finger/stop`;
discoverability alone does not confirm that a STOP request received a reply.

## Known limits

1. **No joint-angle feedback.** DC motors plus IMUs only. `/finger/motors/state`
   is a dead-reckoned model; the measured angle lives in the host
   (`/finger/joints`). Nothing here closes the loop automatically.
2. **100 Hz is a target.** The I²C sweep, the 2 ms executor wait, Wi-Fi liveness
   checks and delivery affect the effective receive rate. Use
   `/finger/imu/status` to check each TCA channel independently.
3. **One-shot time sync.** The first successful startup SNTP response freezes
   the Unix-to-monotonic offset. Drift accumulates until reboot. Keep ROS hosts
   on NTP and monitor sample age; unsynchronized data never use arrival time as
   a substitute for the ESP32 acquisition stamp.
4. **Arming over a topic has no reply.** A dropped `true` leaves the finger
   disarmed (safe but silent); a refusal has no service reply.
5. **Calibration is not a measurement.** IMU mount rotations, motor directions
   and dead-reckoned speed are placeholders/reference values until measured on
   the actual rig. The host-side estimator applies its own `R_body_sensor`; the
   firmware publishes raw sensor axes (`IMU_MOUNT_ROT` identity) unless changed
   deliberately.
6. **Not validated on hardware.** Check IMUs with motor power off, then test one
   joint at a time with a small target before trusting the direction signs or
   the dead-reckoned speed.
