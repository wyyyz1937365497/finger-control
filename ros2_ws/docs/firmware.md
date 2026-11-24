# ESP32 micro-ROS firmware

The firmware in `firmware/microros_esp32s3/` replaces the USB serial protocol
with micro-ROS over WiFi/UDP. It publishes the same four IMU topics the
MuJoCo bench simulator publishes, so nothing downstream changes.

## Network

Everything must be on the dedicated router:

| device | role |
|---|---|
| host (Arch) | `finger-agent` container, UDP 8888, host network |
| ESP32-S3 | WiFi client, agent IP = host LAN IP |
| Jetson Nano | optional, camera stream only |

`docker compose up -d agent` starts the agent:

```
microros/micro-ros-agent:jazzy udp4 --port 8888 -v4
```

## Configure

`firmware/microros_esp32s3/include/config.h`:

```c
constexpr char WIFI_SSID[]     = "your-router-ssid";
constexpr char WIFI_PASSWORD[] = "your-password";
constexpr char AGENT_IP[]      = "192.168.1.10";   // host LAN address
constexpr uint16_t AGENT_PORT  = 8888;
```

Find the host address with `ip -4 addr show | grep inet` on the interface
connected to that router.

## Flash

```bash
cd firmware/microros_esp32s3
pio run -t upload          # USB-CDC; board = esp32s3 devkit, 16 MB flash
pio device monitor         # 115200, prints the WiFi/micro-ROS state
```

## Verify

```bash
sudo docker exec -it finger-ros bash -lc \
  'source /ws/install/setup.bash && ros2 topic hz /finger/imu/link1'
```

Expected ≈100 Hz. Timestamps come from `rmw_uros_epoch_nanos()` after a
session sync; the host uses them only for ordering inside one stream.

## Topics and services

| name | type | direction |
|---|---|---|
| `/finger/imu/link1..4` | sensor_msgs/Imu | out, 100 Hz |
| `/finger/motors/cmd_array` | std_msgs/Float64MultiArray (4 rad) | in |
| `/finger/arm` | std_srvs/Trigger | service |
| `/finger/stop` | std_srvs/Trigger | service |

Safety is unchanged from the serial firmware: disarmed at boot, 500 ms command
watchdog, STOP on agent disconnect, and the same pulse limits per motor.

## Switching between bench emulator and hardware

Only one producer may own the IMU topics. Run either:

```bash
ros2 launch finger_bringup sim.launch.py      # MuJoCo bench, no hardware
ros2 launch finger_bringup real.launch.py     # firmware + camera
```
