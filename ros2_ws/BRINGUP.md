# Bench bring-up (real hardware)

## 1. Network

| device | address | notes |
|---|---|---|
| host (ROS container) | workstation LAN IP on the dedicated router | micro-ROS agent listens on UDP 8888; find it with `ip -4 addr show` (this machine currently sits behind carrier NAT on 100.78.x.x, so use the gigabit router's address) |
| ESP32-S3 | DHCP from the same router | set SSID/password/agent IP in `firmware/microros_esp32s3/include/config.h` |
| Jetson Nano | `192.168.50.134` (current) | only streams video; it cannot host Jazzy (Ubuntu 18.04) |

`ROS_DOMAIN_ID=42` on host and agent. With `network_mode: host` the container
uses the workstation's LAN address directly, so the ESP32 dials
`<workstation-lan-ip>:8888`.

## 2. micro-ROS agent

```bash
./agent.sh start     # microros/micro-ros-agent:jazzy udp4 --port 8888, host network
./agent.sh status
./agent.sh stop
```

The agent listens on the workstation's LAN address; the ESP32 must dial that
same address (see `AGENT_IP` in the firmware config). Both sides must agree on
`ROS_DOMAIN_ID=42`.

## 3. Firmware

```bash
# build (remote toolchain, per repo README §5.2)
pio run -d firmware/microros_esp32s3
# flash once the ESP32 is on USB
esptool --chip esp32s3 -p /dev/ttyACM0 write_flash 0x0 firmware/microros_esp32s3/.pio/build/esp32s3_n16r8/bootloader.bin ...
```

The firmware is disarmed after boot; nothing moves until `/finger/arm` is
called. Commands arrive on `/finger/motors/cmd_array` (four radians), the
watchdog stops the motors 500 ms after the last command.

## 4. Camera

USB camera:

```bash
ros2 launch finger_bringup real.launch.py source:=usb device:=/dev/video0
```

Jetson over the existing SSH tunnel:

```bash
ssh -f -N -L 8081:127.0.0.1:8081 wyyyz@192.168.50.134
ros2 launch finger_bringup real.launch.py source:=jetson-tcp device:=127.0.0.1:8081
```

## 5. What to expect

`/finger/joints` is published at 50 Hz, `/finger/tags` at the camera rate.
`joint_view` renders the estimate; `joint_accuracy` only reports when the
simulated ground truth topic exists.

Sign convention: the estimator publishes the angle in the direction of the
labelled forward capture. `config/joints.yaml` maps that onto the CAD joint
coordinate (`[-1, 1, -1, -1]`); J2 was never verified on hardware — check it
first by moving J2 by hand.
