# finger-control

单指四轴控制：ESP32-S3 + micro-ROS 采集四路 IMU、驱动四个电机；ROS 2 Jazzy 用相邻 AprilTag 和 IMU 估计关节角。总姿态节点接收一组绝对角度后，按 `J1 → J2 → J3 → J4` 逐关节自动执行单程反馈控制：每轴锁定初始方向单向步进，到达容差内或越过目标即刻释放，绝不反转回拉，也不做 PD/PID 保持。

## 无硬件验证

从干净检出可构建和验证。台架标定资料已随仓库保存在 [`ros2_ws/calibration/2026-11-30/`](ros2_ws/calibration/2026-11-30/)，不依赖本机实验目录。

```bash
cd ros2_ws
docker compose up -d ros
ssh finger-ros '/ws/ros2_ws/build.sh'
ssh finger-ros 'source /ws/ros2_ws/install/setup.bash && cd /ws && python3 -m pytest -q ros2_ws/src/finger_joints/test'
ssh finger-ros 'FINGER_TEST_RENDER3D=false /ws/ros2_ws/test_sim.sh'
ssh finger-ros 'FINGER_TEST_RENDER3D=false /ws/ros2_ws/test_sim_pose.sh'
```

手动运行 MuJoCo 顺序单程姿态控制实验（无需连接实物，支持 `view_mode:=headless|image|window` 与 `render3d:=false`）：

```bash
# 终端 1（容器内）
source /ws/ros2_ws/install/setup.bash
ros2 launch finger_bringup sim_control.launch.py view_mode:=image

# 终端 2（容器内）：发送绝对姿态目标，自动按 J1→J2→J3→J4 单向闭环到位并释放
source /ws/ros2_ws/install/setup.bash
ros2 topic pub --once /finger/pose/target std_msgs/msg/Float64MultiArray '{data: [20.0, 10.0, 30.0, 15.0]}'
ros2 topic echo /finger/pose/result std_msgs/msg/String --qos-durability transient_local
```

`finger-ros` 是容器的 SSH 别名（宿主机 `root@127.0.0.1:2222`，需公钥）。没有配置 SSH 时，在 `ros2_ws/` 使用 `docker compose exec ros bash`，在容器里执行引号中的命令。仿真通过独立的 `/finger/sim/*` 命令话题，不控制实物。

## ESP32-S3 固件

唯一部署固件在 `firmware/microros_esp32s3/`。在仓库根目录用现成脚本构建和校验镜像：

```bash
python3 tools/fingerctl.py remote-build --project firmware/microros_esp32s3
python3 tools/fingerctl.py fetch --project firmware/microros_esp32s3 --artifacts-dir artifacts/microros_esp32s3
# 物理断开电机 VM 5V，只保留 USB 后再烧录：
python3 tools/fingerctl.py flash --project firmware/microros_esp32s3 --artifacts-dir artifacts/microros_esp32s3 --port /dev/ttyACM1 --motor-power-off
```

构建机可用 `--host`、`--remote-dir`、`--remote-pio`、`--remote-core-dir` 指定。烧录前按[固件说明](firmware/microros_esp32s3/README.md)配置本地网络头文件，确认实际串口；不要提交 Wi-Fi 凭据或固件镜像。电气映射为 J1→M4、J2→M1、J3→M3、J4→M2。

## 实物交接

按 [ROS 实物启动说明](ros2_ws/BRINGUP.md)依次启动 micro-ROS Agent、标定相机/AprilTag 和控制节点。`control.launch.py` 默认只读；确认装配和净空后，可用 `bench_motors:=true` 启用原台架行程。不同装配不能直接沿用旧台架范围。

在 `finger-ros` 加载工作区和 ROS 环境后，使用一个姿态话题发送角度：

```bash
source /ws/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 topic pub --once /finger/pose/target std_msgs/msg/Float64MultiArray '{data: [0.0, 0.0, 0.0, 0.0]}'
```

角度按 J1–J4 排列，单位度，正号为 FWD，`.nan` 跳过并释放本轴。有效请求按需使能，所有请求轴确认后才报告到位。目标发送成功不代表已完成。`/finger/pose/state` 提供实测关节角（弧度），不是固件的电机模型位置。

```bash
# 发目标前打开，可跟踪本次命令；发完后也可查询节点保留的上一条终态。
ros2 topic echo /finger/pose/result std_msgs/msg/String --qos-durability transient_local
# 手动急停：
ros2 topic pub --once /finger/pose/stop std_msgs/msg/Bool '{data: true}'
```

`reached` 表示所有请求轴确认到位；其他终态包含未下发、未到位或被反馈门控的关节。反馈或命令链路失效时释放驱动，不自动补发旧动作。

更多见 [ROS 接口与仿真](ros2_ws/README.md)。`simulation/models/` 和 CAD 源文件保留用于模型重建；`esp32_hand/` 是硬件设计源。
