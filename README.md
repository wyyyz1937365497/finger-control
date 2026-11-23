# finger-control

单指四电机控制固件（ESP32-S3 + 2×TB6612），外加四自由度仿真、装配校准、电机接线辨识和相机采集工具。

## Windows 本地构建与 CUDA 视觉

`local-build-windows` 分支使用本机编译，不要求连接合作方的构建服务器；原有 `remote-build`、`remote-test`、`fetch` 仍保留为可选流程。以下 PowerShell 命令均在仓库根目录执行。

### 固件环境与编译

```powershell
py -3.10 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r tools/requirements-build.txt
.\.venv\Scripts\python.exe tools/fingerctl.py local-build
```

需要 Python 3.10 和网络；PlatformIO 首次构建自动下载 `espressif32@6.12.0`、Arduino core 2.0.17 及 ESP32-S3 交叉编译器。不需要 WSL、Visual Studio C++ 或远端 SSH/rsync。编译不连接开发板，也不上传固件。

成功后 `.pio/build/esp32s3_n16r8/` 保存 ELF 等构建结果，`artifacts/` 保存四个烧录镜像、完整性清单和成功标记。失败构建会撤销该输出目录的成功标记，不能继续烧录旧产物。VS Code 打开本仓库后，**Ctrl+Shift+B** 默认执行本地构建。

烧录与编译分开；仅在确认 VM 电机电源断开、仅 USB 供电后手动执行（将 `COM5` 替换为实际串口）：

```powershell
.\.venv\Scripts\python.exe tools/fingerctl.py flash --port COM5 --motor-power-off
.\.venv\Scripts\python.exe tools/fingerctl.py probe --port COM5
.\.venv\Scripts\python.exe tools/fingerctl.py monitor --port COM5
```

Windows 需安装与开发板 USB-UART 桥匹配的驱动；Linux udev 规则不适用于 Windows。原 `native` C++ 逻辑测试仍需主机 C++17 编译器，与 ESP32 交叉编译工具链不同。

### YOLO 使用 NVIDIA CUDA

视觉继续使用 `simulation/vision/.venv` 的独立 Python 3.11 环境，不与固件 `.venv` 混装：

```powershell
.\.venv\Scripts\python.exe -m pip install uv==0.13.8
.\.venv\Scripts\uv.exe sync --project simulation/vision
.\.venv\Scripts\uv.exe run --project simulation/vision python simulation/vision/setup_models.py
.\.venv\Scripts\uv.exe run --project simulation/vision python simulation/vision/live.py --device cuda:0
```

uv 可自动下载所需 Python 3.11；模型准备脚本需要访问上游权重和 XFeat 源码。项目普通依赖默认走 [USTC](https://mirrors.ustc.edu.cn/pypi/simple)；`torch`/`torchvision` 单独走南京大学镜像，Windows 使用 [CUDA 12.8 wheel](https://mirror.nju.edu.cn/pytorch/whl/cu128)，Linux 保留 [CPU wheel](https://mirror.nju.edu.cn/pytorch/whl/cpu)。CUDA wheel 支持本机 RTX 5060 系列；只需要兼容的 NVIDIA 驱动，不要求另装完整 CUDA Toolkit。

Windows 下 YOLO 默认使用 `cuda:0`，请求 CUDA 但不可用会报错，不静默退回 CPU；仅排障时显式传 `--device cpu`。Windows 相机默认索引 `0`，Linux 仍可使用 `/dev/video0`。此入口是二维视觉检测，不连接串口或启动电机。

原 `simulation/pixi.toml`、实机 IMU 上位机和历史平板 FIFO 相机链路仍有 Linux 依赖；下面的独立 MediaPipe 仿真环境不改变这些原有入口。

### MediaPipe 摄像头 → 单指仿真（Windows）

本入口使用 **Python 3.12 + CPU MediaPipe Tasks + MuJoCo + Pinocchio**，不需要 YOLO、PyTorch、CUDA、PlatformIO、串口或 FreeCAD。已有 CAD 分析资产用于重新生成模型，无需重新提取 STEP。环境独立于固件 `.venv`、YOLO `simulation/vision/.venv` 和原 Linux Pixi 环境。

在仓库根目录准备环境：

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\tools\setup_hand.ps1
```

脚本把 Pixi 0.84.2 下载到 `tools/.tools/`，把官方 Hand Landmarker 模型下载到根目录 `hand_landmarker.task`，校验 SHA256 后按 `simulation/hand/pixi.toml` 和 `pixi.lock` 安装。环境位于 `simulation/hand/.pixi/`；不修改系统 Python、PATH 或注册表。首次安装需要访问 GitHub、Google 模型存储、conda-forge 和 PyPI。

| 依赖 | 用途 |
|---|---|
| MediaPipe 0.10.35 + `hand_landmarker.task` | 每只手 21 个图像/世界关键点与手侧分类 |
| `opencv-contrib-python`（带 GUI，非 headless） | 摄像头、预览与仿真 ArUco 观测；不要同时安装其他 OpenCV 发行包 |
| MuJoCo 3.17.0 | CAD 机械手指动力学、渲染与查看器 |
| conda-forge Pinocchio 4.1.0 | 同一 URDF 的正运动学与雅可比；PyPI `pin` 4.1.0 没有 Windows wheel |
| NumPy、SciPy、trimesh | 数值运算、估计/IK 与 CAD 网格生成；具体版本由锁文件固定 |

先只检查摄像头，再打开联动：

```powershell
.\tools\.tools\pixi.exe run -m simulation/hand/pixi.toml track
.\tools\.tools\pixi.exe run -m simulation/hand/pixi.toml teleop
```

`track` 打开单指选择预览；`teleop` 额外打开 MuJoCo 查看器。这两个快捷任务使用本机内置相机索引 `1`（本机 `0` 为 EV 虚拟摄像头）；其他机器的索引需要另行确认。默认左右手均可参与选择，不再固定右手食指。若只允许左手参与选择：

```powershell
.\tools\.tools\pixi.exe run --manifest-path simulation/hand/pixi.toml python hand_tracking.py --source 1 --simulate --hand Left
```

`teleop` 已包含 `--simulate`，无需单独输入这个参数。PowerShell 每次按 Enter 会执行一条完整命令，不能在 `--source 1` 后执行，再把 `--simulate` 作为下一条命令。使用上面的短任务命令可避免拆行。

预览按 **R** 清除当前选择并立即停止仿真；按 **Q/Esc** 或关闭窗口退出。`--seconds 10`、`--max-frames 120` 可限时/限帧。`--no-preview` 只隐藏摄像头预览，不隐藏 `--simulate` 的仿真查看器，此时不能按 R 重选。相机打不开时检查 Windows“隐私和安全性 → 摄像头 → 允许桌面应用访问摄像头”，并关闭占用相机的其他程序。

Windows 数字索引摄像头使用 DirectShow 后端。本机相机 `1` 在默认后端下曾出现“打开成功但首帧读取失败”，导致追踪脚本退出并立即关闭仿真；切换 DirectShow 后，实际相机与 MuJoCo 联动启动、`VIEWER_READY`、正常停止退出均已验证。视频文件和网络流仍使用 OpenCV 默认后端。

**单指选择交互**

1. 只伸出要控制的一根手指，其余四指收拢，保持约 0.25 秒。支持拇指、食指、中指、无名指和小指；选择拇指时用“竖拇指”，自然横向张开或贴掌不算。
2. 左右完整往返三次：**起点 → 另一侧 → 返回起点算一次**。每个单程至少移动约 0.6 个图像掌宽，持续至少 0.12 秒；在 8 秒内完成。小抖动、单向滑动、两根伸指、多手同时满足条件不会锁定。
3. 预览显示 `SELECT … 0/3`、`1/3`、`2/3` 进度；第三次完成后显示绿色 `LOCKED …`，只高亮所选指的四个关键点和三段骨链。锁定前不会发送运动目标。
4. 锁定后弯曲所选手指或相对掌面左右摆动来控制仿真，其他手指伸开或活动不会改选。整手平移可用于选指手势，但不会直接当作机械关节角度。
5. 所选手丢失、几何无效或身份匹配歧义时立即停止；短暂丢失只允许同侧、同局部轨迹且无歧义的重捕。连续失踪超过 1 秒或出现无法解除的身份歧义后需要重新三次选择。按 R 可随时重选其他手指，不自动跳到另一只手。

**模型边界：**MediaPipe 内部仍推理整手 21 个关键点，以判断唯一伸指、建立掌坐标和关联同一只手；它不是只推理单根手指的裁剪模型。预览骨架、导出的关键点和仿真控制仅针对所选指，原始摄像头画面本身没有裁剪或匿名化。

`hand_simulation.py` 按 `scene_config.json` 的关节角色，将选中指的局部几何映射为四个保守目标：

| 仿真关节 | 四根长指的输入 | 当前目标范围 |
|---|---|---|
| J1 | MCP 出掌面屈曲幅值 | −17.5..0° |
| J2 | 相对掌前向的掌内外展角 | −10..10° |
| J3 | PIP 骨段弯曲 | −17.5..0° |
| J4 | DIP 骨段弯曲 | −17.5..0° |

人体屈曲幅值增大时，J1/J3/J4 向 CAD 负角度转动，指尖向掌心侧收拢。J2 横摆方向不变。

拇指使用点 1/2/3/4：CMC 相对掌侧向的出平面幅值/掌内摆动对应 J1/J2，MCP/IP 骨间弯曲对应 J3/J4，不冒充与长指相同的解剖自由度。屈曲 `0..90°`、外展/摆动 `±30°` 映射到上述边界，越界饱和，左右镜像一致。**这是未标定比例映射，不是人体角度与机械角度的一一对应，屈曲幅值不能区分过伸；CAD 零位不是生理伸直位。**

桥接启动即排队 `stop`，等待仿真 `LOOP_READY` 且选择器进入 `locked` 后，以最高 10Hz 发送所选指当前目标；其余状态均停止。复用原 `target/stop/quit` stdin 协议和闭环脉冲控制器，不直接写关节位置、不接触实机。退出发送 `stop/quit` 并回收子进程。Python 文件 I/O 和模型内存加载处理中文路径；Windows 无界面渲染使用 WGL，Linux 原入口继续使用 EGL。

无需摄像头的准备检查：

```powershell
.\tools\.tools\pixi.exe run --manifest-path simulation/hand/pixi.toml build-model
.\tools\.tools\pixi.exe run --manifest-path simulation/hand/pixi.toml smoke
.\tools\.tools\pixi.exe run --manifest-path simulation/hand/pixi.toml check
```

`smoke` 运行已有停止场景，报告和截图保存在 `simulation/results/windows-smoke-stop/`；`check` 覆盖中文路径模型、运动学/渲染、五指映射及晃动/锁定/丢失/重选边界。本机还用官方 [pointing_up.jpg](https://storage.googleapis.com/mediapipe-assets/pointing_up.jpg) 构造横向移动视频，实际经 MediaPipe → 三次选择 → MuJoCo 控制 → 丢失停止/清锁验证；记录与证据在 `simulation/results/finger-selection-smoke/`。这不等同于用户实际动态手势成功率验证。

**尚未启动训练。** 现有系统是参考动力学闭环仿真，不是已训练策略或 Gym 训练环境。下一步先在真实相机前完成三次选指、所选指弯曲/外展、移出画面和 R 重选联调，再确定示范数据、任务、评价指标及训练方法。`--jsonl hand-session.jsonl` 写入新的 `single-finger-1` 逐帧记录（不覆盖已有文件）：时间、状态、手侧、指名、已完成周期、所选指四个图像/世界点和目标角度；未锁定时目标为 `null`，无所选观测时关键点为 `null`。不再导出旧 `hands[]` 全手数组；这些记录本身不是已标注训练集。


## 1. 快速事实

| 项目 | 值 |
|---|---|
| 本地源码 | 当前检出目录；本分支面向 Windows 本地构建 |
| 远程构建 | `wyyyz@10.126.126.10:/home/wyyyz/WS/stm32-platformio/finger-control` |
| 远程 PlatformIO | `/home/wyyyz/WS/stm32-platformio/.venv/bin/pio` |
| 远程 PIO core | `PLATFORMIO_CORE_DIR=/home/wyyyz/WS/stm32-platformio/.platformio` |
| 本机 PlatformIO | `.venv/Scripts/pio.exe`（Windows）；自动识别项目虚拟环境 |
| 本机 esptool | `.venv/Scripts/esptool.exe`（Windows）；可显式覆盖 |
| 目标板 | ESP32-S3-DevKitC-1 N16R8，16MB flash，8MB OPI PSRAM |
| 串口 | CH343 USB-UART，Windows `COMx` / Linux `/dev/ttyACM0`，115200 8N1 |
| 固件框架 | `espressif32@6.12.0`，Arduino core 2.0.17 |
| 纯逻辑测试 | `native@1.2.1` + Unity |
| 固定主程序 | `src/main.cpp`：IMU＋电机；`esp32s3_n16r8` 常规参数，`imu_motor_calibration` 受限参数；相机是上位机可选输入 |

本分支默认在本机安装 ESP32 platform/framework/toolchain 并编译；原有远程编译流程见 5.2，作为合作方工作流保留。

## 2. 目录

| 路径 | 内容 |
|---|---|
| `src/main.cpp` | 串口协议、状态机、电机动作调度 |
| `src/imu_array.cpp/.h` | 硬件 I²C＋TCA CH0～CH3 采集任务，与电机定时分核 |
| `src/tb6612_driver.cpp/.h` | TB6612 PWM/方向驱动 |
| `src/mpu6050_test.cpp` | 单只 MPU6050 最小读取程序（独立环境） |
| `src/soft4_mpu_test.cpp` | 四路 MPU 独立软件 I²C 读取，无 TCA、不控制电机 |
| `include/soft_i2c.h` | 仅供备选直连诊断程序使用的开漏软件 I²C 实现 |
| `simulation/finger_sim/host/calibrate_imu.py` | 实物短脉冲实验、IMU/电机映射与安装旋转标定 |
| `src/tca4_mpu_test.cpp` | 旧接线的 TCA + 四路 MPU 诊断程序 |
| `esp32_hand/` | 嘉立创EDA工程；当前仍是旧四路直连原理图，尚未更新为 TCA 接线 |
| `include/config.h` | 引脚、占空比、IMU、串口参数 |
| `include/protocol.h` | 串口命令解析 |
| `include/motion_core.h` | 定时脉冲与停止锁存 |
| `test/` | 5 个 native C++ 测试套件 |
| `tools/fingerctl.py` | 远程构建、测试、fetch、flash、probe、monitor |
| `tools/70-esp32-serial.rules` | CH343 串口 udev 规则 |
| `simulation/` | Pixi 仿真、MuJoCo、Pinocchio、相机、标定、辨识 |
| `artifacts/` | 本地固件产物；按环境分目录 |

### 常见修改入口

| 需求 | 文件 |
|---|---|
| 改引脚、方向、占空比、IMU 参数 | `include/config.h` |
| 改串口命令语法/回复 | `include/protocol.h`、`src/main.cpp` |
| 改 IMU 采集、通道、`WHO_AM_I` | `src/imu_array.cpp` |
| 改 TB6612 驱动 | `src/tb6612_driver.cpp` |
| 改构建/烧录/串口流程 | `tools/fingerctl.py`、`platformio.ini` |
| 改仿真控制/校准/辨识 | `simulation/finger_sim/`、`simulation/scene_config.json` |
| 改相机采集 | `simulation/finger_sim/jetson_camera.py`、`simulation/scripts/` |

## 3. 硬件

### 3.1 板型与串口

| 环境 | Flash | PSRAM | 分区 |
|---|---:|---:|---|
| `esp32s3_n16r8`（默认） | 16MB | 8MB OPI | `default_16MB.csv` |
| `esp32s3_n8r8` | 8MB | 8MB OPI | `default_8MB.csv` |

两个环境代码和引脚相同，只改存储布局。GPIO19/20 用于电机 PWM，固件关闭原生 USB CDC；串口走 UART0 和外部 USB-UART 桥。

### 3.2 电机引脚

| 电机 | 驱动通道 | PWM | IN1 | IN2 | STBY |
|---|---|---:|---:|---:|---:|
| M1 | U3/A | 21 | 14 | 15 | 42 |
| M2 | U3/B | 20 | 16 | 17 | 42 |
| M3 | U4/A | 19 | 4 | 5 | 41 |
| M4 | U4/B | 18 | 13 | 12 | 41 |

M1～M4 是电气通道编号，不代表屈伸/横摆关节。方向由 `include/config.h` 的 `INVERT_DIRECTION[4]` 控制。

### 3.3 电机固件的 IMU 接线

主固件固定使用硬件 I²C＋TCA9548A：上游 SDA=GPIO8、SCL=GPIO9、/RESET=GPIO10，TCA 地址 0x70。四块 IMU 分别接 CH0～CH3，通道号对应 `IMU 0..3` 和 `IMUALL c0..c3`。启动检测每通道的 0x68/0x69，接受 WHO=0x68/0x70/0x71。电机引脚保持不变；不能再把 IMU SDA 直接接 GPIO10。

`tca4_mpu_test` 仅保留为旧 TCA 模块的独立诊断程序，不是电机固件的采集后端。


### 3.4 单只 MPU6050 测试（GPIO17/18）

用于临时接线检查，独立环境 `mpu6050_test`：

- SDA=GPIO17，SCL=GPIO18，地址 0x68，100kHz。
- 同样使用硬件 I2C（Arduino `Wire`），只是换到 GPIO17/18。
- 直接读寄存器 0x3B 起 14 字节：加速度、温度、角速度。
- 配置：±4g、±500dps、DLPF 44Hz、100Hz 输出。
- 每 200ms 打印一次：`a[...] m/s2 g[...] rad/s t=... C`。
- 接受 `WHO_AM_I` 0x68/0x70/0x71；当前实物实测 **0x70**（MPU6500/MPU9250 兼容寄存器）。
- GPIO17/18 在完整固件中是 M2 IN2 / M4 PWM；用这个测试时不要同时连接对应 TB6612 通道。

### 3.5 旧 TCA9548A 接线诊断

独立环境 `tca4_mpu_test`，用于检查 mux 和四路传感器：

- SDA=GPIO8，SCL=GPIO9，100kHz；TCA9548A 默认 0x70；MPU6050 0x68。
- GPIO10 先输出低脉冲复位 TCA，再切为输入，由模块板载 10kΩ 上拉释放；随后打印总线空闲数字电平。
- 启动扫描 `0x70..0x77`，找到 TCA 后扫描 CH0～CH7 的 MPU `WHO_AM_I`；TCA 本身没有 `WHO_AM_I`。
- 之后每 200ms 打印 CH0～CH3 的加速度/角速度/温度；缺失通道每 2s 重试。
- TCA 正常工作时 `RESET` 必须为高；把 `RESET` 长期接地只会让 mux 停在复位态，不会响应 I2C。
- A0/A1/A2 应接 GND（0x70）；悬空不是有效地址配置。
- 用户实测：只有 ESP + TCA，VIN 为 3.3V、A0/A1/A2 均接地；RST 接地时总线为 3.3V，释放后降到约 0.1V。原因尚未确认，当前改为绕过 TCA，不能把该现象直接认定为未供电。

```bash
python3 tools/fingerctl.py remote-build --env tca4_mpu_test
python3 tools/fingerctl.py fetch --env tca4_mpu_test --artifacts-dir artifacts/tca4_mpu_test
python3 tools/fingerctl.py flash --port /dev/ttyACM0 --motor-power-off --artifacts-dir artifacts/tca4_mpu_test --baud 460800
```

### 3.5.1 硬件 I²C：TCA9548A 与 CH0～CH3 IMU 动态接入

环境 **`tca9548a_test`**，只编译 `src/tca9548a_test.cpp`。使用 ESP32-S3 硬件 I²C（Arduino `Wire`），100kHz、事务超时 20ms；不包含软件 I²C 回退，不初始化电机。

- TCA 上游 SDA→GPIO8、SCL→GPIO9、`/RESET`→GPIO10；3.3V 供电并共地，SDA/SCL 上拉到 3.3V。
- `/RESET` 低有效，启动拉低 10µs，然后释放并启用上拉。TCA 测试/关闭通道失败时复位；找不到 TCA 时每 2s 复位重查。GPIO10 不能再接直连方案的 MPU SDA。
- 每块 IMU 分别接对应 CH0～CH3 的 SD/SC；每通道只接一块。自动检测地址 0x68/0x69，接受 `WHO_AM_I` 0x68/0x70/0x71。
- 启动分别打印 I²C 初始化前后、实际时钟、0x70～0x77 各地址应答；TCA 控制寄存器验证 0x00、8 个单通道、0x55、0xAA、0xFF，最后关闭全部通道。
- IMU 配置 ±4g、±500dps、100Hz 输出，并回读配置寄存器确认。配置完成后等到下一采样轮再取首帧，避免启动时旧量程数据与尚未稳定的陀螺数据混杂。
- 每路每秒打印 5 份真实加速度、角速度、温度及序号；加速度 m/s²、角速度 rad/s。WHO=0x70/0x71 使用对应温度换算，不沿用 MPU6050 温度常数。
- 缺失通道每 2s 重查；接入后自动初始化，断开后显示失败并重新检测，不复用旧读数。每次只选中一个分支，访问后关闭全部通道。
- 每秒输出 `STATUS hardware_i2c=1 mux=0x70 ready=1,1,1,1`；ready 顺序是 CH0～CH3。

旧版本停在电压打印之后，精确停滞根因未定位，不能由此认定硬件 I²C 不可用。本版移除 SDA/SCL 上的 ADC 测压、明确初始化/扫描日志，已实机通过硬件 I²C 初始化、TCA 回读和四路 IMU 连续读取。

```bash
python3 tools/fingerctl.py remote-build --env tca9548a_test
python3 tools/fingerctl.py fetch --env tca9548a_test --artifacts-dir artifacts/tca9548a_test
python3 tools/fingerctl.py flash --port /dev/ttyACM0 --motor-power-off --artifacts-dir artifacts/tca9548a_test --baud 460800
python3 tools/fingerctl.py monitor --port /dev/ttyACM0
```

该环境没有电机协议，`fingerctl.py probe` 不适用。

实机验证：远程编译并烧录，四镜像哈希校验通过；前台 Python 采集 8s，CH0～CH3 全部配置验证成功，地址均为 0x68、WHO 均为 0x70。分别记录 38/38/38/37 帧，序号持续递增；未出现采样失败，修正后的首帧已包含正常温度和陀螺读数。记录在 `artifacts/tca9548a_test/hardware-live.log`、`hardware-summary.json`。这是通信和读数验证，不代表零偏或测量精度已经标定。

TCA 没有寄存器指针：读回控制值直接 `addr+R`，不能先写 0x00。IMU 则需要寄存器地址与 repeated START，两者不能混用。TCA 自身地址应答也不能当作下游 IMU。

此独立诊断环境没有电机协议和 `IMUALL` 格式。正式运行使用固定的 `src/main.cpp`，其 TCA 接线与本节相同。

### 3.6 备选接线：四路独立软件 I²C

使用环境 **`soft4_mpu_test`**，仅编译 `src/soft4_mpu_test.cpp`。四条总线分别由 GPIO 开漏输出模拟，不使用 `Wire`、硬件 I²C 或 TCA；同址 MPU 不共用 SDA/SCL。

原理图 `esp32_hand/sch/Schematic1/P1.esch2` 已按此方案修改并保存：移除 TCA U5，保留 MPU 位号 U6～U9，标清八个 GPIO、供电和 AD0；原理图网表已核对，电机线路未改。PCB 未更新。当前接线预览：`artifacts/soft4_mpu_test/wiring.png`。

| 固件通道 | 原理图传感器 | ESP SDA | ESP SCL | MPU 地址 |
|---|---|---:|---:|---:|
| MPU0 | U6 | GPIO8 | GPIO9 | 0x68 |
| MPU1 | U7 | GPIO6 | GPIO7 | 0x68 |
| MPU2 | U8 | GPIO10 | GPIO11 | 0x68 |
| MPU3 | U9 | GPIO1 | GPIO2 | 0x68 |

- 完全断开 TCA，包括旧 GPIO10→RST 连接；GPIO10 现在是 MPU2 SDA。
- 四个 MPU 均接 3.3V、共地，AD0 接 GND；INT 不接。
- 每条 SDA/SCL 均需上拉到 **3.3V**，模块已有上拉可沿用；否则各加 4.7kΩ。不能上拉到 5V。
- 所选 GPIO 不与本仓库电机引脚重叠；本测试程序不初始化电机。
- I²C 半周期延时 5µs，加上 GPIO 调用开销后速率低于 100kHz；支持等待 SCL 释放，单次等待上限 1ms。
- 每路独立读取 `WHO_AM_I`，接受 0x68/0x70/0x71，复位并配置 ±4g、±500dps、100Hz 传感器输出。
- 目标每 20ms 轮询采样；默认每秒推送 20 行 `IMUALL`，含四路 SI 加速度、角速度、序号和各自的 ESP 采集完成时间戳。四路顺序读取，不是硬件同步采样；实际速率受软件 I²C 和串口耗时影响。
- `STREAM <0..20>` 设置推流频率，0 停止推流；`IMUALL` 单次查询。读失败、未初始化或采样超过 100ms 的通道输出 `cN=none`，不复用旧值。
- 缺失/故障通道每 2s 重新初始化；输出 `NACK`、`SDA_LOW` 或 `SCL_TIMEOUT`，其他总线继续读取。
- 这是备选独立诊断接法，不是当前主固件接法。主固件和 `imu_motor_calibration` 均使用 3.3 的硬件 I²C＋TCA。

```bash
python3 tools/fingerctl.py remote-build --env soft4_mpu_test
python3 tools/fingerctl.py fetch --env soft4_mpu_test --artifacts-dir artifacts/soft4_mpu_test
python3 tools/fingerctl.py flash --port /dev/ttyACM0 --motor-power-off --artifacts-dir artifacts/soft4_mpu_test --baud 460800
python3 tools/fingerctl.py monitor --port /dev/ttyACM0
```

串口 115200；启动打印 `MPU0..3 WHO_AM_I=...` 和 `ready`，之后输出机器可解析的 `IMUALL`。当前四路上位机入口见 6.1.1。本环境不提供电机命令或 STOP/HELP/STATUS，不能用 `fingerctl.py probe` 验证。

### 3.7 电源

- VM 接外置 5V，VCC 接 ESP32 3V3，所有模块共地。
- STBY 应有硬件下拉，复位/下载期间保持禁用。
- 首次烧录和串口检查断开 VM，仅 USB 供电。

## 4. 固件

### 4.1 环境

| 环境 | 用途 |
|---|---|
| `esp32s3_n16r8` | 默认完整固件，N16R8 |
| `esp32s3_n8r8` | 完整固件，N8R8 |
| `mpu6050_test` | 单只 MPU6050 读取 GPIO17/18；只编译 `src/mpu6050_test.cpp` |
| `tca4_mpu_test` | 旧 TCA 接线诊断；只编译 `src/tca4_mpu_test.cpp` |
| `soft4_mpu_test` | 备选四路软件 I²C 直连诊断；只编译 `src/soft4_mpu_test.cpp`，不能与 TCA 接线混用 |
| `tca9548a_test` | 硬件 I²C TCA + CH0～CH3 动态 IMU 检测；SDA=8、SCL=9、/RESET=10，不碰电机引脚 |
| `imu_motor_calibration` | 同一主程序的受限参数：硬件 I²C＋TCA＋电机，占空比 90/255，单次 MOVE 上限 120ms |
| `native` | 纯 C++ 逻辑测试 |

四个独立诊断文件分别受对应的 `*_TEST_BUILD` 宏保护；完整固件将它们编译为空文件。所有正式运行及受限电机实验始终使用 `src/main.cpp`，不另建主程序。

### 4.2 串口协议

命令以 LF 或 CRLF 结尾，区分大小写。

| 命令 | 行为 |
|---|---|
| `HELP` | 命令列表 |
| `STATUS` | 使能、活动电机、方向、剩余时间、占空比、IMU 后端、单次脉冲上限 |
| `ARM` | 允许后续动作；不启动电机 |
| `MOVE <1..4> <FWD|REV> <ms>` | 指定方向运行，到期自动停止；标定固件上限 120ms，普通固件 2000ms |
| `STOP` | 停止全部电机并解除使能 |
| `IMU <0..3>` | 查询最近一次采样，单行回复 |
| `IMUALL` | 四路最新快照，和只读固件相同的机器协议 |
| `STREAM <0..20>` | 开启推流；0 关闭，电机固件默认不推流 |

- 同一时刻只允许一个电机运动；忙时 `MOVE` 返回 `ERR BUSY`，不排队。
- 上电 DISARMED；未 ARM 的 MOVE 返回 `ERR DISARMED`。
- 完成 MOVE 后保持 ARMED；STOP 解除使能。
- 非法输入返回 `ERR SYNTAX` / `ERR RANGE`，不改变当前动作。
- 空行静默；超过 63 字节的整行丢弃到下一个换行。

空闲状态示例：

```text
STATUS armed=0 active=0 dir=- remaining_ms=0 invert=0,0,0,0 duty=90/255 imu=tca9548a max_ms=120 stream_max_hz=20
```

`MOVE` 的毫秒是通电时间，不是转角。普通固件占空比 170/255；标定固件固定 90/255，均为 20kHz。

### 4.3 IMU 查询

```text
IMU 0 seq=412 t_us=1730000123 age_us=5123 valid=1 ax=0.153 ay=-0.214 az=-9.798 gx=0.002 gy=-0.005 gz=0.010 tempC=29.44
```

- `t_us` 是读取完成时刻的 `esp_timer_get_time()`，不是曝光时刻。
- 加速度 m/s²、角速度 rad/s、温度 °C。
- 量程 ±4g / ±500dps，DLPF 44Hz，divider 9（100Hz 内部输出）。
- 硬件 I²C 100kHz，每 20ms 扫描四路，串口推流最高 20Hz。采集超时时只影响数据新鲜度，不在电机主循环中等待总线。
- 采集在 core0 的 FreeRTOS 任务；主循环 core1 只复制快照。

错误回复：

```text
ERR IMU <ch> <reason>
```

| reason | 含义 |
|---|---|
| `NOT_STARTED` | 采集任务未完成初始化或创建失败 |
| `NO_DATA` | 通道还没有采样 |
| `STALE` | 最新采样超过 50ms |
| `BUS_TIMEOUT` | 最近一次 I2C 事务失败 |
| `WHO_AM_I` | 初始化时 WHO_AM_I 不匹配 |
| `INIT` | WHO_AM_I 正常但配置失败 |

### 4.4 关键配置

`include/config.h`：

```cpp
constexpr bool INVERT_DIRECTION[NUM_MOTORS] = {false, false, false, false};
constexpr uint8_t PWM_DUTY = 170;        // 0..255
constexpr uint32_t PWM_FREQ_HZ = 20000;
constexpr uint32_t MAX_ACTION_MS = 2000;
constexpr uint32_t SERIAL_BAUD = 115200;
constexpr size_t SERIAL_LINE_CAPACITY = 64;
constexpr int IMU_SDA_PIN = 8;
constexpr int IMU_SCL_PIN = 9;
constexpr int IMU_RESET_PIN = 10;
constexpr uint8_t IMU_MUX_ADDR = 0x70;
constexpr uint32_t IMU_I2C_HZ = 100000;
constexpr uint16_t IMU_I2C_TIMEOUT_MS = 20;
constexpr uint8_t IMU_STREAM_MAX_HZ = 20;
constexpr uint32_t IMU_SWEEP_PERIOD_MS = 20;
constexpr uint64_t IMU_STALE_US = 50000;
```

`INVERT_DIRECTION` 任一位翻转都会改变该通道电气方向；已有电机映射档案的极性会失效，需要重新辨识。

## 5. 构建、烧录、串口

### 5.1 串口权限

本机已安装：

- `/etc/udev/rules.d/70-esp32-serial.rules`：CH343 `1a86:55d3` 的 uaccess ACL。
- `/etc/udev/rules.d/99-platformio-udev.rules`：PlatformIO 官方规则。

仓库内规则文件是 `tools/70-esp32-serial.rules`。重新安装：

```bash
sudo install -m 0644 tools/70-esp32-serial.rules /etc/udev/rules.d/70-esp32-serial.rules
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=tty --action=change
getfacl /dev/ttyACM0
pio device list
```

规则文件名必须排在 `71-seat.rules` 之前，否则 uaccess ACL 不生效。

### 5.2 可选：Linux 远程编译 + 本地烧录

```bash
# 完整固件
python3 tools/fingerctl.py remote-build --env esp32s3_n16r8
python3 tools/fingerctl.py fetch --env esp32s3_n16r8 --artifacts-dir artifacts/esp32s3_n16r8
python3 tools/fingerctl.py flash \
  --port /dev/ttyACM0 \
  --motor-power-off \
  --artifacts-dir artifacts/esp32s3_n16r8 \
  --baud 460800
```

```bash
# 单只 MPU6050 测试
python3 tools/fingerctl.py remote-build --env mpu6050_test
python3 tools/fingerctl.py fetch --env mpu6050_test --artifacts-dir artifacts/mpu6050_test
python3 tools/fingerctl.py flash \
  --port /dev/ttyACM0 \
  --motor-power-off \
  --artifacts-dir artifacts/mpu6050_test \
  --baud 460800
```

烧录布局固定：

| 偏移 | 镜像 |
|---|---|
| `0x0` | `bootloader.bin` |
| `0x8000` | `partitions.bin` |
| `0xe000` | `boot_app0.bin` |
| `0x10000` | `firmware.bin` |

`remote-build` 的 rsync 排除 `.git/`、`.pio/`、`artifacts/`、`simulation/`、`.venv/` 和缓存。
`flash` 默认拒绝比源码旧的产物；确需旧产物加 `--allow-stale`。烧录前关闭 CuteCom、`pio device monitor` 等占用 `/dev/ttyACM0` 的程序。

### 5.3 串口检查与监视

```bash
python3 tools/fingerctl.py probe --port /dev/ttyACM0
python3 tools/fingerctl.py monitor --port /dev/ttyACM0
```

- `probe` 只发送 STOP/HELP/STATUS，检查 `armed=0 active=0`，不发送 ARM/MOVE。
- `probe`/`monitor`/`flash` 都需要串口空闲；Windows 使用实际 `COMx`，Linux 使用实际 `/dev/ttyACM0`；其他串口终端先断开。
- `monitor` 调用本机 `pio device monitor`，使用空的临时配置目录，不加载 ESP32 编译平台。
- 备用终端：`--engine pyserial`。
- 本地编译使用 `local-build`；烧录仍通过带断电确认和产物校验的 `fingerctl flash`，不要用 `pio run -t upload` 绕过这些检查。

`python3 tools/fingerctl.py info` 查看路径配置；主机、目录、PIO 路径可用 `FINGERCTL_*` 环境变量覆盖。

### 5.4 已确认的实机结果

| 项目 | 结果 |
|---|---|
| `esptool flash-id` | ESP32-S3，16MB flash，MAC `e0:72:a1:d5:6d:ec` |
| `mpu6050_test` 烧录 | 成功，四镜像哈希校验通过 |
| 串口输出 | `WHO_AM_I=0x70`，随后持续输出加速度/角速度/温度 |
| native 测试 | 5 个套件，51 项通过，含 MPU6500/9250 温度换算 |
| `tca9548a_test` | 硬件 I²C 100kHz、TCA 0x70 全掩码回读通过；CH0～CH3 全部 WHO=0x70，8s 记录 38/38/38/37 帧 |
| 主固件远程编译 | `esp32s3_n16r8`、`imu_motor_calibration` 均为硬件 TCA 后端，同一主程序 |
| `soft4_mpu_test` 历史构建 | 旧直连诊断的 IMUALL 固件 282,688 B；不是当前运行固件 |
| 软件 I²C 临时协议模型 | 四路寄存器读取、重复 START/STOP、末字节 NACK、有符号样本、温度换算、缺失设备隔离、SDA/SCL 卡低处理通过 |
| 最初四路接线验证 | 旧 5Hz 输出采集 15s，MPU0～3 各 62 帧、读取错误 0，四路 `WHO_AM_I=0x70`；加速度模长 9.658～10.120m/s² |

主固件硬件 TCA 版本已烧录验证：四路 `IMU` 返回有效数据和正确换行；8s 20Hz 推流每路各收到 158 帧；推流中 STOP 应答正常，未 ARM 的 MOVE 被拒绝。记录为 `artifacts/esp32s3_n16r8/main-smoke.log`、`main-smoke.json`。采集任务在 core0，电机定时在 core1；启动保持 DISARMED。动态实验切到同一程序的受限编译参数后，必须先确认停机，再用 ask 确认开启 VM，之后不上传固件。

示例输出：

```text
MPU6050 test: SDA=GPIO17 SCL=GPIO18 addr=0x68
WHO_AM_I=0x70
MPU6050 ready
a[  9.34   0.05   3.06] m/s2  g[ -0.052   0.020   0.010] rad/s  t=41.90 C
```


## 6. 仿真

本机现有 Python 环境位于 `simulation/.pixi/envs/default/`。`finger_sim.run` 保持纯虚拟闭环；`finger_sim.host.imu` 专用于四路实物 IMU 驱动的相对姿态显示，不接摄像头、不驱动电机。

### 6.1 环境与命令

```bash
pixi run --manifest-path simulation/pixi.toml build-model
pixi run --manifest-path simulation/pixi.toml demo
pixi run --manifest-path simulation/pixi.toml demo-reversal
pixi run --manifest-path simulation/pixi.toml demo-stop
pixi run --manifest-path simulation/pixi.toml calibrate
pixi run --manifest-path simulation/pixi.toml identify-motors
pixi run --manifest-path simulation/pixi.toml demo-mapped
pixi run --manifest-path simulation/pixi.toml view --interactive --no-occlusion
pixi run --manifest-path simulation/pixi.toml test-scene
```

`demo` 默认 20s，目标 `[6,-6,6,6]` 度，14～17s 黑屏；`demo-reversal` 10s 反向；`demo-stop` 0.45s 取消脉冲。

交互命令：

```text
target 3 -3 3 3
stop
target 6 -6 6 6
quit
```

`target` 四个数按 J1～J4，单位度。`stop` 清除目标并锁存停机；新目标取消旧脉冲。`--tcp-target X Y Z` 使用世界坐标米，只约束末端位置。

退出码：0 到达/显式停止，2 无视觉估计，3 模型不一致，4 位置 IK 不可达，5 超时，6 校准失败，7 初始目标无效，8 电机辨识/映射失败。

### 6.1.1 四路实物 IMU → EKF → 仿真显示

估计器复用远程 `wyyyz@10.126.126.10:~/WS/finger-control/simulation/finger_sim/ekf.py` 的 `JointEkf`；串口解析与传输复用同项目 `host/protocol.py`。没有另写一套姿态融合，也不把 MuJoCo 的模拟传感器或关节真值当作实物输入。

从仓库根目录无界面持续运行（不需要系统 PATH 中有 `pixi`，也不需要打开 MuJoCo）：

```bash
PYTHONPATH=simulation simulation/.pixi/envs/default/bin/python \
  -m finger_sim.host.imu --port /dev/ttyACM0
```

仅在需要三维展示时追加 `--viewer`；默认只运行采集和 EKF，持续写出测量、估计和状态文件。

已有 Pixi 命令时也可用：

```bash
pixi run --manifest-path simulation/pixi.toml imu-live --port /dev/ttyACM0
pixi run --manifest-path simulation/pixi.toml imu-view --port /dev/ttyACM0
pixi run --manifest-path simulation/pixi.toml imu-record --port /dev/ttyACM0
```

- 固件支持 `IMUALL` / `STREAM 20` 即可：`soft4_mpu_test` 只读环境或当前电机固件。串口不能被 CuteCom 或另一进程同时读取。
- 未加载标定档案时，默认声明 MPU0～3 分别位于 link1～4；`--channel-joints` 可改声明，但不会因此变成已测映射。
- 启动静置至少 2s 测当次陀螺零偏。无档案时仅按重力对齐倾斜，输出 `heading_observed=false`、`channel_mapping_verified=false`。
- 有实物实验生成的 `profile.json` 时追加 `--calibration <profile.json路径>`，自动加载通道映射和完整安装旋转，不再以名义航向替代实测结果；仍在启动时重测零偏。底座和安装不变，启动时回到档案参考姿态。
- 四路数据进入原有 20 状态 EKF：`[q(4), qdot(4), gyro_bias(12)]`；按设备时间差预测，使用真实陀螺和准静态重力方向更新。没有视觉时状态叫 `imu_relative`，不冒充视觉 `tracked`。
- MuJoCo 只用估计角度设置 CAD 的 `qpos` 并执行 `mj_forward` 显示；不运行电机控制或动力学闭环。该入口只请求 `STREAM 20`，不发送 ARM/MOVE/STOP。
- 250ms 内没有新鲜数据即显示 `stale`，清零显示速度、冻结最后角度；设备时钟回退则退出，要求重新建立参考，不能继续跨重启积分。
- 查看器显示通道新鲜度、四关节角度和相对参考状态。按 **R** 静置重新归零，关闭窗口或 Ctrl+C 退出。
- 输出目录默认 `simulation/results/live-imu/`：`measurements.jsonl` 保存真实测量和设备时间戳，`trace.csv` 保存估计角度，`reference.json` 保存启动零偏/重力对齐，`live.json` 是当前状态，退出后写 `report.json`。

已执行：实物无界面链路连续运行约 12s，四路各收到 226 份测量，完成 188 次 EKF 更新，接受 752 次陀螺和 752 次重力方向观测，拒绝数均为 0；相关 17 项测试通过。记录见 `simulation/results/live-imu-smoke/`。无窗口持续运行可写入 `simulation/results/live-imu-headless/`；未用摄像头测量实物角度误差。

### 6.1.2 笔记本视觉：YOLOE + XFeat

视觉入口在 `simulation/vision/`，用 **uv** 单独管理 Python 3.11 环境，不修改已有 Pixi 仿真环境。普通依赖使用 USTC，PyTorch/torchvision 使用南京大学镜像；Windows 默认 CUDA 12.8，Linux 保留 CPU。安装与启动命令见本文开头，源配置位于 `simulation/vision/pyproject.toml`。

从仓库根目录运行：

```bash
uv sync --project simulation/vision
uv run --project simulation/vision python simulation/vision/setup_models.py
uv run --project simulation/vision python simulation/vision/live.py
```

Windows 相机默认索引 `0`，Linux 默认 `/dev/video0`；显示/推理图像为 640×360，CPU 侧默认 4 线程。`--device cuda:0` 显式选择 NVIDIA GPU，`--device cpu` 显式选择 CPU。按 **R** 框选机械手并按 Enter，建立视觉参考；**C** 清除参考，**Q/Esc** 或窗口关闭按钮正常退出（状态码 0）。黄色框/区域是 [YOLOE-26n](https://docs.ultralytics.com/models/yoloe/) 的视觉提示检测/分割；绿色点是 [XFeat](https://github.com/verlab/accelerated_features) 学习特征，紫色线是经二维 RANSAC 筛选的参考帧对应。

不使用人体 YOLO Pose 的关键点冒充机械关节。这里输出的是检测和二维图像对应，尚未作为三维视觉观测送入 EKF；现有贴纸也可能贡献 XFeat 特征，不能据此宣称已验证无标记姿态估计。

`--roi X Y WIDTH HEIGHT` 可在启动时给定显示图像坐标中的参考框；`--no-window --seconds 20` 用于无界面实测。结果默认写入 `simulation/results/learned-vision/{live.json,preview.jpg,report.json}`，包含真实检测置信度、特征匹配/内点数、耗时和处理频率。权重及上游 XFeat 源码下载到被忽略的 `simulation/vision/models/`，`downloads.json` 记录来源、固定版本和 SHA256。

本机 CPU 4 线程实测：640×360 图像、YOLOE 输入 416，20s 处理 187 帧（9.35 FPS）；最近 120 帧耗时中位数为 YOLOE 32.8ms、XFeat 45.9ms。报告在 `simulation/results/learned-vision-smoke/report.json`。检测框存在漏检，框选参考需对应当前机械手位置；以上是运行速度，不是检测准确率或三维姿态精度。

窗口生命周期回归：`uv run --frozen --project simulation/vision python -m unittest discover -s simulation/vision/tests -v`。已通过真实 Qt 窗口创建、显示、销毁后检查退出的测试；无桌面显示时跳过该 GUI 测试。

### 6.1.3 自动 IMU 映射与安装标定（实物电机实验）

入口：`finger_sim.host.calibrate_imu`。四块传感器必须分别固定在四个串联连杆，底座固定并按 CAD 方向放正，关节两方向都有微动余量。初始 `--reference-pose-deg 0 0 0 0` 是声明的参考，不是实测绝对零位。

先断开电机 VM、保留 USB，构建和烧录受限固件；确认启动停机后再恢复 VM：

```bash
python3 tools/fingerctl.py remote-build --env imu_motor_calibration
python3 tools/fingerctl.py fetch --env imu_motor_calibration --artifacts-dir artifacts/imu_motor_calibration
python3 tools/fingerctl.py flash --port /dev/ttyACM0 --motor-power-off --artifacts-dir artifacts/imu_motor_calibration --baud 460800
python3 tools/fingerctl.py probe --port /dev/ttyACM0
PYTHONPATH=simulation simulation/.pixi/envs/default/bin/python \
  -m finger_sim.host.calibrate_imu --port /dev/ttyACM0 --execute
```

实验前关闭其他串口读取进程。程序检查 STOP/STATUS 应答和标定固件的 90/255 占空比、120ms 上限；静置 3s，再按原始 M1～M4 分别正反向短脉冲。默认每方向 4 次，第一次 20ms、其余 40ms，每次等待 350ms。数据过期 150ms、角速度超过 2rad/s 或观测累计运动超过 5°时停止。没有电流/限位反馈，脉冲时间上限不等于机械角度硬限。

通过各电机影响的 IMU 集合（4、3、2、1，且必须嵌套）同时辨识电机/关节、IMU/连杆映射；用正反转轴及重力，枚举电机极性并拟合四个 `R_body_sensor`。反转不一致、运动不足、耦合导致无法唯一辨识、安装航向不可观时不生成有效档案。

结果在 `simulation/results/imu-calibration/<时间>/`：`measurements.jsonl`、`events.jsonl`、`report.json`；仅辨识成功时生成 `profile.json`。档案含映射、极性、安装旋转、陀螺零偏与噪声、拟合残差和 CAD 绑定。未做加速度计六面偏置/比例标定，也未测绝对关节零位。用上述只读 EKF 命令追加 `--calibration` 即可消费结果，不会启动电机。

验证：22 项 Python 测试、50 项 native 测试通过；包含未知排列/任意安装旋转恢复、反转错误和耦合拒绝、航向不可观拒绝，以及标定档案进入原有 EKF 后的四关节运动。

### 6.2 CAD 几何与 DH

输入：`机器手2.STEP`（主模型）、`机器手2.IGS`（轴线交叉核对），单位毫米。
分析产物：`simulation/analysis/step_geometry.json`、`hand_dh.json`、`iges_validation.json`、`cad_axes_side.png`。

```bash
pixi run --manifest-path simulation/pixi.toml analyze
```

标准 DH：`A_i = Rz(q_i + theta_offset_i) Tz(d_i) Tx(a_i) Rx(alpha_i)`，关节 i 轴为 `z_(i-1)`。
`q=0` 是当前 CAD 导出姿态，不是编码器零位或完全伸直姿态。

| 关节 | a / mm | d / mm | alpha / 度 | theta_offset / 度 |
|---|---:|---:|---:|---:|
| J1 | 22.012492 | 0 | 90 | 0 |
| J2 | 41.012433 | 4.000000 | -90 | -8.845288 |
| J3 | 38.835551 | 0 | 0 | 9.056729 |
| J4 | 47.078917 | 1.512492 | 0 | -61.985155 |

- J2 是横摆轴，J1/J3/J4 是屈伸轴；相邻输出轴夹角 90°/90°/0°。
- 四电机实例沿链：`Part__Feature`、`Part__Feature003`、`Part__Feature012`、`Part__Feature018`。
- 指尖 TCP：`Part__Feature011` 远端平面中心，局部坐标 `[18.5, 47.012492197250495, -2.5]` mm；不是 IMU 安装点。
- 运行时运动学以 `finger.urdf` + Pinocchio 为准，DH 表只作 CAD 分析记录。

### 6.3 关键文件

| 路径 | 内容 |
|---|---|
| `simulation/models/finger.xml` | MJCF：CAD 网格、四关节、定力矩、相机、4×IMU |
| `simulation/models/finger.urdf` | Pinocchio 使用的同一关节链 |
| `simulation/models/manifest.json` | 单位、关节顺序、标记/IMU/TCP 固定变换 |
| `simulation/models/markers/` | `DICT_4X4_50` 标记 PNG |
| `simulation/scene_config.json` | 相机、标记、IMU 安装、参考动力学、控制预算 |
| `simulation/finger_sim/control.py` | 定时脉冲、单轴修正、反馈门控、位置 IK |
| `simulation/finger_sim/calibration.py` | 静置、微动、相机/标记变换拟合 |
| `simulation/finger_sim/estimation.py` | 像素 + 4×IMU 关节状态估计 |
| `simulation/finger_sim/motor_mapping.py` | 电气通道置换/极性辨识 |
| `simulation/finger_sim/run.py` | 闭环引擎、无界面评估、查看器 |
| `simulation/finger_sim/ekf.py` | 从远程用户实现复用的关节空间 EKF |
| `simulation/finger_sim/host/protocol.py` | 复用的 POSIX 串口、IMUALL 解析；只读模式不 ARM |
| `simulation/finger_sim/host/imu.py` | 无摄像头实物 IMU 接入、静置参考、EKF 与 CAD 查看器 |
| `simulation/results/` | 运行报告、CSV、PNG；不纳入 Git |

运行时只有一套运动学：Pinocchio 4.1.0 从 URDF 计算位姿/雅可比；MuJoCo 3.17.0 负责动力学、相机和传感器；OpenCV 4.14 做 ArUco/PnP；SciPy 做拟合/IK。

### 6.4 闭环与校准

- 控制器只读估计角度、角速度、时间戳、观测质量；不读 MuJoCo `qpos`。
- 执行器只接收电机编号、方向、通电时长；仿真固定 ±0.03 Nm。
- 每次只驱动误差最大的轴，脉冲 10～80ms；结束后至少等 80ms 并取得新健康观测。
- 运动需满足 `tracked`、相机已标定、观测秩 4、观测年龄 ≤150ms、连续 3 个不同时间戳健康帧。
- 丢视觉/欠秩/过期/乱序会取消活动脉冲；恢复后重新累计 3 帧。
- 进入误差容限先关断脉冲，静置并累计有效帧后才报 `converged`。

装配校准：

- 操作者把手指放到可重复参考姿态并保持静止。
- 先估陀螺零偏，再从 ID0 图像初始化相机。
- J1～J4 逐轴执行 `+3,-3,-3,+3` 组脉冲，每组 3 个 12ms 脉冲，脉冲后静置 120ms。
- 每轴最大偏离 1.5°，最小有效激励 0.3°，累计通电预算 180ms。
- 用 imu_j4 陀螺和 Pinocchio 关节轴校验，联合多帧角点拟合相机六维外参和标记安装修正。
- 校准文件默认 `simulation/results/calibrate/calibration.json`。

### 6.5 电机接线辨识

目的：只凭真实渲染像素和带噪 IMU 包，求每个原始电气通道驱动的逻辑关节（四选一置换）和极性。

- 必须先声明参考姿态 `--reference-pose-deg`；参考姿态要有关节范围内的双侧余量。
- 逐通道发 3 个 12ms 正向脉冲 + 3 个负向回程脉冲，每次后静置 120ms。
- 分类依据是全链角点位移与四种关节假设的投影残差；陀螺只做偏离/回程监督，不参与分类。
- 结果档案 `finger-motor-mapping-1`，带 `source="simulation"`。
- 仿真真值示例：`joint_to_channel=[1,3,0,2]`，`direction_signs=[1,1,-1,-1]`。

| 门限 | 值 |
|---|---:|
| `stationary_s` / `pulse_s` / `pulse_count` / `settle_s` | 0.3s / 12ms / 3 / 120ms |
| `max_excursion_deg` | 1.5° |
| `min_excitation_deg` | 0.3° |
| `max_on_time_per_channel_s` | 0.10s |
| `required_good_frames` | 3 |
| `max_fit_rmse_px` | 0.25px |
| `min_candidate_margin_px` | 0.06px |
| 相机观测年龄 | 150ms |
| 陀螺新鲜度 | 20ms |

### 6.6 仿真已验证结果

| 场景 | 结果 |
|---|---|
| 40ms 单脉冲 / 提前取消 | J1 约 0.688° / 0.344°；到期/取消后驱动为零 |
| 默认闭环 / 目标换向 | 到达目标；反向约 15.368s 再收敛 |
| 动作中 STOP | 0.450s 取消 0.480s 到期脉冲；累计通电 0.210s |
| 黑屏 0.1～0.6s | 0.100s 取消脉冲；恢复健康帧后继续并收敛 |
| 微动校准（种子 20261026） | 203 帧；四轴最大偏离 0.6193°；每轴通电 144ms |
| 4×IMU 校准闭环 | 估计 RMSE `[0.05,0.154,0.103,0.329]°`；TCP 0.395mm；16 脉冲；遮挡 90 帧 `predicted` |
| 辨识 `identify-motors` | 恢复 `[1,3,0,2]` / `[1,1,-1,-1]`，与真值一致 |
| `demo-mapped` | 辨识→校准→闭环 exit 0；重投影 1.185→0.175px；目标收敛 |
| 原生查看器 | 显示 CAD/标记；终端目标可再次收敛；15s 自动关闭 |

仿真回归入口：`pixi run --manifest-path simulation/pixi.toml test-scene`；测试文件在 `simulation/tests/`。

## 7. 相机

### 7.1 当前：Jetson CSI（192.168.123.27）

- 登录 `wyyyz@192.168.123.27`，L4T 32.7.6。
- CSI `/dev/video0`，IMX219。
- GStreamer 有 `nvarguscamerasrc`、`nvvidconv`、`jpegenc`、`nvv4l2h264enc`、`matroskamux`、`tcpserversink`。
- Jetson OpenCV 没有 `cv2.aruco`；实物标记检测未接入闭环。
- 默认固定 `sensor-mode=4`（1280x720@30）；不指定会误选 mode 5（720p@120）。

推流：

```bash
scp simulation/scripts/stream_jetson.sh simulation/scripts/capture_jetson.sh wyyyz@192.168.123.27:/home/wyyyz/

ssh -tt wyyyz@192.168.123.27 'bash /home/wyyyz/stream_jetson.sh --test-pattern'
ssh -tt wyyyz@192.168.123.27 'bash /home/wyyyz/stream_jetson.sh'
ssh -tt wyyyz@192.168.123.27 'bash /home/wyyyz/stream_jetson.sh --max-resolution'
```

本机接收：

```bash
# 终端1：SSH 隧道
ssh -N -L 127.0.0.1:8081:127.0.0.1:8081 wyyyz@192.168.123.27

# 终端2：在 simulation/ 目录接收
cd simulation
pixi run python -m finger_sim.jetson_camera --frames 60 --save /tmp/jetson-last-frame.png
ffplay tcp://127.0.0.1:8081
```

拍照：

```bash
ssh wyyyz@192.168.123.27 'bash /home/wyyyz/capture_jetson.sh /home/wyyyz/finger-jetson-camera.jpg'
scp wyyyz@192.168.123.27:/home/wyyyz/finger-jetson-camera.jpg /tmp/
```

已实测：720p 测试图案和最大分辨率 3264x2464 推流端到端成功；720p 60 帧、8MP 42 帧。接收端 PTS 不是曝光时刻，不能当控制新鲜度门。当前实拍镜头对着天花板，尚未标定内参/对准手指。

### 7.2 历史：平板 scrcpy（非当前路径）

`simulation/finger_sim/tablet_camera.py` 和 `simulation/scripts/setup_scrcpy.sh` 保留作历史记录：ADB + scrcpy v5.0.1 + Matroska FIFO + PyAV 最新帧槽。

```bash
bash simulation/scripts/setup_scrcpy.sh
cd simulation
pixi run python -m finger_sim.tablet_camera inspect --json results/tablet-camera-inspect.json
pixi run python -m finger_sim.tablet_camera capture --output /tmp/tablet-cam --seconds 5
```

该路径未接入闭环，当前不再使用。

## 8. 测试

```bash
# native C++ 逻辑测试（远程）
python3 tools/fingerctl.py remote-test

# 仿真场景测试
pixi run --manifest-path simulation/pixi.toml test-scene
```

native 套件：`test_motion`、`test_tb6612map`、`test_imu_codec`、`test_protocol`、`test_linereader`；最近一次 51 项全部通过。

## 9. 当前限制

- 实物闭环未接通；闭环、校准、辨识的数值结果都来自 MuJoCo 仿真。
- GPIO17/18 是完整固件的 M2 IN2 / M4 PWM，不能与 `mpu6050_test` 同时使用。
- TCA9548A 通道↔关节、电机 M1～M4↔关节、机械零位、方向都未在实物上标定。
- 仿真未辨识质量、惯量、摩擦、回差、减速比、机械限位；J1/J3/J4 ±35°、J2 ±20° 只是软件探索范围。
- Jetson 相机未标定内参，未对准手指，Jetson OpenCV 无 ArUco。
- `fingerctl flash` 的镜像布局固定为 16MB/N16R8；N8R8 需要改 `FLASH_SIZE`/分区或用 esptool 显式指定 8MB。
- Pixi 锁定 `linux-64`；未验证老版 Jetson Nano ARM/JetPack。

## 主程序定版：IMU＋电机，摄像头可选

唯一正式入口为 `src/main.cpp`，采集实现为 `src/imu_array.cpp`。IMU 与四电机控制是固定功能；摄像头仅作为上位机可选测量，不是 ESP32 启动、IMU 读取或电机实验的前提。独立诊断固件仅用于排障，不是新主程序。

当前接线：TCA SDA→GPIO8、SCL→GPIO9、/RESET→GPIO10，地址 0x70；IMU 分别接 CH0～CH3，每通道自动检测 0x68/0x69。硬件 I²C 100kHz、超时 20ms；每路目标采样 50Hz，`STREAM 20` 保持原 `IMUALL` 协议。WHO=0x70/0x71 使用 21°C、333.87 LSB/°C 温度换算。主固件保持启动时初始化一次：缺失通道接好后重启；动态接入排障可用 `tca9548a_test`。

`esp32s3_n16r8` 保持常规 170/255、2000ms 参数；`imu_motor_calibration` 只把同一程序的参数改为 90/255、120ms，不另建入口。电机引脚、ARM/MOVE/STOP 语义不变。所有硬件 I²C 访问留在 core0 的采集任务；core1 只读取快照并处理电机定时。单通道查询补齐 CRLF，避免读取端一直等待换行。

常规主程序已远程编译、烧录及前台串口验证：51 项 native 测试通过；四路 IMU 查询有效；8s 20Hz 推流每路 158 帧且设备序号/时间戳递增，推流期间 STOP 正常，未 ARM 的 MOVE 被拒绝。记录在 `artifacts/esp32s3_n16r8/main-smoke.json`。没有在这一步启用电机。

```bash
python3 tools/fingerctl.py remote-build --env esp32s3_n16r8
python3 tools/fingerctl.py fetch --env esp32s3_n16r8 --artifacts-dir artifacts/esp32s3_n16r8
# 电机 VM 断开、仅 USB 供电时烧录
python3 tools/fingerctl.py flash --port /dev/ttyACM0 --motor-power-off --artifacts-dir artifacts/esp32s3_n16r8 --baud 460800
```

电机动态辨识先构建/烧录 `imu_motor_calibration`，确认 STOP、STATUS 及四路新鲜数据，再由 ask 确认打开电机电源；供电后不再上传固件。前台串口执行、不使用摄像头；若需改用局域网，先停机并告知用户。仅辨识安装顺序时运行：

```bash
PYTHONPATH=simulation simulation/.pixi/envs/default/bin/python \
  -m finger_sim.host.calibrate_imu --port /dev/ttyACM0 --execute --mapping-only
```

该命令使用前台串口轮询，错误直接传播并执行 STOP；默认每方向 4 次短脉冲（首次 20ms，其余 40ms），静置 3s 测零偏，测得运动达到 5°、数据过期 150ms 或角速度超过 2rad/s 时停止。要求底座固定、每个串联连杆各装一块 IMU、关节双向有余量；无法唯一辨识时报告失败，不强行输出排列。成功时生成 `mapping.json`，给出通道到连杆及电机到关节的排列。它不是安装旋转/绝对零位标定档案，不能当作 `profile.json` 加载。

受限参数预检也已通过：`duty=90/255 max_ms=120 imu=tca9548a`，3s 静置采集四路各 61 帧，前台串口命令应答正常，最后 STOP 确认为 DISARMED；尚未在此预检中启用电机。

### 无摄像头动态测试记录（2026-11-14）

在用户通过 ask 确认开启 VM 后，使用同一主程序的受限参数，前台串口执行，不使用摄像头或局域网；没有在电机供电后上传固件。

| 实验记录目录（`simulation/results/imu-mapping/` 下） | 计划激励 | 实际中止原因 |
|---|---|---|
| `20261114-211731` | 每方向 4 次，首个 20ms、其余 40ms | M1 第二个脉冲期间，MPU0 累计运动路程超过 5° |
| `20261114-212027-20ms` | 经再次授权，每方向 2 次 20ms | M1 第二个脉冲期间，MPU1 累计运动路程超过 5° |

两次均收到 STOP 应答；最终再次确认 `armed=0 active=0 remaining_ms=0`，并关闭 STREAM。`measurements.jsonl`、`events.jsonl`、`report.json` 保存原始数据和失败原因，`abort-analysis.json` 保存离线积分分析。保护统计的是去零偏后角速度的积分路程，包含往复振动，不能当作单向关节角。

M2～M4 尚未激励，M1 反向也未完成，因此完整通道↔连杆、电机↔关节排列仍未确认，不能生成有效安装顺序。用户选择本次结束并计划关闭 VM，不追加盲试或放宽限值；后续先检查固定、安装及机构振动。

后续测试授权：在电机供电已确认、机构就绪且没有未排除的保护/故障时，可直接执行既定限值内的电机测试，不再逐轮 ask。涉及固件上传仍须先断开 VM，上传后用 ask 确认恢复供电。触发保护后先停机分析，不把“可直接测试”解释为可忽略保护或自动放宽限值。

## 无 ArUco 视觉选型：复杂背景仿真

新增离线评测入口 `simulation/finger_sim/vision_benchmark.py`；`simulation/vision/benchmark_features.py` 执行实际 KLT、XFeat、混合跟踪及 YOLOE，`simulation/finger_sim/vision_edge.py` 执行 CAD 边缘拟合。没有更换主固件、连接实物相机或启用电机。

评测直接渲染现有机械指 CAD，隐藏 ArUco 及其安装夹具，所有连杆使用相同灰色材质。图像为 480×360；背景使用 OpenCV 公开样例照片，下载 URL/SHA256 随数据保存。覆盖纯色、照片杂物、运动干扰、亮度变化/模糊、局部遮挡、完全遮挡后恢复、快速运动。另加同色干扰物及末端色点局部被遮挡场景。合成遮挡会修改输入图像，不把仿真分割/未来关节角提供给跟踪器。

相机外参通过底座 CAD 对应点加 0.25px 点击噪声后 PnP 求解，不直接使用真实相机位姿。估计器已知 CAD、固定底座、内参及初始参考姿态 q=0；仿真真值只在产生预测后用于评分。这不是未知初始姿态的自动初始化实验。

### 对比结果

首轮 7 类场景，每类 30 帧，共 210 个时刻。表中“受理”要求输出完整四关节姿态；RMSE **只统计受理帧**，不能脱离覆盖率比较；“误受理”定义为受理但任一关节误差超过 5°。双视角是两台标定相机的联合重投影拟合，不是额外深度传感器。

| 方法 | 受理率 | 关节 RMSE | TCP RMSE | 误受理 |
|---|---:|---:|---:|---:|
| 单目 KLT＋CAD | 55.7% | 6.10° | 10.59mm | 83 |
| 单目 XFeat＋CAD | 32.4% | 7.95° | 7.86mm | 15 |
| 单目混合特征＋CAD | 31.9% | 7.78° | 7.17mm | 20 |
| 双视角混合特征＋CAD | 31.4% | 5.72° | 1.85mm | 6 |
| 单目参考标定色点＋CAD | 84.8% | 0.61° | 0.79mm | 0 |
| 双视角色点＋CAD | 89.5% | 0.52° | 0.44mm | 0 |

直接 CAD 边缘法只受理 3.8%，有 6 帧误受理；YOLOE 掩膜辅助边缘法没有受理完整姿态。分割轮廓好看不等于能稳定解算关节。

色点方法增加每连杆一个不同颜色的 6mm 球状标记，没有二维码/二进制编码，但**不是无标记方法**。必须先在已知 q=0 的首帧校准各相机的色点参考锚点；只使用名义 CAD 色点位置时，首轮单目误受理达 169 帧。相机/安装标定不可省略。平面贴纸、真实材质和光照效果尚未验证。

换用两张新照片、新随机种子及新轨迹的留出集，以及专门同色干扰回归：

| 数据集 / 方法 | 受理率 | 关节 RMSE | TCP RMSE | 误受理 |
|---|---:|---:|---:|---:|
| 留出集 280 帧 / 单目色点 | 84.3% | 0.80° | 0.77mm | 4 |
| 留出集 280 帧 / 双视角色点 | 93.9% | 0.50° | 0.46mm | 0 |
| 同色干扰 40 帧 / 单目色点 | 32.5% | 0.35° | 0.52mm | 0 |
| 同色干扰 40 帧 / 双视角色点 | 92.5% | 0.38° | 0.46mm | 0 |

单目留出集的 4 帧大误差均发生于光照/模糊场景；很低的重投影残差仍可能掩盖关节角误差。单目同色干扰主要表现为拒绝/不能持续恢复，不能只看其低 RMSE。双视角假设局部遮挡只挡住主视角；两视角同时完全遮挡时所有方法均未受理。

同色干扰最初也触发一次双视角误受理，已增加已识别标签的一致性门限：所有色点必须满足几何一致性，使用 1px 坐标噪声预算的 99% χ² 残差门限；可观测性只在几何内点上计算。该场景属于修复后的**回归验证**，不是独立留出；噪声预算也不是实物标定出的置信保证。最后一次留出集单/双视角中位处理时间约 16/29ms，不含渲染、图像 I/O、相机传输和实际融合，不等于实机帧率。

### 推荐及边界

默认沿用现有单 RGB 相机：优先采用**非编码色点观测＋CAD 四自由度约束＋IMU**，而不是把 YOLOE/XFeat 的二维匹配当作关节真值。视觉校正长期漂移及位置，IMU 提供高频运动信息；视觉丢失时明确无有效视觉测量，不能把保持的旧姿态当新测量。IMU 融合、实际相机标定及实物色标验证尚未在本次实现/验证，不能据此开启视觉电机闭环。

若要求复杂遮挡时仍持续获得完整四关节姿态，双视角更合适，但需第二台已标定、时间同步的相机；没有默认当前硬件具备。现实金属反光、动态曝光/白平衡、滚动快门及两视角相关遮挡仍是未验证风险。以上毫米误差仅为合成数据结果，不是实机精度承诺。

### 复现

在仓库根目录执行，使用现有仿真环境及已安装的视觉环境/本地预训练权重。输出图片、预测及报告位于忽略的 `simulation/results/vision-benchmark/`：

```bash
MUJOCO_GL=egl PYTHONPATH=simulation simulation/.pixi/envs/default/bin/python \
  -m finger_sim.vision_benchmark prepare \
  --output simulation/results/vision-benchmark/clutter-v1 --frames 30
simulation/vision/.venv/bin/python -u simulation/vision/benchmark_features.py \
  --dataset simulation/results/vision-benchmark/clutter-v1/dataset.json \
  --output simulation/results/vision-benchmark/clutter-v1/features.json --threads 4
PYTHONPATH=simulation simulation/.pixi/envs/default/bin/python \
  -m finger_sim.vision_benchmark score \
  --output simulation/results/vision-benchmark/clutter-v1 \
  --features simulation/results/vision-benchmark/clutter-v1/features.json

# 新背景、新轨迹；仅评估色点，不需要重新运行神经网络
MUJOCO_GL=egl PYTHONPATH=simulation simulation/.pixi/envs/default/bin/python \
  -m finger_sim.vision_benchmark prepare \
  --output simulation/results/vision-benchmark/clutter-holdout --frames 40 --holdout
PYTHONPATH=simulation simulation/.pixi/envs/default/bin/python \
  -m finger_sim.vision_benchmark score \
  --output simulation/results/vision-benchmark/clutter-holdout --methods color_ref color_ref_stereo

MUJOCO_GL=egl PYTHONPATH=simulation simulation/.pixi/envs/default/bin/python \
  -m finger_sim.vision_benchmark prepare \
  --output simulation/results/vision-benchmark/clutter-samecolor \
  --frames 40 --holdout --scenarios same_color_distractors
PYTHONPATH=simulation simulation/.pixi/envs/default/bin/python \
  -m finger_sim.vision_benchmark score \
  --output simulation/results/vision-benchmark/clutter-samecolor --methods color_ref color_ref_stereo
```

每个目录的 `report.json` 保存逐场景指标、假设及来源，`predictions.json` 保存逐帧受理状态；拒绝帧中保留的上一姿态不得作为有效输出。算法参考：[XFeat](https://github.com/verlab/accelerated_features)、[FoundationPose](https://github.com/NVlabs/FoundationPose)、[OpenCV 背景来源](https://github.com/opencv/opencv/tree/4.x/samples/data)。FoundationPose 是 RGB-D 刚体姿态路线，未作为现有单目四关节系统的即插即用方案。

### 笔记本摄像头实测：1280×720 无 ArUco 检测

新增 `simulation/vision/live_benchmark.py`，直接复用 `benchmark_features.py` 的 YOLOE、XFeat、KLT、混合跟踪组件，在笔记本摄像头原生分辨率上运行；不打开串口、不启用电机，也不输出三维关节姿态。

相机为 `Integrated_Webcam_HD`，MJPG 1280×720@30；手动参考框 `630 30 175 550`。12.03s 共处理 66 帧（5.49Hz）。YOLOE 在 66/66 帧检出机械指，XFeat 每帧保留 96 个对应（达到上限截断），KLT 与混合跟踪同样为 96。耗时中位数：XFeat 提取 135.8ms、匹配 0.5ms、YOLOE 28.5ms；参考帧 XFeat 提取 171.2ms。

实景置信度明显低于合成图：仿真的 `conf=0.25` 在该参考框下无任何检出，`conf=0.10` 时参考帧置信度约 0.18～0.24。因此 `live_benchmark.py` 的 `--conf` 默认 0.10，这是实景阈值，不能沿用仿真值，也未做误检率标定。预览和 YOLOE 参考掩膜见 `simulation/results/laptop-vision-hires/`。

局限：测试为静态场景和手动 ROI 初始化，相机未标定；5.5Hz 只能用于演示/离线检查，不能直接做视觉电机闭环。后续需要实测动态运动、遮挡和真实色点标定，并明确该二维检测到四关节姿态的解算链路。
