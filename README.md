# 单指四电机控制

本地源码：`/home/wyyyz/WS/finger-control`，已初始化 Git。
远程构建：`wyyyz@10.126.126.10:/home/wyyyz/WS/stm32-platformio/finger-control`。
父目录中的 STM32 工程不变；仅复用它的 PlatformIO Python 环境和包缓存。

## 硬件与引脚

目标为 ESP32-S3-DevKitC-1 N16R8，16MB Flash、8MB OPI PSRAM。
平台固定为 `espressif32@6.12.0`，Arduino core 2.0.17；纯逻辑测试使用 `native@1.2.1`。
串口为 UART0 经独立 USB 串口桥，115200、8N1。

| 电机编号 | 驱动通道 | PWM GPIO | IN1 GPIO | IN2 GPIO | STBY GPIO |
|---|---|---:|---:|---:|---:|
| M1 | U3 / A | 21 | 14 | 15 | 42 |
| M2 | U3 / B | 20 | 16 | 17 | 42 |
| M3 | U4 / A | 19 | 4 | 5 | 41 |
| M4 | U4 / B | 18 | 13 | 12 | 41 |

这是**单根手指的四个电机**，占用两块 TB6612。编号暂不代表具体屈伸或横摆关节。
GPIO19/20 已用于 PWM，不可同时连接原生 USB 数据线；固件关闭 USB CDC。
WROOM-32 没有 GPIO41/42，本配置不可直接用于 WROOM-32。

VM 接外置 5V，VCC 接 ESP32 的 3V3，所有模块共地。首次烧录、串口检查期间断开 VM，仅 USB 供电。
同时接入 USB 和外置 5V 前，应确认开发板具备电源隔离，不能直接并联两路 5V 或向 USB 回灌。
STBY 应有硬件下拉，确保复位和 ROM 下载阶段也保持禁用；新固件只能控制其运行之后的引脚状态。

## 串口协议

每条命令以 LF 换行结束，也接受 CRLF。区分大小写。

| 命令 | 行为 |
|---|---|
| `HELP` | 查看命令格式 |
| `STATUS` | 查看使能、活动电机、方向、剩余时间、反向开关和固定占空比 |
| `ARM` | 允许后续动作，本命令本身不启动电机 |
| `MOVE <1..4> <FWD或REV> <毫秒>` | 指定方向运行指定时间，结束后自动停止 |
| `STOP` | 停止全部电机并解除使能 |

动作时长范围为 1～2000ms。它是**通电运行时间，不是转角**；惯性、负载和摩擦会影响机械运动。
同一时刻只允许一个电机运动，忙时新 MOVE 返回 `ERR BUSY`，不排队、不切换电机、不延长当前动作。
上电为 DISARMED，无启动动作、无电机自检；未 ARM 的 MOVE 返回 `ERR DISARMED`。
完成一次 MOVE 后保持 ARMED，STOP 则解除使能。

正常回复为 `OK ARMED`、`OK MOVE ...`、`OK STOPPED`。
非法输入返回 `ERR SYNTAX` 或 `ERR RANGE`，不改变当前动作。空行静默；超过63字节的整行丢弃至下一个换行。

空闲状态示例：

```text
STATUS armed=0 active=0 dir=- remaining_ms=0 invert=0,0,0,0 duty=170/255
```

只有用户确认机械、电源和干涉情况后，才手动执行 ARM/MOVE。
初次机械试验宜从很短的时间开始；没有编码器、限位或电流反馈，软件不能判断是否已碰撞或堵转。

## 快速切换方向

所有硬件参数集中在 [`include/config.h`](include/config.h)：

```cpp
constexpr bool INVERT_DIRECTION[NUM_MOTORS] = {false, false, false, false};
```

四个位置依次对应 M1、M2、M3、M4。哪个电机方向相反，就把对应项改为 `true`，重新远程编译、下载并烧录。
FWD/REV 是逻辑方向，不预设实际的弯曲/伸直含义。

`PWM_DUTY` 为固定驱动占空比，当前170/255，20kHz；串口不提供速度参数。
`MAX_ACTION_MS` 是最大单次运行时间。`SERIAL_LINE_CAPACITY` 是接收缓冲容量。
计时不使用 `delay()`，使用无符号时间差处理 millis 回绕；串口输入按批读取，发送空间不足时丢弃诊断回复，避免串口输出阻塞停机检查。
毫秒定时受主循环调度影响，不是硬实时或安全认证的停机机制。

## 远程编译，本地烧录

本机 PlatformIO：`~/.platformio/penv/bin/pio`，也可用 `~/.local/bin/pio`。
本机 esptool：`~/.platformio/penv/bin/esptool`。
远程 PlatformIO：`/home/wyyyz/WS/stm32-platformio/.venv/bin/pio`。
远程共享缓存通过 `PLATFORMIO_CORE_DIR=/home/wyyyz/WS/stm32-platformio/.platformio` 指定，不继承父工程的配置。

在工程目录执行：

```bash
python3 tools/fingerctl.py remote-build
python3 tools/fingerctl.py remote-test
python3 tools/fingerctl.py fetch
```

`remote-build` 同步源码后在远程运行 PlatformIO；`remote-test` 在远程运行纯C++测试，不连接开发板。
同步排除 Git、缓存和产物，不使用 `rsync --delete`。仅重编译发生在远程，本机不下载 ESP32 编译器。
构建开始先撤销旧成功标记，成功后生成镜像 SHA-256 清单；fetch/flash 校验镜像完整性，flash 默认拒绝比源码更旧的构建。

确认 VM 已断开，再烧录：

```bash
python3 tools/fingerctl.py flash \
  --port /dev/serial/by-id/usb-1a86_USB_Single_Serial_5C4C215836-if00 \
  --motor-power-off
```

四个镜像偏移为 bootloader `0x0`、partitions `0x8000`、boot_app0 `0xe000`、firmware `0x10000`。
脚本在本机调用 esptool，并由其校验写入数据；不会自动发送 ARM/MOVE。

安全串口检查：

```bash
python3 tools/fingerctl.py probe --port /dev/ttyACM0
```

probe 只发送 STOP、HELP、STATUS，检查预期回复及 `armed=0 active=0`，不发送 ARM/MOVE，检查后关闭串口。
交互式串口：

```bash
python3 tools/fingerctl.py monitor --port /dev/ttyACM0
```

monitor 默认调用本机 PlatformIO，使用空的临时配置目录，避免本机为监视串口加载 ESP32 编译平台。
probe/monitor 都请求 DTR/RTS 无效，但驱动或串口桥打开端口时仍可能出现电平瞬态，不能代替断开 VM 和 STBY 硬件下拉。
monitor 会转发你手动输入的命令，动作须由你本人确认。`--engine pyserial` 可使用备用终端，不能多个终端同时占用串口。
没有 JTAG 探针的验证不等于完成断点调试，本阶段使用串口进行实机检查。

`python3 tools/fingerctl.py info` 查看路径配置。远程主机、目录、PIO路径可通过命令参数或 `FINGERCTL_*` 环境变量覆盖，详见 `--help`。
VS Code 的 `.vscode/tasks.json` 提供远程构建、测试、下载、烧录及串口入口；烧录任务要求手动输入 YES 确认断电。

## 验证边界

远程构建和逻辑测试由主代理运行；实机只检查不启动电机的串口接口。
电机实际方向、机械干涉、固定占空比是否合适以及带载停止效果，必须由用户后续人工确认，不能由编译或模拟测试推断。

## 本次已执行的验证

| 项目 | 结果 |
|---|---|
| 远程 ESP32-S3 固件编译 | 通过，固件镜像287952字节 |
| 远程 native 回归 | 4个测试套件，30项通过 |
| 产物下载 | 四镜像SHA-256校验通过 |
| 本机烧录 | 四镜像写入后均通过esptool哈希校验 |
| 实机 probe | STOP、HELP、STATUS全部收到正确回复 |
| 本机 PlatformIO monitor | 已打开115200终端，退出码0，串口已释放 |
| 监视器退出后的单独STATUS | armed=0、active=0、remaining_ms=0 |

未在开发板上发送 ARM/MOVE；未进行实际电机动作、方向或机械干涉测试。

## STEP/IGS 几何与 DH 运动学

用户随后已通过串口使四个电机动作。下面是独立的 CAD 几何分析，不连接串口，不改固件，不发送任何电机指令。

分析输入为根目录的 `机器手2.STEP`（主模型）和 `机器手2.IGS`（独立轴线交叉核对）。
STEP 使用毫米单位，FreeCAD 导入后有24个实体实例、331个解析圆柱面；必须计入嵌套子装配的全局变换，不能把零件局部点直接当装配坐标。

在本机用 Pixi 重现：

```bash
pixi run --manifest-path simulation/pixi.toml analyze
```

FreeCAD 1.1.4 是本机已安装的 CAD 应用，由 `freecadcmd` 使用其自身 Python 运行；不要在 Pixi Python 中直接导入 FreeCAD。
Pixi 环境提供 Pinocchio、MuJoCo、OpenCV 和 SciPy，`simulation/pixi.lock` 锁定环境。运行时运动学统一从标准 URDF 交给 Pinocchio 计算；下面的 DH 表仅作为 CAD 分析记录和独立参考，不是另一套运行时 FK 实现。

主要结果：

| 文件 | 内容 |
|---|---|
| `simulation/analysis/step_geometry.json` | 输入SHA-256、零件层级与全局变换、圆柱面/平面证据、世界坐标网格 |
| `simulation/analysis/hand_dh.json` | 四轴、标准DH、基座及工具固定变换、数值验证残差 |
| `simulation/analysis/iges_validation.json` | IGS旋转曲面对四根轴的独立验证 |
| `simulation/analysis/cad_axes_side.png` | 实际CAD装配侧视图，红线为候选电机输出轴 |

### 建系约定

采用标准DH：`A_i = Rz(q_i + theta_offset_i) Tz(d_i) Tx(a_i) Rx(alpha_i)`，关节i的轴为 `z_(i-1)`。
`q=0` 表示当前CAD导出姿态，不是编码器零位、电机正方向或手指完全伸直姿态。
基座固定变换和末端工具旋转不可省略，完整正运动学为 `world_T_base * A1 * A2 * A3 * A4 * frame4_T_tool`。
JSON中长度用毫米、角度用弧度；进入MuJoCo时长度乘0.001。

以下是这套明确建系方式下的参数，不是零件外形边长，也不是唯一可能的DH表：

| 关节（根部到末端） | a / mm | d / mm | alpha / 度 | theta_offset / 度 |
|---|---:|---:|---:|---:|
| J1 | 22.012492 | 0 | 90 | 0 |
| J2 | 41.012433 | 4.000000 | -90 | -8.845288 |
| J3 | 38.835551 | 0 | 0 | 9.056729 |
| J4 | 47.078917 | 1.512492 | 0 | -61.985155 |

指尖参考TCP定义为末端刚体 `Part__Feature011` 的远端平面中心：
FreeCAD Face41（JSON索引40），面积234 mm²，局部坐标 `[18.5, 47.012492197250495, -2.5]` mm。
这不是已测量的IMU安装点；若IMU或接触点位置不同，应修改工具参考点后重新推导。

四电机实例沿链依次为 `Part__Feature`、`Part__Feature003`、`Part__Feature012`、`Part__Feature018`。
FreeCAD显示标签后缀1215～1218只是实例标识，不代表四种不同的电机型号。
用户已确认 J2 是横摆轴，J1、J3、J4 是屈伸轴；相邻输出轴夹角为90°、90°、0°，与 CAD 几何一致，不强行采用“横摆必须在链首”的模板。
机械J1～J4与串口M1～M4的对应、正方向和机械零位仍需人工确认，不能由GPIO编号推断。

### 验证与使用边界

每根STEP轴均在IGS中找到25个同轴旋转曲面证据；两种文件总表面积相对差约7.33e-7。
DH需与独立的世界坐标螺旋轴正运动学比较，并以随机角度核对数值一致性；这些随机角度只是代数验证，不代表机械允许范围。
尚未从文件中确定机械限位、减速比、电机力矩、材料质量/惯量或摩擦，不能把当前几何结果当作已标定动力学模型。
上述 CAD 数据已用于下面的 MJCF/URDF 模型；几何一致不等于完成实物碰撞检查、方向确认或位置反馈标定。


## 四自由度数字模型、定时脉冲闭环与校准

本阶段在本机 Pixi 环境运行，不访问串口、不上传固件、不发送实物电机指令。远程 PlatformIO 编译流程不变。当前单机单指不引入 ROS；感知、控制和驱动以 `Observation` 与 `PulseCommand` 解耦。

运行时只有一套运动学：Pinocchio 4.1.0 从标准 URDF 计算连杆位姿和雅可比；MuJoCo 3.17.0 负责动力学、相机和传感器。ArUco 检测与平面 PnP 使用 OpenCV 4.14，安装变换拟合和笛卡尔位置 IK 使用 SciPy，STL 导出使用 trimesh。没有并行的手写 FK 运行路径。

### 文件与运行

| 路径 | 用途 |
|---|---|
| `simulation/models/finger.xml` | MJCF：24 个真实 CAD 网格、四关节、定力矩电机、相机和末端传感器 |
| `simulation/models/finger.urdf` | 固定世界基座的同一关节链，供 Pinocchio 使用，无需 ROS |
| `simulation/models/manifest.json` | SI 单位、关节顺序、标记/IMU/TCP 固定变换、输入哈希与建模假设 |
| `simulation/models/markers/marker_*.png` | `DICT_4X4_50` 打印图案，含白色静区 |
| `simulation/scene_config.json` | 软件探索范围、相机、标记、IMU、参考动力学、脉冲与校准预算 |
| `simulation/finger_sim/control.py` | 有期限的方向脉冲、单轴轮流修正、反馈门控、停止锁存与位置 IK |
| `simulation/finger_sim/calibration.py` | 启动静置、受限微动、相机/标记变换拟合及可保存的装配校准 |
| `simulation/finger_sim/estimation.py` | 真实像素与带噪 IMU 的关节状态估计；只通过 Pinocchio 投影运动学 |
| `simulation/finger_sim/run.py` | 共用闭环引擎、无界面评估、原生查看器、交互命令和故障场景 |
| `simulation/scenarios/` | 目标换向与动作中停止的时间表 |
| `simulation/results/` | 无界面运行的报告、逐帧 CSV、命令事件、估计器输入 PNG；生成结果不纳入 Git |

以下命令在仓库根目录执行。运行入口会重建共享的 `simulation/models`，同一工作目录内应顺序运行，不能并发重建；回归测试使用隔离的临时模型。

```bash
pixi run --manifest-path simulation/pixi.toml build-model
pixi run --manifest-path simulation/pixi.toml demo
pixi run --manifest-path simulation/pixi.toml demo-reversal
pixi run --manifest-path simulation/pixi.toml demo-stop
pixi run --manifest-path simulation/pixi.toml calibrate
pixi run --manifest-path simulation/pixi.toml view --interactive --no-occlusion
pixi run --manifest-path simulation/pixi.toml test-scene
```

`demo` 默认运行 20 秒，目标为 `[6, -6, 6, 6]` 度，目标阶段第 14～17 秒黑屏。`demo-reversal` 在第 10 秒反向，运行 30 秒；`demo-stop` 在 0.45 秒取消正在执行的脉冲。查看器与无界面入口使用同一控制引擎；查看器在终端打印事件，`C` 切换固定/自由视角。旧的 `--manual` 位置滑块入口已移除；原生 Control 面板不再表示关节目标角度。

在启动 `--interactive` 的终端输入：

```text
target 3 -3 3 3
stop
target 6 -6 6 6
quit
```

`target` 的四个数按 J1～J4 排列，单位为度。新目标会取消旧脉冲；`stop` 清除目标并锁存停机，必须再显式发送目标才能继续；`quit` 停机后退出。可用 `--seconds` 设置运行时长。

```bash
pixi run --manifest-path simulation/pixi.toml demo --target-deg 3 -3 3 3 --no-occlusion
pixi run --manifest-path simulation/pixi.toml demo --seconds 10 --occlude 0.1 0.6 --output results/vision-loss-active
```

也支持 `--tcp-target X Y Z`，单位为世界坐标米；IK 只约束末端位置，不约束姿态。目标超范围会拒绝而非静默裁剪。退出码：成功到达或显式停止为 `0`，无法建立视觉估计为 `2`，模型不一致为 `3`，位置 IK 不可达为 `4`，运行结束未到达/超时为 `5`，校准失败为 `6`，初始关节目标无效为 `7`。

### 闭环与安全门控

控制器只能读取估计的四轴角度、角速度、时间戳和观测质量。MuJoCo `qpos`、真实相机位姿、真实安装误差只供独立评估，不能作为反馈。执行器不接收角度或速度目标，而只接收电机编号、方向和通电时长；参考仿真通电时施加固定 ±0.03 Nm，断电为零力矩。

每次只驱动误差最大的一个轴，脉冲请求限于 10～80 ms；结束后等待至少 80 ms，并取得新的健康观测才允许再动。`pulse_control.nominal_speed_rad_s` 只是误差换算到初始脉冲时长的比例尺度，不是速度指令或传感器读数。正反方向由 `pulse_control.direction_signs` 快捷切换，与仿真被控对象的 `reference_dynamics.motor_direction_signs` 独立，不能同时反向来掩盖接线错误。

运动必须同时满足 `tracked`、当前相机已标定、观测秩为 4、观测年龄不超过 150 ms，并经过三个不同时间戳的健康帧。丢失视觉、欠秩、过期或乱序观测会取消活动脉冲；完全没有新包也会超时停驱动。恢复视觉后重新累计三帧，不能凭 IMU 预测状态继续盲动。进入误差容限时先关断脉冲，完成静置并累计有效帧后才报告 `converged`；停住后仍会监视偏移并修正。

无界面输出 `report.json`、`trace.csv`、`commands.jsonl` 和 `frame_*.png`。报告分开列出估计误差与仅评估可见的真实误差；`durations_s` 是请求时长，`total_on_time_s` 与 `max_on_time_s` 按实际施加驱动的物理步积分，因此提前 STOP 不会被算成完整脉冲。当前 500 Hz 物理时钟的期限量化误差小于一个 2 ms 步长。PNG 保存实际送入估计器的画面，黑屏时也保存黑屏。

### 标记与 IMU 安装提案

| 标记 | 随动关系 | 黑色图案 / 含静区边长 | 建议位置 |
|---|---|---|---|
| ID0 | 固定基座参考 | 30 / 37.5 mm | 基座旁的独立刚性标定板，相对正对相机的姿态倾斜 30°，支撑留在背面 |
| ID1 | J1 后的 link1 | 14 / 17.5 mm | 第一节侧面夹片；相对候选面中心向根部移 10 mm，避开第二节壳体遮挡 |
| ID2 | J2 后的 link2 | 14 / 17.5 mm | `Part__Feature009` 的侧面刚性夹片 |
| ID3 | J3 后的 link3 | 14 / 17.5 mm | `Part__Feature016` 的侧面刚性夹片 |
| ID4 | 末端 link4 | 14 / 17.5 mm | `Part__Feature011` 侧面，IMU 放在相对背面 |

不要把图案贴在转轴、螺钉或跨关节的零件上。上述夹片和标定板是新增安装提案，不是原 STEP 零件。ID0 必须刚性连接基座，尺寸及相对基座的变换必须已知；若它与相机一起随意摆放，就不能作为机械臂的世界参考。打印后应按毫米实测，不能按图片查看器缩放比例裁切。

相机当前为 960×720 斜视，可观测四关节，不强制把视觉只分给三个屈伸轴。估计器从真实渲染像素检测角点，用 ID0 的 PnP 建立相机外参。当前实现假定相机内参已知；实物必须先在固定分辨率、焦距和镜头模式下标定内参，不能拿仿真内参直接处理手机视频。

IMU 输入是传感器坐标中的三轴角速度和加速度计比力，不是直接的 J2 角度。角速度通过 Pinocchio 角雅可比映射；仅在准静态门控通过时用重力方向校正，不做加速度双积分求位移。仿真加入固定种子的白噪声，尚未覆盖真实 MPU6500 的温漂、通信延迟和安装松动。

### 每次启动与装配校准流程

装配校准的前提是操作者把手指放到一个**可重复的已知参考姿态**，并在初始采样窗口保持静止。示例显式声明 CAD 零位 `[0,0,0,0]`，这不代表实物自然停下的位置就是机械零位。仅靠未知安装偏移的标记和相对角速度，不能声称自动恢复绝对关节零位；参考姿态误差可能被吸收到标记安装旋转中。校准文件将未验证参考标为 `reference_verified=false`，不虚构零位不确定度。

首次装配或标记重新粘贴后运行微动校准：先用静置样本估计陀螺零偏并从当前 ID0 图像初始化相机，再让 J1～J4 逐轴执行 `+3、-3、-3、+3` 组脉冲。每组含三个 12 ms 脉冲，每次之后静置 120 ms，因此围绕参考姿态探索两侧而不是持续单向累积。每轴最大偏离预算 1.5°、最小有效激励 0.3°、累计通电预算 180 ms；起始参考姿态没有双侧余量时直接拒绝。

末端陀螺仪为每次单轴微动提供相对转角标签；用 Pinocchio 的关节轴方向校验，再联合多帧真实角点拟合当前相机六维外参及四个标记相对连杆的六维安装修正。优化使用 SciPy `least_squares`，刚体增量使用 Pinocchio `exp6`。不读取 `qpos` 作为标定标签，不在标定结束后重置或瞬移关节。

校准中丢标记、相机停止出帧、IMU 停更、超出微动角度或通电预算都会取消正在执行的脉冲并终止本次校准；不会自动继续探测。小角度数据可能在某些深度/倾斜方向弱可观测，质量报告使用**剔除先验残差后的像素雅可比**和参数尺度报告奇异值、条件数及弱方向，不能把优化收敛等同于全部安装参数精确恢复。

```bash
# 注入相机/标记安装误差，再校准并连续进入闭环；不连接实物
pixi run --manifest-path simulation/pixi.toml calibrate

# 同一组标记装配误差，重启后改变相机位置和角度，再从新像素定位
pixi run --manifest-path simulation/pixi.toml demo \
  --calibration results/calibrate/calibration.json --perturb-mounts \
  --camera-offset-m 0.035 -0.005 0.005 --camera-rotation-deg 4 -3 8 \
  --no-occlusion --output results/restart-new-camera
```

校准结果默认存为 `simulation/results/calibrate/calibration.json`。`--calibration` 复用装配变换，不把旧会话相机外参当作本次相机位姿；每次启动仍从新 ID0 像素定位。相机在一次运行中必须固定，移动后应停机并重新启动定位。重新安装标记、IMU 或改变参考关系后，应重新微动校准；实物每次启动还应重新检查静置零偏。

自定义装配校准可用 `--calibrate --reference-pose-deg J1 J2 J3 J4 --save-calibration PATH`。未提供参考姿态时不能运行装配微动。目标时间表和黑屏窗口相对目标阶段计时，传感器、校准及控制内部共用连续的绝对仿真时钟。

### 已执行的验证与数值边界

以下均为本机真实 MuJoCo 渲染、OpenCV 检测和带噪 IMU 的运行结果，不是实物指标。参考物理为 500 Hz，图像/估计为 30 Hz。

| 场景 | 已观察的结果 |
|---|---|
| 40 ms 单脉冲与提前取消 | J1 分别转动约 0.688° 与 0.344°；到期/取消后驱动为零，无接触 |
| 默认闭环及目标换向 | 均到达估计目标；反向时间表在 10 s 换向，约 15.368 s 再次收敛 |
| 动作中 STOP | 0.450 s 取消原应于 0.480 s 到期的第三脉冲，此后不再发脉冲；累计实际通电 0.210 s |
| 动作中黑屏 0.1～0.6 s | 0.100 s 取消活动脉冲，黑屏期间停驱动，恢复健康帧后继续并收敛 |
| 微动校准，种子 20261026 | 203 帧；四轴最大偏离 0.6193°，每轴实际通电 144 ms，最大单脉冲 12 ms，无接触 |
| 同次装配校准后的目标闭环 | 重投影 RMS 1.205→0.178 px；最终真实四轴误差 `[-0.568,0.672,-0.740,-0.532]°` |
| 独立留出动作，种子 7 | 使用未参与拟合的约 4.125° 四轴动作；校准后关节误差范数和 TCP 误差均改善，TCP 误差小于 2 mm |
| 已保存装配校准，重启改变机位 | 新像素定位后闭环收敛；最终真实最大关节误差约 1.875°，不能宣称任意机位均有 1° 真实精度 |
| 原生查看器 | 实际显示 CAD/五个标记，接收终端新目标并再次收敛，15 s 自动关闭，退出码 0 |

32 项回归通过，覆盖 Pinocchio–MuJoCo 几何/TCP 雅可比、真实像素角点、IMU 坐标、部分遮挡预测、脉冲到期与停止锁存、反馈停更/乱序、目标替换、收敛静置门控、新机位定位、装配校准独立留出，以及校准过程丢标记和完全停帧的关断。所有测试均使用临时资产，不依赖上次运行结果。

当前模型使用 `implicitfast`、地球重力、`gravcomp=1`、0.1 Nm·s/rad 阻尼和定力矩驱动，模拟高减速比下的可控小步动作，不是已辨识的真实电机/蜗杆模型。质量、惯量、摩擦、回差、方向与通电时间响应均未实物辨识；包围盒碰撞代理也不能证明实物没有干涉。J1/J3/J4 的 ±35°、J2 的 ±20°只是 CAD 姿态附近的软件探索范围，不是机械限位。

接入实物前要确认电机映射与极性、重复参考姿态、相机内参与 ID0 固定关系、IMU 安装关系和最短可动脉冲；由 MCU 独立负责脉冲到期关断和 STOP，不能依赖视频线程按时运行。当前控制/校准入口仅实现并验证了仿真，不会因运行示例而连接 ESP32。Pixi 锁定 `linux-64`，尚未验证老版 Jetson Nano 的 ARM/JetPack 环境。

### Pixi 环境内的 LSP 与图形后端

`python-lsp-server` 安装在同一个 Pixi 环境。项目 `.omp/lsp.json` 通过 `pixi run ... pylsp` 启动服务，Jedi 指向 `simulation/.pixi/envs/default/bin/python`，并加入 `simulation` 模块路径。已实际验证 `pinocchio` 定义解析到该环境的 `site-packages`，并能查询控制/估计模块的运动学引用。配置中的绝对路径对应当前工作目录，移动工程后应同步更新。

交互窗口通过 Pixi activation 中的 `PYGLFW_LIBRARY_VARIANT=x11` 使用 X11/XWayland，这是 [pyGLFW 的官方后端选择方式](https://github.com/FlorianRhiem/pyGLFW#linux)；离屏评估使用 EGL。查看器关闭会等待 MuJoCo 3.17 原生渲染对象完成销毁，再让解释器退出，避免 GLFW 清理与后台交换帧竞争。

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
