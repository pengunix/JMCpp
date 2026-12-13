# motor_ros

ROS 2 实时多总线电机控制节点，支持通过 **SocketCAN**（达妙 `DM*`、灵足 `RS*`）与 **Linux RS485 串口**（宇树 / `IM6014`）控制多腿足机器人关节驱动，支持 `SCHED_FIFO` 实时调度、热路径零动态内存分配以及 YAML 可调控制频率（最高 5000 Hz 架构设计）。

## 目录

- [概述](#概述)
- [支持的电机](#支持的电机)
- [项目结构](#项目结构)
- [依赖](#依赖)
- [编译与测试](#编译与测试)
- [配置](#配置)
- [运行与延迟优化](#运行与延迟优化)
- [IM6014 串口配置工具（修改 ID / 高精度零点）](#im6014-串口配置工具修改-id--高精度零点)
- [生成 Doxygen 中文 API 文档](#生成-doxygen-中文-api-文档)
- [ROS 2 接口](#ros-2-接口)
- [控制模式](#控制模式)

---

## 概述

`motor_ros` 是一个面向 Linux `PREEMPT_RT` 内核优化的 ROS 2 (`ament_cmake`) 软件包，核心特性包括：

- **硬实时调度与零动态分配**：主控制循环运行在 `SCHED_FIFO`（优先级 80）与 `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME)` 绝对定时器上，配合 `mlockall(MCL_CURRENT | MCL_FUTURE)`、64 KiB 栈预触碰以及大小核（big.LITTLE）亲和性隔离；热路径使用无锁三缓冲（`LockFreeTripleBuffer`）、无锁环形队列（`FixedRingBuffer`）与 `SeqLock` 状态读取，实现零 `malloc`/`new`。
- **三类电机协议模块化分离**：
  - `dm_motor.hpp/.cpp`：达妙（`DM*`）与灵足 DM 兼容模式（`RS*`）共用 CAN-MIT 协议；
  - `rs_motor.hpp/.cpp`：灵足（`RS*`）私有扩展 CAN 协议占位（预留扩展）；
  - `unitree_motor.hpp/.cpp`：宇树 / `IM6014` RS485 串口协议（6 Mbps `termios2`、`ASYNC_LOW_LATENCY`、CRC32 校验）。
- **混合总线与可调控制频率**：支持纯 CAN、纯 RS485（`/dev/ttyUSB0`~`3`）以及单腿内 CAN+RS485 混用，可通过 YAML `global.control_rate` 调整主循环频率。

## 支持的电机

### 1. DM 系列与 RS 系列（CAN-MIT 协议，`dm_motor`）

| 型号 | 峰值转矩 (N·m) | 备注 |
|------|:-------------:|------|
| DM4310 / DM4310_48V | 10 | 标准 / 48V |
| DM4340 / DM4340_48V | 28 | 标准 / 48V |
| DM6006 | 12 | |
| DM8006 | 20 | |
| DM8009 | 54 | |
| DM10010L / DM10010 | 200 | 大扭矩 |
| DMH3510 / DMH6215 / DMG6220 | 1 / 10 / 10 | |
| RS00 / RS01 / RS02 / RS03 / RS04 / RS05 / RS06 | 14 / 17 / 17 / 60 / 120 / 5.5 / 36 | DM 兼容模式 |

### 2. RS 自有私有协议（`rs_motor`，待实现占位）

- 可在 YAML 中通过 `protocol: rs_native` 显式指定，当前初始化阶段会报错提示尚未实现。

### 3. 宇树 / IM6014 RS485 串口电机（`unitree_motor`）

| YAML `motor_type` 别名 | 协议波特率 | 减速比 | 说明 |
|------|:---------:|:------:|------|
| `IM6014` / `UNITREE` / `GO_M8010` | 6000000 bps | `38.0 / 3.0` | 20 B 下行 (`0xFE 0xEE`) / 26 B 上行 (`0xFC 0xEE`) + CRC32 |

## 项目结构

```text
damiao_hscant/
├── CMakeLists.txt                  # CMake 构建与 CTest / Doxygen 配置
├── Doxyfile                        # Doxygen 中文 API 文档配置
├── package.xml                     # ROS 2 包描述
├── README.md                       # 中文使用文档（本文件）
├── REALTIME.md                     # 实时分析与优化报告（英文）
├── REALTIME_zh.md                  # 实时分析与优化报告（中文）
├── conf/
│   ├── motors.yaml                 # 默认四腿 CAN 配置
│   ├── damiao_wheel.yaml           # 达妙轮腿配置
│   ├── damiao_foot.yaml            # 达妙足式配置
│   ├── rs_wheel.yaml               # RS 轮腿配置
│   ├── im6014.yaml                 # 四腿 RS485 (/dev/ttyUSB0~3) 配置
│   └── mixed_can_rs485.yaml        # 500Hz 单腿 CAN+RS485 混合配置示例
├── include/
│   ├── rt_utils.hpp                # SCHED_FIFO、mlockall、无锁三缓冲、抖动统计
│   ├── motor_base.hpp              # Motor (SeqLock)、FixedRingBuffer、IMotorBus 接口
│   ├── dm_motor.hpp                # DM*/RS* CAN-MIT 驱动与 SocketCAN 零分配传输
│   ├── rs_motor.hpp                # RS* 自有协议占位头文件
│   ├── unitree_motor.hpp           # Unitree/IM6014 RS485 协议、termios2 与总线控制器
│   └── motor_control_system.hpp    # 实时控制调度与 YAML/ROS2 系统集成
├── src/
│   ├── motor_base.cpp              # 电机基类与 limit_param 表
│   ├── dm_motor.cpp                # CAN-MIT 驱动实现
│   ├── rs_motor.cpp                # RS* 自有协议空实现占位
│   ├── unitree_motor.cpp           # RS485 编解码、Linux 串口传输与控制实现
│   ├── motor_control_system.cpp    # 混合总线路由与 SCHED_FIFO 主循环
│   └── motor_node.cpp              # ROS 2 节点入口
├── test/
│   ├── test_realtime_jitter.cpp    # CTest：零动态分配、抖动基准、混合总线与回环测试
│   ├── serial_latency_test.cpp     # 单串口实机/短接往返延迟测试工具
│   ├── rs485_loopback.hpp          # 双串口 RS485 回环测试核心引擎
│   ├── rs485_loopback_test.cpp     # 双串口 RS485 单向/乒乓延迟测试工具
│   └── im6014_tool.py              # IM6014 零依赖串口配置工具（扫描 / 改 ID / 高精度零点）
├── launch/
│   ├── motor_node.launch.py        # 通用启动文件（支持 config_file 参数）
│   └── setup_node.launch.py        # CAN 初始化脚本启动文件
├── scripts/
│   ├── setup_can.sh                # CAN 接口初始化脚本
│   └── setup_serial.sh             # FTDI USB-RS485 latency_timer=1ms 设置脚本
└── lib/
    └── libsockcanpp/               # SocketCAN 封装库（保持上游子模块干净）
```

## 依赖

| 依赖 | 版本要求 | 用途 |
|------|:-------:|------|
| ROS 2 (`rclcpp`, `std_msgs`) | Humble / Jazzy / Lyrical | ROS 2 通信框架 |
| CMake | >= 3.23 | 构建系统 |
| `yaml-cpp` | - | YAML 配置文件解析 |
| `ament_cmake_gtest` | - | CTest 单元测试（`test_realtime_jitter`） |
| `doxygen` + `graphviz` | 可选 | 生成中文 HTML API 文档 |
| C++ Standard | 17 | 语言标准 |

## 编译与测试

```shell
source /opt/ros/lyrical/setup.bash
cd ~/ws
colcon build --packages-select motor_ros --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

# 运行全部 CTest 实时性、零分配与回环测试
ctest --test-dir ~/ws/build/motor_ros --output-on-failure -V
```

### 手动预编译 `libsockcanpp`（旧版 CMake / ROS 1 兼容说明）

编译 `libsockcanpp` 需要 `CMake > 3.10`（ROS 2 环境已满足，可直接通过 `colcon build` 编译）。若在仅支持 `CMake 3.5` 的 ROS 1 等旧环境中需要保留并预编译静态库 `lib/libsockcanpp`，可按如下步骤使用新版 CMake 手动构建：

1. 将 `lib/libsockcanpp/CMakeLists.txt` 第 5 行修改为静态库：

```cmake
option(BUILD_SHARED_LIBS "Build shared libraries (.so) instead of static ones (.a)" OFF)
```

2. 下载新版 CMake 并编译静态库：

```shell
wget https://cmake.org/files/LatestRelease/cmake-4.2.1-linux-x86_64.tar.gz
tar zxvf cmake-4.2.1-linux-x86_64.tar.gz
cd lib/libsockcanpp
mkdir build
cd build
/path/to/cmake ..
make -j
cp -r ../include ../../lib/libsockcanpp-prebuild
cp libsockcanpp.a ../../lib/libsockcanpp-prebuild
```

## 配置

所有全局参数、电机定义和腿部总线映射均通过 YAML 文件配置（详见 `conf/motors.yaml`、`conf/im6014.yaml`、`conf/mixed_can_rs485.yaml`）：

```yaml
global:
  control_rate: 500                 # 可调控制频率 (Hz)，默认 200.0
  zero_position: 1.5707963267948    # 零点偏置 (rad)
  calf_gear_ratio: 1.5              # 小腿减速比
  baudrate: 6000000                 # RS485 默认波特率
  tx_pacing_us: 300                 # RS485 半双工发送帧间隔 (us)
  can_tx_pacing_us: 200             # CAN 发送帧间隔 (us)

motors:
  FL_M0: { motor_type: DM8006, slave_id: 0x01, master_id: 0x11 }
  FL_M3: { motor_type: IM6014, slave_id: 0 }

legs:
  FL:
    name: "Front Left"
    can_port: "can0"
    serial_port: "/dev/ttyUSB0"
    motors: [FL_M0, FL_M3]
    directions: [1, -1]
```

## 运行与延迟优化

### 1. 配置实时调度与锁内存权限（解决 `RLIMIT_RTPRIO is 0` 警告）

启动节点时若出现如下警告：

```text
[WARN] [motor_ros]: RLIMIT_RTPRIO is 0 and not root; SCHED_FIFO/mlockall may fail with EPERM.
```

说明当前普通用户没有实时优先级（`RLIMIT_RTPRIO`）与锁定内存（`RLIMIT_MEMLOCK`）权限，导致 `SCHED_FIFO` 和 `mlockall` 会回退为普通调度。推荐使用 `limits.d` 永久配置：

#### 方法一（推荐）：通过 `/etc/security/limits.d/` 永久配置

```shell
# 1. 创建 realtime 用户组并将当前用户加入该组
sudo groupadd -f realtime
sudo usermod -aG realtime "$USER"

# 2. 写入 RT 优先级与锁内存限制
sudo tee /etc/security/limits.d/99-realtime.conf >/dev/null <<'EOF'
@realtime   soft   rtprio     99
@realtime   hard   rtprio     99
@realtime   soft   memlock    unlimited
@realtime   hard   memlock    unlimited
EOF
```

（也可直接将 `@realtime` 替换为具体用户名，例如 `luckfox`。）

**重新登录或重连 SSH** 使配置生效，然后验证：

```shell
ulimit -r   # 期望输出 99（不再是 0）
ulimit -l   # 期望输出 unlimited
```

#### 方法二：systemd 服务配置（后台自启场景）

若通过 `systemd` 服务运行 `motor_node`，在 `[Service]` 段添加：

```ini
LimitRTPRIO=99
LimitMEMLOCK=infinity
```

#### 方法三：临时提权运行

测试阶段也可临时以 root 运行（需保留 ROS 2 环境变量）：

```shell
sudo -E bash -c 'source /opt/ros/lyrical/setup.bash && source ~/ws/install/setup.bash && ros2 launch motor_ros motor_node.launch.py'
```

> 注：也可通过 `setcap cap_sys_nice,cap_ipc_lock+ep` 为可执行文件赋权，但 Linux 会在带 capability 的二进制上忽略 `LD_LIBRARY_PATH`，容易影响 ROS 2 动态库加载，因此 ROS 2 环境优先使用方法一。

### 2. 初始化 CAN 与 FTDI RS485 低延迟

```shell
# CAN 接口初始化
ros2 launch motor_ros setup_node.launch.py

# FTDI USB-RS485 适配器设置 latency_timer = 1ms
bash ~/ws/src/damiao_hscant/scripts/setup_serial.sh
```

### 3. 启动主控制节点

```shell
# 默认 CAN 配置
ros2 launch motor_ros motor_node.launch.py

# 使用 IM6014 RS485 配置
ros2 launch motor_ros motor_node.launch.py config_file:=$(ros2 pkg prefix motor_ros)/share/motor_ros/conf/im6014.yaml
```

### 4. 串口与双口 RS485 延迟实测工具

```shell
# 单串口连接实机电机或短接 TX/RX 测量 RTT
ros2 run motor_ros serial_latency_test /dev/ttyUSB0 6000000 0 200 motor

# 双 USB-RS485 口对接 (A+<->A+, B-<->B-) 测量单向与乒乓 RTT
ros2 run motor_ros rs485_loopback_test /dev/ttyUSB0 /dev/ttyUSB1 6000000 200 pingpong 0
# 指定自定义包长（20..4096 字节，支持位置参数或 -l/--packet-len）
ros2 run motor_ros rs485_loopback_test /dev/ttyUSB0 /dev/ttyUSB1 6000000 200 pingpong 0 64
```

## IM6014 串口配置工具（修改 ID / 高精度零点）

`test/im6014_tool.py` 是针对宇树 `IM6014`（SDK 内部型号 `N6014B-12.6`，减速比 `38/3`，默认波特率 `6,000,000 bps`）的独立配置脚本：

- **Linux 零第三方依赖**：直接使用 Python 3 标准库 `os` / `select` / `termios` / `fcntl.ioctl`（`TCGETS2` / `TCSETS2` + `BOTHER`），支持任意高速波特率（如 `6 Mbps`、`4 Mbps`），兼容 `cdc_acm`（如 `/dev/ttyACM2`）与 `ftdi_sio`（如 `/dev/ttyUSB0`）；Windows 环境下自动回退至 `pyserial`。
- **默认串口**：`/dev/ttyACM2`，默认波特率 `6000000`，均可通过 `-p/--port` 与 `-b/--baud` 覆盖；加 `-v/--verbose` 可打印全部收发原始十六进制帧。

### 1. 常用命令

```shell
# 1. 扫描总线上全部在线 IM6014 电机（ID 0~14，只读安全查询）
python3 ~/ws/src/damiao_hscant/test/im6014_tool.py -p /dev/ttyACM2 scan

# 2. 查询指定电机的 Boot / App 固件版本
python3 ~/ws/src/damiao_hscant/test/im6014_tool.py -p /dev/ttyACM2 version 1

# 3. 持久化修改电机 ID（例如 1 -> 2，写入 Flash 并自动重启进入 App）
python3 ~/ws/src/damiao_hscant/test/im6014_tool.py -p /dev/ttyACM2 -v change-id 1 2

# 4. 上电位置模式设置 -> 高精度模式（对应上位机：已移至限位A > 设置A点位置 > 设置行程）
#    --pos-a 默认 0，--stroke 默认 360（单位 deg，支持直接写 2pi / -2pi 等弧度表达式）
python3 ~/ws/src/damiao_hscant/test/im6014_tool.py -p /dev/ttyACM2 -v high-precision 1 --pos-a 0 --stroke 2pi
#    等价角度写法：
python3 ~/ws/src/damiao_hscant/test/im6014_tool.py -p /dev/ttyACM2 high-precision 1 --pos-a 0 --stroke 360 --unit deg

# 5. 恢复出厂上电位置模式（将行程设为 0）
python3 ~/ws/src/damiao_hscant/test/im6014_tool.py -p /dev/ttyACM2 -v factory-mode 1

# 6. 软复位电机（wire_mode = 7）
python3 ~/ws/src/damiao_hscant/test/im6014_tool.py -p /dev/ttyACM2 reset 1
```

### 2. 串口协议说明

#### 帧头与 CRC-32/MPEG-2 校验

- **UART 参数**：默认 `6,000,000 bps`（亦支持 `4,000,000 bps`），8N1；有效电机 ID `0~14`（`0x0~0xE`），广播 ID 为 `15`（`0xF`）。
- **校验算法**：STM32 硬件 **CRC-32/MPEG-2**（多项式 `0x04C11DB7`，初值 `0xFFFFFFFF`，无位反转、无输出异或），输入按每 4 字节小端 `uint32_t` 的高位字节优先顺序（`[3,2,1,0, 7,6,5,4, ...]`）送入，校验值以小端 `uint32_t` 附于帧尾：
  - **下行帧 (`FE EE ...`)**：CRC 覆盖 `tx[0 .. len-5]`（包含帧头 `FE EE`）。
  - **上行帧 (`FC EE ...`)**：CRC 覆盖 `rx[2 .. len-5]`（跳过帧头 `FC EE`）。

#### 修改电机 ID 协议（`Change_ID_Safe`，6 步 Bootloader 流程）

| 步骤 | 目的 | 帧长（TX / RX） | 关键字段说明 |
|:---:|------|:---:|------|
| 1 | 广播停机 | 20 B / 无应答 | App `wire_mode=0`, `id=15 (0x0F)`，发送后等待 `1 ms` |
| 2 | 目标电机软复位进入 Bootloader | 20 B / 26 B | App `wire_mode=7`, `id=old_id`，发送后等待 `80 ms` |
| 3 | 解锁 Flash (1/2)：读取 16 B 密钥 | 28 B / 34 B | Boot `id=old_id`, `cmd=0 (Read)`, `len_code=8 (16 B)`, `sector=0`, `addr=0x0020`，payload 为 `0xAA`×16；密钥位于 `rx[6..21]` |
| 4 | 解锁 Flash (2/2)：回写 16 B 密钥 | 28 B / 34 B | Boot `id=old_id`, `cmd=1 (Write)`, `len_code=8 (16 B)`, `sector=0`, `addr=0x0010`，payload 为步骤 3 读到的 16 B 密钥 |
| 5 | 写入新 ID 至 RAM | 20 B / 26 B | Boot `id=old_id`, `cmd=1 (Write)`, `len_code=0 (8 B)`, `sector=0`, `addr=0x0004`，payload `[new_id, 0..0]`；校验 `rx[6] == new_id` |
| 6 | 提交保存至 Flash | 20 B / 26 B | Boot **目标改用 `id=new_id`**，`cmd=2 (Save)`, `len_code=0 (8 B)`, `sector=0`, `addr=0x0000`，payload 为 `[4 B 主机标识, 4 B Unix 时间戳 LE]`，超时 `3000 ms`；成功返回 `"SaveOK "` 并自动重启进入 App（如仍停留在 Boot，可发 `cmd=5, addr=0x0000` 跳转 App） |

> Bootloader 下行帧格式：`[0..1]=FE EE`，`[2]=0xF0|id`，`[3]=0x00`，`[4]=0xF0|id`，`[5]=(len_code<<4)|cmd`，`[6..7]=(sector<<14)|addr` (LE)，`[8..8+N-1]=payload`，尾 4 B 为 CRC32。

#### 高精度上电零点设置协议（`OutPosRotorCal`）

对应官方上位机“上电位置模式设置 → 设置为高精度模式 → 已移至限位 A → 设置 A 点位置 → 设置行程”，需 App 固件版本 `>= 02.0A`：

1. **查询版本（`Ask_Version`）**：20 B App 下行帧，`wire_mode=6`，`tau=-512 (0xFE00)`，其余字段为 `0`。应答帧 `rx[3] == 0x80`，`rx[10]=app_minor`，`rx[11]=app_major`。
2. **写入高精度参数（`OutPosRotorCal`）**：20 B App 下行帧，`wire_mode=6`，超时 `3000 ms`：
   - `tau` (`[4..5]`, `int16 LE`)：`-1024 (0xFC00)`（标准单圈输出模式）
   - `dq` (`[6..7]`, `int16 LE`)：行程 `X` 量化值 `trunc(X_rad * 16384 / π)`；**设为 `0` 即关闭高精度模式、恢复出厂模式**
   - `q` (`[8..11]`, `int32 LE`)：低 16 位为 A 点期望位置 `trunc(A_rad * 16384 / π)`（`int16`），高 16 位为主机标识低 2 字节（如 `0x19, 0x00`）
   - `kp` / `kd` (`[12..15]`, `uint16 LE × 2`)：32 位 Unix 时间戳（低 16 位在 `kp`，高 16 位在 `kd`）
3. **应答校验（26 B `FC EE`）**：`int16(rx[6..7]) == -1024`，`uint32(rx[14..17]) == 0`（执行成功），`uint16(rx[8..9]) & 3` 为 `2`（高精度开启）或 `0`（出厂模式）。

> **注意事项**：
> - **单圈行程范围限制为 `±2π`（`±360°`）**：协议中 `A` 与 `X` 均按有符号 `int16`（比例系数 `32768 / 2π = 16384 / π`）编码，合法范围为 `[-2π, +2π]`（`±360°`）。例如 `A=0`、`X=2π (360°)` 对应 `dq = 0x7FFF (32767)`，生效后的高精度上电区间为 `[A + X/2 - π, A + X/2 + π] = [0, 2π]`；超过 `±2π`（如 `4π`）会被协议拒绝。
> - **单次上电 Flash 写入保护**：IM6014 固件同一次上电仅允许执行一次 `OutPosRotorCal` 写入，连续第二次写入会返回 `run_status=1`。`im6014_tool.py` 检测到 `run_status=1` 时会自动发送软复位（`wire_mode=7`）并重试。

## 生成 Doxygen 中文 API 文档

安装 `doxygen` 与 `graphviz` 后，在包目录下执行：

```shell
cd ~/ws/src/damiao_hscant
doxygen Doxyfile
# 或通过 CMake 目标生成：
cmake --build ~/ws/build/motor_ros --target doc
```

生成的中文网页文档位于 `docs/html/index.html`。

## ROS 2 接口

### 订阅 Topic：`/dm_cmd` (`motor_ros/msg/Command`)

```text
string[] joint_names    # 关节名称
float64[] pos           # 目标位置 (rad)
float64[] vel           # 目标速度 (rad/s)
float64[] kp            # 位置增益
float64[] kd            # 速度增益
float64[] tau           # 前馈力矩 (N·m)
```

### 发布 Topic：`/dm_states` (`motor_ros/msg/State`)

```text
string[] joint_names    # 关节名称
float64[] pos           # 当前位置 (rad)
float64[] vel           # 当前速度 (rad/s)
float64[] tau           # 当前力矩 (N·m)
```

## 控制模式

- **CAN (`DmMotorControl`)**：默认使用 MIT 力位混合控制（`control_mit`），并保留 `control_pos_vel()` 与 `control_vel()` 接口。
- **RS485 (`UnitreeMotorControl`)**：将 `(kp, kd, q, dq, tau)` 映射为 20 字节 FOC 混合控制帧下发并校验 26 字节反馈。

各电机限幅参数定义在 `src/motor_base.cpp` 的 `limit_param` 数组中。
