# MANUS -> LinkerHand L20 项目交接文档

本文面向后续开发者和 AI，描述当前仓库的真实运行链路、算法、配置、安全边界、外部依赖和已知问题。分析或修改项目时，应以当前源码、左右手 YAML 和 active launch 为最终依据；历史对话、旧仓库副本和参考目录不能覆盖当前实现。

## 1. 当前状态

项目实现基于 ROS 2 Humble 的 MANUS Metagloves Pro Haptic 到 LinkerHand L20 双手遥操作，并包含可选的反向触觉反馈和实验性位置导纳控制。

当前唯一支持的关键点布局是：

```text
l20_native_25
```

支持的运行模式：

```text
单手 MuJoCo: side:=left 或 side:=right
双手 MuJoCo: side:=both
单手真机:   side:=left 或 side:=right
双手真机:   side:=both
触觉反馈:   enable_haptics:=true
位置导纳:   enable_force_control:=true（实验性，默认关闭）
```

完整主链路：

```text
MANUS SDK / .mcal
  -> manus_data_publisher
  -> ManusGlove.raw_nodes
  -> MANUS 语义节点解析
  -> canonical l20_native_25
  -> 掌心坐标系变换
  -> L20 固定骨长 target 重建
  -> Pinocchio FK/Jacobian
  -> NLopt 解析梯度 IK
  -> 独立 qpos 低通滤波
  -> canonical uint8[20] command
  -> MuJoCo 或 SDK slot adapter / L20 CAN
```

反向触觉链路：

```text
L20 触觉传感器
  -> tactile_source_node
  -> FingerForce
  -> haptic_feedback_node
  -> ManusVibrationCommand
  -> manus_data_publisher
  -> MANUS 五指振动马达
```

接手前必须先检查已有修改：

```bash
git status --short
git log -5 --oneline
```

当前仓库可能处于未提交状态。不得回滚或覆盖不属于当前任务的修改。

## 2. 项目解决的核心问题

### 2.1 异构骨架语义

MANUS 输出的是人体手部节点，L20 使用机械连杆和有限独立关节。两者节点名称、自由度、坐标系、骨段长度和关节耦合都不同。本项目先把 MANUS 原始节点转换成唯一的 25 点语义契约，再进入运动学层，避免下游代码依赖 MANUS raw node ID 或节点到达顺序。

### 2.2 坐标系和掌心注册

MANUS 数据不能直接当作 L20 坐标。项目先进行固定轴变换，再利用 wrist、index MCP、middle MCP 建立稳定的掌心参考系，并应用左右手各自的旋转和掌宽参数。四根长手指还会用 wrist 与四个 MCP 对 L20 中性掌面做统一的 proper similarity registration，使四指共享同一个掌面变换。

### 2.3 人手骨长与机械手骨长不同

项目保留 MANUS 每一段的方向，但不把 MANUS 实际段长直接交给机械手：

```text
target 下一点 = target 当前点 + MANUS 段方向单位向量 * L20 URDF 段长
```

因此 target 具有 MANUS 的姿态趋势和 L20 的机械尺寸，不会要求 L20 伸缩到不存在的骨长。

### 2.4 受限非线性 IK

L20 不是简单逐关节角复制。项目通过 Pinocchio 从 URDF 计算正向运动学和 Jacobian，再由 NLopt 在关节限位内求解目标方向和位置损失。上一帧解作为 warm start，mimic 关节保留在模型中，使优化模型与真实机械耦合一致。

### 2.5 连续控制和硬件命令差异

优化器输出弧度 qpos，L20 真机接收 20-byte 命令。项目提供独立关节到 byte 的量程、方向和 multiplier 映射，并在真机边界处理 canonical slot 与厂商 SDK slot 的差异。

### 2.6 实时性与失联保护

控制器只保留最新 MANUS 帧，在固定频率定时器中求解，避免排队处理过期数据。输入超时后 watchdog 向配置的安全命令收敛；软件急停可立即切换到同一安全流程。二者都不是硬件断电或 STO 的替代品。

## 3. 重要名词

- `FK`：Forward Kinematics，正向运动学。给定关节角，计算每个连杆的位置和姿态。
- `IK`：Inverse Kinematics，逆运动学。给定目标位置或方向，反求关节角。
- `Jacobian`：描述关节微小变化如何引起末端位置变化的矩阵，用于计算损失对关节变量的解析梯度。
- `NLopt`：非线性数值优化库。当前使用 `LD_SLSQP`，即带梯度的序列二次规划算法。
- `qpos`：Pinocchio 模型中的独立广义位置，本项目主要表示独立关节角，单位为弧度。
- `mimic joint`：由另一个关节按 URDF 关系驱动的从属关节，不增加独立命令自由度。
- `warm start`：以上一帧结果作为本帧优化初值，提高连续性和求解速度。
- `Huber loss`：小误差使用平方损失、大误差近似线性，降低异常 target 对求解的拉扯。
- `LP filter`：一阶低通滤波，用于平滑 qpos。alpha 越小越平滑，但延迟越大。
- `watchdog`：监视 MANUS 新数据是否持续到达的超时机制。
- `admittance control`：把测得的外力转换成位置或速度修正。本项目实现的是 target 位置偏置形式，不是电机电流或真实力矩闭环。

## 4. 仓库结构

```text
src/
├── input_devices/manus_input/
│   ├── manus_ros2/                 MANUS SDK C++ publisher、标定和振动下发
│   └── manus_ros2_msgs/            MANUS ROS 消息定义
├── manus-l20-controller/
│   ├── config/                     左右手 retarget 和 command YAML
│   ├── manus_l20_controller/
│   │   ├── manus_landmarks.py      raw_nodes -> canonical 25 点
│   │   ├── l20_geometry.py         L20 固定骨长 target
│   │   ├── manus_l20_controller_node.py  真机控制循环
│   │   ├── manus_l20_mujoco_sim.py       MuJoCo 控制和可视化
│   │   ├── l20_command_mapper.py   qpos <-> canonical uint8[20]
│   │   ├── l20_sdk_layout.py       canonical -> SDK slot
│   │   ├── l20_sdk_command_adapter.py    ROS command adapter
│   │   └── force_controller.py     实验性逐指位置导纳
│   └── test/                       controller 单元测试
├── manus-l20-retargeting/
│   └── manus_l20_retargeting/
│       ├── retarget.py             坐标变换、optimizer 分区、LP filter
│       ├── robot.py                Pinocchio URDF/FK/Jacobian/mimic 封装
│       └── opt/
│           ├── base.py             NLopt 公共入口
│           ├── adaptive_analytical.py 当前 analytical IK
│           └── vector.py           未被 active YAML 选用的实验接口
├── manus-l20-haptics-msgs/         FingerForce 消息
├── manus-l20-haptics/              触觉采集和振动映射
├── manus-l20-bringup/              仿真、真机 launch
├── l20_description/                L20 URDF 和 meshes
└── l20_driver/                     L20 ROS/CAN driver

scripts/
├── doctor.sh                       只读环境诊断
├── build.sh                        colcon 构建
├── test.sh                         Python 测试入口
└── run.sh                          sim/hardware/haptics 统一启动入口

tools/
├── setup_xr_env.sh                 ROS、Conda 和本地资产环境
└── run_calibration_ui.sh           MANUS 标定 UI
```

## 5. 环境和外部依赖

项目沿用已有 Conda `xr` + ROS 2 Humble 环境，不迁移到 `uv`。机器差异通过根目录 `.env` 配置，模板是 `.env.example`。

主要软件依赖：

```text
ROS 2 Humble
Python 3.10
NumPy / SciPy / PyYAML
Pinocchio
NLopt
MuJoCo
MANUS SDK
LinkerHand L20 SDK
SocketCAN
```

以下通常不完整保存在 Git 中，换机器或重新 clone 后必须单独准备：

```text
vendor/l20_sdk/
src/l20_driver/
src/l20_description/urdf/*.urdf
src/l20_description/meshes/
MANUS SDK 二进制及授权
左右手 .mcal 标定文件
CAN 设备、权限和 bitrate
```

先复制配置模板，再填写无法自动推导的本机差异：

```bash
test -f .env || cp .env.example .env
```

诊断命令：

```bash
./scripts/doctor.sh sim
./scripts/doctor.sh hardware can0
./scripts/doctor.sh haptics
```

注意：`doctor.sh` 会检查 `install/setup.bash`，所以全新 checkout 在第一次构建前会报告“工作区尚未构建”。它是诊断器，不是安装器，也不会自动配置 CAN。

## 6. MANUS 输入和 `.mcal`

MANUS publisher 发布：

```text
/manus_glove_0  固定表示 right
/manus_glove_1  固定表示 left
```

控制器同时订阅两个 topic，再根据 `ManusGlove.side` 过滤当前 side。不要根据手套发现顺序重新解释 topic。

消息中的 `raw_nodes` 通过以下字段解析：

```text
chain_type: Hand / Thumb / Index / Middle / Ring / Pinky
joint_type: MCP / PIP / IP / DIP / TIP
pose.position: 节点三维位置
```

解析器不使用 raw node ID。重复节点、缺失节点、非有限坐标或退化骨架会抛出 `ValueError`，当前帧被丢弃，不会使用补零数据继续控制。

`.mcal` 的边界必须理解清楚：

```text
.mcal -> 由 MANUS SDK 加载 -> CoreSdk_SetGloveCalibration(...)
```

当前 Python retarget 层不解析 `.mcal`，也不会从 `.mcal` 自动提取操作者掌宽或每段骨长。`.mcal` 改善的是 MANUS SDK 输出的标定质量，不等于项目实现了“根据每位操作者骨长建立个体化 retarget 模型”。

标定入口：

```bash
source tools/setup_xr_env.sh
./tools/run_calibration_ui.sh
```

标定 UI 不参与正式运动 launch，运动启动前应关闭 UI。

## 7. 唯一的 Native-25 契约

```text
0       wrist

thumb:  1 CMC, 2 MCP, 3 IP, 4 TIP

index:  5 MCP, 6 PIP, 7 IP, 8 DIP, 9 TIP
middle: 10 MCP, 11 PIP, 12 IP, 13 DIP, 14 TIP
ring:   15 MCP, 16 PIP, 17 IP, 18 DIP, 19 TIP
pinky:  20 MCP, 21 PIP, 22 IP, 23 DIP, 24 TIP
```

MANUS 拇指原始命名只有四个节点，本项目按固定顺序解释为：

```text
MANUS Thumb MCP -> canonical CMC
MANUS Thumb PIP -> canonical MCP
MANUS Thumb DIP -> canonical IP
MANUS Thumb TIP -> canonical TIP
```

四指保留五点：

```text
MANUS MCP -> L20 metacarpals
MANUS PIP -> L20 proximal
MANUS IP  -> L20 middle
MANUS DIP -> L20 distal
MANUS TIP -> L20 tip
```

L20 distal 可作为 FK 观测点，但 URDF mimic 关系意味着它不一定对应新的独立 qpos 或新的 CAN byte。

旧 `standard`、`l20_root_mcp`、`l20_cmc_mcp` layout 不是当前 active runtime。不要重新添加 layout 分支，除非需求明确改变唯一契约。

## 8. 坐标变换与掌心注册

控制器先把 25 点平移到 wrist 原点，再应用 `manus_to_l20` 固定变换：

```text
diag(1, -1, 1)
```

`Retargeter.transform_native_keypoints()` 随后执行：

```text
固定 MANUS -> L20 轴变换
-> wrist/index MCP/middle MCP 建立掌心参考
-> side-specific mediapipe_rotation
-> mediapipe_scale
-> palm_width_scale 和 palm_gap_scale
-> palm_rotation_ccw_deg
-> finger_rotation_deg
```

左右手当前全局旋转：

```text
left:  x=9.05 deg,  y=-15 deg, z=0 deg
right: x=-20 deg,   y=-15 deg, z=-10 deg
```

四指固定长度 target 重建前，还会用以下五个点做统一相似变换：

```text
MANUS: wrist + index/middle/ring/pinky MCP
L20:   neutral wrist + 四个 metacarpals
```

该变换包含平移、proper rotation 和单一均匀 scale。`proper` 表示不允许镜像反射。四条手指链共享同一个变换，避免每根手指各自对齐后破坏掌面关系。

## 9. L20 固定骨长 target

对某一段 MANUS 骨架，先计算方向：

```text
d_h = p_h,next - p_h,current
u_h = d_h / ||d_h||
```

其中 `p_h` 是 MANUS 节点，`u_h` 是单位方向。再从 L20 neutral FK 获取对应机械段长 `L_r`，重建机械 target：

```text
p_target,next = p_target,current + u_h * L_r
```

因此：

```text
方向主要来自 MANUS
长度来自当前 side 的 L20 URDF
根点来自 L20 neutral 掌面
```

这解决了人手和机械手绝对尺寸不一致，但没有保留不同操作者的真实骨长比例。当前不同操作者在相同方向/角度下，会生成基本相同的 L20 固定长度链；个体差异只可能间接体现在 MANUS 方向和掌面注册中。若未来需要个体化比例，必须新增明确的人体骨长采集、配置持久化及映射策略，不能声称 `.mcal` 已经完成该功能。

### 9.1 拇指 target offset

当前左右手：

```yaml
thumb_target_offset_m: [0.02, 0.0, -0.01]
```

该偏置只加到 thumb MCP/IP/TIP，即 `target[2:5]`，CMC 保持锚定。原因是 `full_hand_origin: mcp` 下，四点共同平移会在相对向量中被抵消，只改变显示而不一定改变求解。

### 9.2 四指 target offset

当前左右手：

```yaml
long_finger_target_offset_m:
  index:  [0.0, 0.0, 0.02]
  middle: [0.0, 0.0, 0.02]
  ring:   [0.0, 0.0, 0.02]
  pinky:  [0.0, 0.0, 0.0]
```

每根长手指的 MCP/PIP/IP/DIP/TIP 整条 target 链刚性平移，所以该 target 链内部骨段长度不变。为了让这种整体平移影响 IK，优化器包含 `w_long_finger_target_offset` 对应的额外 Cartesian loss。仅改变方向 loss 无法感知整条链的共同平移。

## 10. Pinocchio、Jacobian 和解析梯度 IK

### 10.1 Pinocchio 的职责

Pinocchio 读取 side-specific L20 URDF，建立关节树、关节限位、link frame 和 mimic 映射。给定当前关节向量 `q`，它计算：

```text
x_i(q): 第 i 个目标 link 的三维位置
J_i(q): x_i 对所有独立关节 q 的位置 Jacobian
```

Jacobian 的含义是：

```text
delta x_i ~= J_i(q) * delta q
```

即关节变化 `delta q` 会造成 link 位置变化 `delta x_i`。

### 10.2 位置损失梯度

若某个 link 的位置误差为：

```text
e_i(q) = x_i(q) - t_i
```

`t_i` 是 target。普通平方损失可写成：

```text
L_i(q) = 1/2 * ||e_i(q)||^2
```

根据链式法则，对 q 的梯度为：

```text
dL_i/dq = J_i(q)^T * e_i(q)
```

当前实现使用 Huber loss，而不是所有误差都直接平方；原理仍然是先计算损失对空间误差的导数，再左乘 Jacobian 转成对关节变量的导数。

### 10.3 方向损失梯度

对一段由两个 FK 点形成的机器人向量：

```text
v(q) = x_b(q) - x_a(q)
```

其单位方向为：

```text
u(q) = v(q) / ||v(q)||
```

目标单位方向为 `u_target`。方向误差可表示为 `u(q)-u_target`。向量 Jacobian 是：

```text
J_v(q) = J_b(q) - J_a(q)
```

单位化还需要乘上归一化导数：

```text
du/dv = (I - u*u^T) / ||v||
```

因此方向损失最终也能得到对 q 的解析梯度。解析梯度比数值差分更适合 60 Hz 连续求解，因为不需要为每个关节反复扰动并重新做 FK。

### 10.4 NLopt 求解设置

当前 `BaseOptimizer` 使用：

```text
algorithm: NLopt LD_SLSQP
maxeval: 50
ftol_abs: 1e-4
lower/upper bounds: L20 URDF joint limits
initial qpos: 上一帧 qpos；首次为 joint limit 中值
```

`norm_delta: 0.04` 对关节变化增加正则，使相邻帧更连续。若 NLopt 抛出 `RuntimeError`，当前 optimizer 会打印错误并返回本次初始 qpos，通常等于上一帧姿态。不可达 target 没有单独的可达性分类，求解器会在关节限位内寻找损失较小的近似解，因此可能贴近限位或在局部解分支间变化。

## 11. 当前损失函数

当前左右手主要参数相同：

```yaml
native_25_position_weights: [0.0, 0.0, 0.0, 0.0, 0.0]
native_25_direction_weights: [0.0, 2.0, 4.0, 8.0]
w_long_finger_target_offset: 1.0
w_hyper: 0.5
w_couple: 0.0
pinch_thumb_enabled: false
```

四个方向权重依次对应：

```text
MCP -> PIP: 0.0
PIP -> IP:  2.0
IP  -> DIP: 4.0
DIP -> TIP: 8.0
```

普通五点位置权重当前全部为零，但代码接口仍存在。`w_long_finger_target_offset` 是另一条专门让非零四指 target offset 生效的位置项，不能与 `native_25_position_weights` 混为一谈。

`w_hyper` 是超伸软约束；`w_couple=0` 表示通用耦合损失关闭，机械耦合主要由 URDF mimic 表达。`pinch_thumb_enabled=false` 表示当前不启用旧 adaptive pinch 分支。

优化器内部几何损失使用 cm，配置中的 `*_offset_m` 使用 m，进入损失前会做单位换算。

## 12. 一套骨架与两个优化分区

当前输入和 target 都只有一套 Native-25 骨架，但 YAML 设置：

```yaml
ik_fingers: [thumb, index, middle, ring, pinky]
split_thumb_optimizer: true
```

运行时创建：

```text
thumb optimizer: thumb 独立 qpos
long optimizer:  index/middle/ring/pinky 独立 qpos
```

每帧分别求解，再按互不重叠的 qpos index 合并。这样做不是因为有两套 MANUS 骨架，而是为了隔离非线性局部优化，避免四指 target 变化影响已经校准的拇指局部解。

设置 `split_thumb_optimizer: false` 才会变成一个全手 NLopt 问题。理论上关节不共享时可以合并，但目标函数、正则项、初值和局部最优仍会让各手指在数值求解中相互影响。改动此项必须重新验证左右手拇指连续性、对指动作和不可达 target 行为。

## 13. 低通滤波和控制频率

当前真机控制频率默认 60 Hz。左右手 YAML 当前为：

```yaml
lp_alpha: 0.20
thumb_lp_alpha: 0.15
long_finger_lp_alpha: 0.10
```

分区模式下，拇指和四指使用独立 alpha。滤波公式：

```text
y_k = y_(k-1) + alpha * (x_k - y_(k-1))
```

alpha 越大响应越快、噪声越明显；alpha 越小更平滑、跟随延迟更大。`lp_alpha` 是兼容 fallback，不应把它误认为当前所有关节都只使用同一个值。

控制器订阅回调只保存最新完整 MANUS 帧，60 Hz timer 每次消费一帧。旧帧不会排队求解，这对限制端到端延迟很重要。

## 14. qpos 到 L20 20-byte 命令

canonical slot 语义：

```text
0..4    thumb/index/middle/ring/pinky root flexion
5..9    thumb roll + 四指 MCP roll/abduction
10      thumb yaw
11..14  fixed/reserved
15      thumb MCP
16..19  index/middle/ring/pinky PIP-derived flexion
```

每个 slot 的 `min_rad/max_rad`、`min_command/max_command`、multiplier 和 fixed value 都在：

```text
src/manus-l20-controller/config/l20_command_left.yaml
src/manus-l20-controller/config/l20_command_right.yaml
```

canonical 与厂商 SDK 的拇指 slot 定义不同，adapter 在发送边界交换：

```text
canonical slot 5  thumb roll -> SDK slot 10
canonical slot 10 thumb yaw  -> SDK slot 5
```

不要在优化器、command mapper 和 driver 三处重复交换，否则 roll/yaw 会再次错位。

## 15. 命令 limiter、watchdog 和 estop

### 15.1 Command limiter

`L20CommandRateLimiter` 同时执行：

```text
1. 将每个 byte clamp 到 safety.min_command/max_command
2. 将每周期变化限制在 +/- max_delta_per_cycle
```

当前左右手：

```yaml
max_delta_per_cycle: 30
```

`command_limiter_enabled:=false` 会同时绕过安全边界 clamp 和 slew limiter，不只是关闭“速度限制”。此选项仅适合受控诊断，不能作为 IK 问题的长期修复。

### 15.2 Watchdog

默认超时 `0.30 s`。超过该时间未收到当前 side 的有效 MANUS 帧后：

```text
reset Retargeter LP filter
clear last fused qpos
持续发布 safe_command
若 limiter 开启，则逐周期向 safe_command 收敛
```

watchdog 只监视 MANUS 输入，不会断电，也不会停止 ROS driver。当前 watchdog 不会清除位置导纳已积累的 force offset，这是已知风险。

### 15.3 软件 estop

控制器订阅全局 `/l20/estop`，消息类型 `std_msgs/Bool`。`true` 时：

```text
reset LP filter
reset force controller offsets
clear last fused qpos
发布 safe_command
```

双手默认订阅同一个 topic，因此一次软件 estop 会作用于两侧。它仍不是物理急停、驱动器禁能或 STO。真机部署必须保留可触达的硬件断能方案。

## 16. MuJoCo 与真机的差异

MuJoCo 使用同一 MANUS 解析、坐标变换、target 重建和 IK，但不会经过 L20 CAN driver。当前 `thumb_sim_mode:=angles` 下，拇指直接使用连续 qpos；四指通过 command bytes 映射回仿真 qpos，以接近真机命令离散化。

真机链路：

```text
IK qpos
-> qpos LP filter
-> canonical command mapper
-> optional command limiter
-> SDK slot adapter
-> l20_driver
-> CAN
```

真机控制器会把实际发布 command 反解回 qpos，作为下一帧 temporal regularization 的参考。因此 limiter 开启时，warm start 跟随的是实际发送姿态，而不是未经限幅的理想 IK 输出。

可视化中的青色拇指链来自 L20 FK overlay，不代表项目同时向优化器输入第二套拇指骨架。

## 17. 触觉反馈

硬件 launch 只有在 `enable_haptics:=true` 时启动触觉源和反馈节点。

topic 映射：

```text
L20 left force  -> /manus_l20_haptics/left/force
L20 right force -> /manus_l20_haptics/right/force

left MANUS vibration  -> /manus_glove_1/vibration_cmd
right MANUS vibration -> /manus_glove_0/vibration_cmd
```

默认参数：

```text
tactile_rate_hz: 20.0
tactile_read_mode: auto
tactile_matrix_reduce: max
tactile_matrix_sleep_sec: 0.005
haptic_normal_force_full_scale: 100.0
haptic_attack_alpha: 1.0
haptic_release_alpha: 1.0
haptic_contact_threshold: 0.0
haptic_contact_min_intensity: 0.10
haptic_max_intensity: 1.0
```

矩阵触觉模式默认取每根手指矩阵中的最大有效 cell。正力值被线性归一化到振动强度；接触后至少输出 `contact_min_intensity`，零力在下一触觉帧停止。五个输出按 thumb/index/middle/ring/pinky 排列。

触觉源和运动 driver 可能并行访问同一 CAN 接口。若出现 CAN 查询延迟或运动抖动，应先降低 `tactile_rate_hz` 并分别观察触觉和运动 topic，不能把触觉轮询加入 60 Hz IK 回调。

独立 smoke test：

```bash
./scripts/run.sh haptics \
  hand_side:=left \
  can:=can0 \
  glove_id:=1 \
  mock:=true
```

独立 haptics launch 的默认 force topic 是 `/manus_l20_haptics/force`；完整 hardware launch 使用带 side 的 topic。调试时不要混淆二者。

## 18. 实验性位置导纳控制

启用条件：

```text
hardware launch: enable_force_control:=true
触觉输入: /manus_l20_haptics/{side}/force
```

每根手指维护一个三维 offset。根据 target 根点到 tip 的当前方向 `u` 和力误差：

```text
e_f = measured_force - target_force
v = admittance_gain * e_f
offset_(k+1) = offset_k + u * clamp(v) * dt
```

超过目标力时沿伸展方向退让，低于目标力时沿闭合方向修正；超过 `max_force` 时附加最大开指速度。offset 有最大模长限制，只加到每指根点之后的 downstream targets，thumb CMC 和长指 MCP 根点保持锚定。

这属于位置导纳，不是严格力控：

```text
没有电机电流/力矩控制
没有动力学模型或质量-阻尼-刚度模型
没有稳定性证明
输出仍然经过 IK、byte 映射和位置驱动
```

当前配置默认关闭，默认 `max_compliance_offset=0.10 m` 对 L20 尺度偏大，未经真机逐指验证前应显著缩小。

### 18.1 当前必须修复或确认的风险

1. 控制器无论 `enable_force_control` 是否开启，都把 `self._force_controller.config.position_weight` 传给 `solve_native25()`。默认值为 `1.0`，所以关闭力控时也可能启用额外动态位置损失。这与“关闭后完全不影响原 IK”不一致。

2. `FingerForce.valid=false`、负数力值或触觉超时只会停止继续积分，不会把已有 offset 清零或衰减回零。恢复触觉前，旧偏置仍可继续作用于 target。

3. MANUS watchdog 重置 qpos filter 和 warm start，但不重置 force offset。只有软件 estop 当前会调用 `force_controller.reset()`。

4. 当前只有数学单元测试，没有真实 L20 触觉闭环下的稳定性、最大位移、物体释放和失联恢复验证。

在以上问题处理和真机验证完成前，不应把 `enable_force_control` 作为默认生产功能。

## 19. ROS 节点和 topic

主要节点：

```text
manus_data_publisher                  MANUS 数据和振动 SDK 边界
manus_l20_controller_{side}          解析、target、IK、command
l20_sdk_command_adapter_{side}       canonical -> SDK slot
l20_driver                           SDK/CAN 真机发送
manus_l20_mujoco_sim_{side}          MuJoCo 仿真
manus_l20_tactile_source_{side}      L20 触觉采集
manus_l20_haptic_feedback_{side}     force -> vibration
```

主要 topic：

```text
/manus_glove_0                       right ManusGlove
/manus_glove_1                       left ManusGlove
/manus_glove_0/vibration_cmd         right ManusVibrationCommand
/manus_glove_1/vibration_cmd         left ManusVibrationCommand
/l20/{side}/command                  canonical UInt8MultiArray[20]
/l20/{side}/sdk_command              SDK layout UInt8MultiArray[20]
/manus_l20_haptics/{side}/force      FingerForce
/l20/estop                           Bool
```

具体 landmarks 和 driver topic 以 launch 中传参为准。排查“节点启动但无数据”时依次检查：进程是否仍存活、MANUS topic 是否发布、`msg.side` 是否正确、控制器 command topic 是否变化、adapter 输出是否变化、CAN 是否 up。

`libncurses.so.6: no version information available` 和 `libtinfo.so.6: no version information available` 通常是 Conda 动态库版本警告，本身不能证明节点已成功运行，也不能解释 `ros2 node list` 为空。必须继续查看进程退出码和完整 launch 日志。

## 20. 正式构建、测试和启动

所有脚本都会自行定位仓库根目录，可从任意当前目录执行。以下示例假设当前 shell 位于仓库根目录，仅为简洁。

构建：

```bash
./scripts/build.sh
```

测试：

```bash
./scripts/test.sh
```

左手 MuJoCo：

```bash
./scripts/run.sh sim \
  side:=left \
  manus_layout:=l20_native_25 \
  thumb_sim_mode:=angles
```

右手只需改为 `side:=right`，双手改为 `side:=both`。

左手真机：

```bash
./scripts/run.sh hardware \
  side:=left \
  manus_layout:=l20_native_25 \
  enable_l20_hardware:=true \
  l20_can:=can0 \
  debug_thumb_command:=false
```

第一次连接或修改映射后，应先使用：

```text
enable_l20_hardware:=false
```

完成 dry-run，再在机械手固定、物理急停可用的条件下启用硬件。

启用触觉：

```bash
./scripts/run.sh hardware \
  side:=left \
  manus_layout:=l20_native_25 \
  enable_l20_hardware:=true \
  enable_haptics:=true \
  l20_can:=can0 \
  tactile_read_mode:=auto \
  debug_thumb_command:=false
```

双手若使用不同 CAN：

```bash
./scripts/run.sh hardware \
  side:=both \
  manus_layout:=l20_native_25 \
  enable_l20_hardware:=true \
  l20_left_can:=can0 \
  l20_right_can:=can1 \
  debug_thumb_command:=false
```

实验性导纳只能在触觉可用时启用：

```bash
./scripts/run.sh hardware \
  side:=left \
  manus_layout:=l20_native_25 \
  enable_l20_hardware:=true \
  enable_haptics:=true \
  enable_force_control:=true \
  l20_can:=can0 \
  tactile_read_mode:=auto \
  debug_thumb_command:=false
```

## 21. 配置入口和调参顺序

主要配置文件：

```text
retarget_manus_l20_left.yaml   左手 frame、target、loss、filter、force
retarget_manus_l20_right.yaml  右手 frame、target、loss、filter、force
l20_command_left.yaml          左手 qpos-byte、safe pose、safety
l20_command_right.yaml         右手 qpos-byte、safe pose、safety
```

建议按以下顺序调参：

```text
1. 确认 MANUS 25 点语义和 side
2. 确认 L20 URDF link/mimic 与真机一致
3. 校准全局掌心坐标 mediapipe_rotation
4. 校准 palm width/gap 和 finger rotation
5. 必要时使用 Cartesian target offset
6. 调整 IK direction/position 权重
7. 调整 thumb/long-finger LP alpha
8. 最后验证 qpos-byte 映射和 command safety
```

不要用低通滤波掩盖错误的坐标变换，不要用 command limiter 掩盖 IK 跳解，也不要用旋转参数代替真正的位置偏置。

单位约定：

```text
URDF/qpos: rad 和 m
rotation YAML: degree
target offset YAML: m
optimizer 几何 loss 内部: cm
L20 command: uint8 0..255
```

## 22. 测试范围

统一入口当前覆盖：

```text
src/manus-l20-controller/test
src/manus-l20-retargeting/test
src/manus-l20-haptics/test
```

测试主要验证纯数学和软件契约，例如 Native-25 解析、固定骨长、offset、optimizer、command mapping、触觉映射和 force controller。测试通过不等于以下硬件行为已验证：

```text
MANUS USB/授权/真实 .mcal
左右手实际 CAN 方向和极限
触觉矩阵返回值语义
MANUS 马达真实振动
导纳闭环稳定性
物理急停和断能
```

修改后最小收尾：

```bash
git diff --check
./scripts/test.sh
./scripts/build.sh
```

若硬件不在场，必须明确写“未执行真机验证”，不能写成测试通过。

## 23. 当前保留但不是 active 主链路的代码

`VectorOptimizer` 存在于 `opt/vector.py`，但当前 YAML 选择 `AdaptiveOptimizerAnalytical`，active launch 不会实例化它。

通用 21 点 helper 和 thumb companion view 仍用于兼容及拇指 objective，不代表 runtime 支持第二种 layout。当前控制器入口只接受 `l20_native_25`。

`native_25_position_weights` 当前为零，但解析、校验和 loss 接口仍保留，属于明确可配置能力，不应只删除 YAML。

`pinch_thumb_enabled` 分支存在，但当前左右手关闭。

删除任何“看起来没调用”的优化器能力前，必须检查 YAML factory、测试、兼容接口和后续适配计划。当前项目来自更通用的 retargeting 基础，active 路径和保留能力应在文档中区分，不能仅凭一次 launch 的 import 路径决定删除。

## 24. 已知限制和技术债务

1. retarget 层不解析 `.mcal`，没有操作者骨长和掌宽的自动个体化模型。
2. 不可达 target 没有显式工作空间投影或解质量阈值。
3. 拇指与四指仍为两个 NLopt 分区，并非单一全手优化问题。
4. 位置导纳存在第 18.1 节列出的关闭语义、失效恢复和 offset 生命周期问题。
5. `max_compliance_offset=0.10 m` 未经真机安全标定。
6. 软件 estop/watchdog 不是硬件级急停。
7. 触觉读取与运动 driver 共享 CAN 时需要现场验证带宽和争用。
8. 外部 SDK、URDF、meshes 和部分 driver 资产可能被 `.gitignore` 忽略，Git clone 本身不足以复现真机环境。
9. `doctor.sh` 不能安装系统依赖或构建 workspace，目前没有独立 `scripts/setup.sh`。
10. 仓库文档和配置可能正在同一未提交工作区中修改，接手者必须先审查 diff。

## 25. 修改规则

1. 先读 active launch、左右手 YAML 和真实入口代码，再修改。
2. 保持 Native-25 的 25 个 slot 在 parser、geometry、optimizer、MuJoCo overlay 和测试中一致。
3. 不要删除 `geometry_msgs`。它由 MANUS 消息中的 Pose/Quaternion 和 C++ publisher 直接依赖，不是 IK 残留。
4. 不要删除 URDF mimic 标签，否则 FK、独立 qpos 和真机机械耦合会不一致。
5. 不要在源码或文档写个人绝对路径；外部资产通过 `.env` 或 launch 参数提供。
6. 不要从历史备份或旧仓库直接覆盖 active optimizer 文件。
7. 新增 fallback、重试或模拟模式必须有真实需求，且必须显式可观测。
8. 真机安全相关修改必须扩大测试范围，并明确尚未执行的硬件验证。
9. 不要用 `git reset --hard` 或 `git checkout --` 覆盖用户工作区。
10. 收尾时检查临时 print、DEBUG、硬编码路径、未使用临时脚本和 `git diff --check`。

## 26. 最短接手摘要

```text
项目：ROS 2 MANUS -> LinkerHand L20 双手遥操作
唯一 layout：l20_native_25
输入：一套 wrist + thumb 4 点 + 四指各 5 点的 25 点骨架
几何：MANUS 方向 + L20 URDF 固定骨长 + 掌心相似注册
IK：Pinocchio FK/Jacobian + NLopt LD_SLSQP 解析梯度
分区：split_thumb_optimizer=true，拇指和四指分开求解后合并 qpos
滤波：thumb alpha=0.15，long fingers alpha=0.10
输出：canonical uint8[20]，adapter 交换 thumb roll/yaw SDK slots
安全：command bounds/slew、0.30 s MANUS watchdog、/l20/estop
触觉：L20 force -> MANUS vibration，可选
导纳：实验性、默认关闭，当前存在关闭语义和 offset 生命周期风险
.mcal：只由 MANUS SDK 加载，retarget 不解析，不自动提取人体骨长
正式入口：scripts/doctor.sh、build.sh、test.sh、run.sh
```
