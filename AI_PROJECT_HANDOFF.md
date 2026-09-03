# manus-l20-teleop 项目交接说明

这是一份面向其他 AI 的当前项目交接文档。分析或修改项目时，应以当前源码、当前左右手 YAML 和两个 active launch 文件为准；旧 README、旧 layout 描述以及 `temp/`、`third_party/` 下的参考副本不能覆盖本文的当前运行约定。

## 1. 项目目标和当前状态

项目把 MANUS 手套的原始 ROS2 骨架转换为 LinkerHand L20 的关节控制命令，支持 MuJoCo 仿真和真实 L20 CAN 控制：

```text
MANUS SDK
  -> manus_ros2 / manus_ros2_msgs
  -> MANUS semantic raw_nodes
  -> canonical l20_native_25 skeleton
  -> MANUS-L20 坐标变换
  -> L20 固定长度 target 重建
  -> AdaptiveOptimizerAnalytical
  -> L20 independent qpos
  -> LP filter
  -> L20 canonical uint8[20]
  -> MuJoCo 或 SDK layout adapter / CAN
```

当前工作区：

```text
/home/huangzizhe/work/manus-l20-teleop
```

写本文时的 Git 状态：

```text
branch: refactor/l20-only-cleanup
HEAD:   e32d9ef5fb223bc208f254e8edc714c44ff83cd2
```

当前工作区有本次触觉模块的未提交实现，以及用户对左手 command YAML 的未提交调参。
接手时必须先执行 `git status`，不要覆盖或回滚已有修改。

当前运行时只支持一个布局：

```text
l20_native_25
```

左右手共用同一套代码，通过 `side:=left` 或 `side:=right` 选择单手，通过
`side:=both` 同时启动左右两套控制链。每一侧使用对应的 MANUS 标定、retarget
YAML、command YAML 和 L20 URDF。

## 2. 两条正式运行入口

### 2.1 左手 MuJoCo 仿真

```bash
cd /home/huangzizhe/work/manus-l20-teleop
source tools/setup_xr_env.sh
colcon build --symlink-install
source install/setup.bash

ros2 launch manus_l20_bringup manus_l20_hybrid_mujoco.launch.py \
  side:=left \
  manus_layout:=l20_native_25 \
  thumb_sim_mode:=angles
```

### 2.2 左手真机

建议先用 `enable_l20_hardware:=false` 做 dry-run，确认输入骨架、命令方向和安全姿态，再打开 CAN：

```bash
ros2 launch manus_l20_bringup manus_l20_hybrid_hardware.launch.py \
  side:=left \
  manus_layout:=l20_native_25 \
  enable_l20_hardware:=true \
  l20_can:=can0 \
  debug_thumb_command:=false
```

当前硬件 limiter 默认开启。如果要进行用户已经验证过的无 slew 限幅测试，可以显式添加：

```bash
command_limiter_enabled:=false
```

这只关闭控制器的命令边界和每周期最大变化过滤，不会关闭 MANUS watchdog、软件急停，也不改变 L20 SDK adapter。真机测试必须保留物理急停。

### 2.3 右手

右手命令只需要把上面两条命令中的 `side:=left` 改为 `side:=right`。右手使用：

```text
src/manus-l20-controller/config/retarget_manus_l20_right.yaml
src/manus-l20-controller/config/l20_command_right.yaml
src/l20_description/urdf/linkerhand_L20v10.1_right.urdf
MANUS_RIGHT_CALIBRATION
```

仿真和真机 launch 都已经把左右手节点放在条件分支里；单手模式只运行所选
side 的控制器、adapter 和 driver，`side:=both` 会同时运行两侧节点。MANUS
publisher 无论哪种模式都只启动一次，并发布两只手的消息。

## 3. 两条命令的依赖筛选

### 3.1 仿真和真机共同依赖

```text
src/input_devices/manus_input/manus_ros2
src/input_devices/manus_input/manus_ros2_msgs
MANUS SDK 动态库和 USB/设备权限
对应左右手 .mcal 标定文件
src/manus-l20-controller
src/manus-l20-retargeting
src/l20_description 的所选 side URDF
src/manus_l20_bringup
```

Python 运行时需要：

```text
Python 3.10, numpy, scipy, PyYAML, MuJoCo, NLopt, Pinocchio
```

ROS2 侧主要需要 ROS Humble、`rclpy`、`std_msgs`、`sensor_msgs`、`geometry_msgs`、`launch`、`launch_ros` 以及 MANUS 消息包。

启用触觉时还需要当前工作区的 `manus_l20_haptics_msgs` 和
`manus_l20_haptics`，以及 `vendor/l20_sdk` 中的 Python CAN 依赖。

### 3.2 只有 MuJoCo 需要

```text
MuJoCo Python runtime
L20 URDF
L20 meshes
manus_l20_mujoco_sim
```

MuJoCo 不需要 `l20_driver`、`vendor/l20_sdk` 的 CAN/SDK 发送过程、`l20_sdk_command_adapter` 或 CAN interface。

### 3.3 只有真机需要

```text
src/l20_driver
vendor/l20_sdk
l20_sdk_command_adapter
可用并正确配置的 can0
```

真机 launch 默认启动三个 side 条件节点；设置 `enable_haptics:=true` 后再启动两个触觉节点：

```text
manus_l20_controller -> /l20/{side}/command
l20_sdk_command_adapter     -> /l20/{side}/sdk_command
l20_driver/driver_node      -> L20 CAN
manus_l20_tactile_source    -> L20 tactile CAN（可选）
manus_l20_haptic_feedback   -> MANUS vibration command（可选）
```

`enable_l20_hardware:=false` 仍会启动 driver 节点，但 driver 处于 dry-run，不应实际驱动硬件。

### 3.4 标定 UI 不是运动运行时

标定文件由以下工具生成或更新：

```bash
source tools/setup_xr_env.sh
./tools/run_calibration_ui.sh
```

标定 UI 不参与 MuJoCo 或真机运动 launch。启动运动前关闭 UI，并确认 launch 实际加载的是 `Calibration_left.mcal` 或 `Calibration_right.mcal`。`LeftMetaglovePro.mcal` 和 `RightMetaglovePro.mcal` 是包内参考文件，不应误当作当前 side 的运行标定文件。

## 4. 目录结构和职责

```text
src/
├── manus-l20-controller/manus_l20_controller/
│   ├── manus_landmarks.py       MANUS raw_nodes -> 25 点语义骨架
│   ├── l20_geometry.py          L20 固定骨段长度 target 重建
│   ├── manus_l20_controller_node.py   真机/命令控制器
│   ├── manus_l20_mujoco_sim.py  MuJoCo 控制器和可视化
│   ├── l20_command_mapper.py    qpos -> canonical 20-byte command
│   ├── l20_sdk_layout.py        canonical -> 安装 SDK layout
│   └── l20_sdk_command_adapter.py ROS command adapter
├── manus-l20-controller/config/           左右手 retarget/command YAML
├── manus-l20-controller/test/             controller 单元测试
├── manus-l20-retargeting/manus_l20_retargeting/
│   ├── retarget.py              Retargeter 和 thumb/long partition
│   ├── robot.py                 URDF、FK、Jacobian、mimic qpos
│   ├── mediapipe.py             MANUS-L20 frame transform
│   └── opt/
│       ├── base.py              BaseOptimizer、NLopt、LPFilter
│       ├── adaptive_analytical.py 当前 analytical IK
│       └── vector.py             保留的 VectorOptimizer 实验接口
├── input_devices/manus_input/
│   ├── manus_ros2/              MANUS SDK C++ publisher
│   └── manus_ros2_msgs/          ManusGlove/ManusRawNode/ManusVibrationCommand 消息
├── manus-l20-haptics-msgs/                  FingerForce 消息
├── manus-l20-haptics/                       L20 触觉读取和 MANUS 振动映射
├── l20_description/             L20 URDF 和 meshes
├── l20_driver/                  L20 CAN/SDK driver
└── manus-l20-bringup/         两个 active launch 文件

tools/
├── setup_xr_env.sh              xr 环境和路径初始化
├── run_calibration_ui.sh         MANUS 标定 UI 入口
└── manus_calibration_*.py       标定工具
```

## 5. MANUS ROS 输入

MANUS publisher 发布：

```text
/manus_glove_0
/manus_glove_1
```

消息类型是 `manus_ros2_msgs/ManusGlove`。控制器订阅两个 topic，并用 `msg.side` 过滤当前左右手。`ManusGlove` 内含 `raw_nodes`，每个节点通过 `chain_type`、`joint_type` 和 `pose.position` 解释。

`manus_landmarks.py` 不依赖 ROS，可以单独测试或处理录制数据。不能用 raw node id 作为稳定骨架契约；转换代码按 `chain_type` 识别 `Thumb/Index/Middle/Ring/Pinky`，按 `joint_type` 识别 `MCP/PIP/IP/DIP/TIP`。

缺失、重复、非有限、退化的输入帧会抛出 `ValueError`，控制器丢弃该帧，不会用零点或旧的半骨架继续求解。

## 6. 唯一的 l20_native_25 骨架

当前 25 点输入契约是：

```text
0       wrist

thumb:  1 CMC, 2 MCP, 3 IP, 4 TIP

index:  5 MCP, 6 PIP, 7 IP, 8 DIP, 9 TIP
middle: 10 MCP, 11 PIP, 12 IP, 13 DIP, 14 TIP
ring:   15 MCP, 16 PIP, 17 IP, 18 DIP, 19 TIP
pinky:  20 MCP, 21 PIP, 22 IP, 23 DIP, 24 TIP
```

MANUS 的四个拇指 raw node 名称是 `MCP/PIP/DIP/TIP`，但本项目把它们按顺序解释为：

```text
MANUS MCP -> canonical thumb CMC
MANUS PIP -> canonical thumb MCP
MANUS DIP -> canonical thumb IP
MANUS TIP -> canonical thumb TIP
```

四指保留 MANUS 完整五点：

```text
MANUS MCP -> L20 metacarpals
MANUS PIP -> L20 proximal
MANUS IP  -> L20 middle
MANUS DIP -> L20 distal
MANUS TIP -> L20 tip
```

L20 `distal` 是 URDF mimic 后的机械观测点，不是新的独立 qpos，也不会产生额外 CAN byte。

## 7. 从 raw skeleton 到 target

真机控制器和 MuJoCo 控制器使用相同的核心顺序：

```text
raw_nodes
  -> manus_raw_nodes_to_l20_25()
  -> 以 wrist 为原点
  -> manus_to_l20 坐标矩阵
  -> Retargeter.transform_native_keypoints()
  -> L20RetargetGeometry.native_25_target_keypoints()
  -> optimizer.solve_native25()
```

默认 `manus_transform` 是 `manus_to_l20`，矩阵为 `diag(1, -1, 1)`。随后 `Retargeter` 根据 `frame_keypoints=[wrist,index MCP,middle MCP]` 构造 MANUS-L20 palm frame，再应用 YAML 中的 `mediapipe_rotation`、`palm_rotation_ccw_deg`、scale、掌宽/掌间距和每指旋转参数。

`L20RetargetGeometry` 从当前 side 的 L20 URDF 做 neutral FK，提取 L20 实际段长和中性方向，然后用 MANUS 每段方向重建 target：

```text
方向：来自 MANUS
长度：来自 L20 URDF
```

因此 MANUS 手指弯曲或伸缩不会改变 L20 target 的机械骨段长度。四指在构造前会使用 wrist + 四个 MCP 做一个统一的刚体相似变换，把 MANUS palm 放到 L20 palm frame；之后每条链仍用 L20 固定段长。

## 8. target 偏置参数

### 8.1 拇指

当前左右手 YAML 都有：

```yaml
thumb_target_offset_m: [0.02, 0.0, -0.01]
```

单位是米，坐标在变换后的 MANUS-L20 frame 中。它加到拇指的 MCP/IP/TIP target 上，CMC 根点保持锚定到 L20 neutral base：

```text
target[2:5] += thumb_target_offset_m
```

它是 Cartesian target 偏置，不是旋转，也不是改变某一节骨段长度。当前实现特意只偏置 CMC 后的点；如果把四个拇指点整体平移，`full_hand_origin: mcp` 下的相对向量可能把平移抵消。

### 8.2 四指

当前左右手 YAML 都有：

```yaml
# left
long_finger_target_offset_m:
  index:  [0.0, 0.0, 0.02]
  middle: [0.0, 0.0, 0.02]
  ring:   [0.0, 0.0, 0.02]
  pinky:  [0.0, 0.0, -0.02]

# right (当前工作区调参)
long_finger_target_offset_m:
  index:  [0.0, 0.0, 0.02]
  middle: [0.0, 0.0, 0.02]
  ring:   [0.0, 0.0, 0.02]
  pinky:  [0.0, 0.0, 0.0]

w_long_finger_target_offset: 1.0
```

每条完整五点链刚性平移：`MCP/PIP/IP/DIP/TIP` 全部加同一个偏置，因此不会改变
target 内部骨段长度。为了让平移影响 L20 pose，native-25 loss 额外对每根长手指的
`PIP/IP/DIP/TIP` 加 Cartesian Huber position loss；原有四段方向 loss 仍保留。
当前额外位置项没有直接比较 MCP 根点，所以不要把它描述成“完全独立的 MCP 根点校准”。

## 9. 当前优化器真实工作方式

### 9.1 外层入口

active YAML：

```yaml
optimizer:
  type: AdaptiveOptimizerAnalytical
  use_mimic_joints: true

retarget:
  keypoint_layout: l20_native_25
  ik_fingers: [thumb, index, middle, ring, pinky]
  split_thumb_optimizer: true
```

控制器调用：

```python
target = geometry.native_25_target_keypoints(transformed_native)
qpos = retargeter.optimizer.solve_native25(target, last_qpos=last_qpos)
```

### 9.2 一套输入骨架不等于一个 NLopt 问题

当前输入确实只有一套 25 点骨架，但因为 `split_thumb_optimizer: true`，`Retargeter` 创建：

```text
thumb_optimizer = AdaptiveOptimizerAnalytical(ik_fingers=[thumb])
long_optimizer  = AdaptiveOptimizerAnalytical(ik_fingers=[index,middle,ring,pinky])
```

每帧实际流程是：

```text
1. 25 点 target 转成一个兼容通用 21 点接口的 thumb view
2. thumb_optimizer.solve(thumb view)
3. long_optimizer.solve_native25(原始 25 点 target)
4. 依据不重叠 qpos indices 合并两次结果
5. LPFilter 过滤合并后的 qpos
```

这样做的原因不是两套 MANUS 骨架，而是防止四指变化触发拇指的 NLopt 局部解分支变化。拇指和四指的独立 qpos 被检查不能重叠。

如果要测试真正的单一全手问题，需要在左右手 YAML 中临时设置：

```yaml
split_thumb_optimizer: false
```

这时 `Retargeter` 使用一个 `AdaptiveOptimizerAnalytical`，`solve_native25()` 在一次 FK/Jacobian/NLopt 优化中同时计算 thumb 和四指目标。不要在没有对比实验的情况下把 `split_thumb_optimizer` 改掉，因为当前配置是为了保持已校准拇指的稳定分支。

### 9.3 NLopt 和 warm start

`BaseOptimizer` 对每个优化器设置：

```text
algorithm: NLopt LD_SLSQP
maxeval: 50
ftol_abs: 1e-4
lower/upper bounds: 来自 L20 URDF joint limits
```

初值优先使用上一帧 qpos，再裁剪到 URDF 限位；没有上一帧时使用关节限位中值。`norm_delta: 0.04` 对当前 active qpos 加上一帧变化正则。

`use_mimic_joints: true` 让 L20 URDF 的 `<mimic>` 关系参与 FK 和 qpos 映射。不要为了让 DIP 看起来独立而删除 mimic 标签；那会让优化模型和真机机械结构不一致。

### 9.4 当前左右手配置要以 YAML 为准

当前工作区的左右手配置不要求所有调参值相同。当前已确认的关键值为：

```text
                         left                         right
lp_alpha                0.20                         0.50
native_25_direction     [8.0, 4.0, 2.0, 4.0]        [8.0, 4.0, 2.0, 4.0]
thumb_target_offset     [0.02, 0.0, -0.01]           [0.02, 0.0, -0.01]
```

四指 offset 可能正在单独调参，不能根据本文或另一只手的值覆盖当前 YAML。启动前直接检查：

```text
src/manus-l20-controller/config/retarget_manus_l20_left.yaml
src/manus-l20-controller/config/retarget_manus_l20_right.yaml
```

## 10. 当前 native-25 损失函数

内部计算单位是 cm；YAML 中的 target offset 仍以米配置，进入 optimizer 前转换为 cm。

### 10.1 拇指项

拇指使用已校准的 full-hand 向量目标。当前 `full_hand_origin: mcp`，即比较 L20 thumb link 相对 thumb CMC origin 的向量，主要包括 CMC->MCP、CMC->IP、CMC->TIP 的误差，并使用 Huber loss。`pinch_thumb_enabled: false`，所以拇指不跟随长手指的 adaptive pinch alpha 切换分支。

### 10.2 四指方向项

左右手的具体值以 YAML 为准；当前工作区为：

```yaml
# left/right
native_25_direction_weights: [8.0, 4.0, 2.0, 4.0]

```

四个值依次对应：

```text
MCP -> PIP
PIP -> IP
IP  -> DIP
DIP -> TIP
```

当前主要依赖方向误差，不依赖五个点的普通 position loss：

```yaml
native_25_position_weights: [0.0, 0.0, 0.0, 0.0, 0.0]
```

方向项对 L20 的作用大致是：

```text
MCP -> PIP  -> MCP pitch/roll 方向
PIP -> IP   -> PIP/proximal 方向
IP  -> DIP  -> mimic distal 观测方向
DIP -> TIP  -> 末端方向
```

配置中还保留：

```yaml
w_long_finger_root_direction: 0.2
```

它是通用 21 点 analytical loss 中的四指 MCP->PIP 完整 3D 方向扩展，不会移动 MCP 根点。当前 native-25 专用循环的四段权重由 `native_25_direction_weights` 控制；使用 `split_thumb_optimizer: true` 时，拇指走通用 21 点 `solve()`，长手指走 native-25 `solve_native25()`，因此这个参数不会额外进入当前长手指 native-25 objective。不要把两个 objective 的参数作用混写。

### 10.3 可选位置项和约束

`native_25_position_weights` 是五个非负值，对应：

```text
metacarpals, proximal, middle, distal, tip
```

现在全为 0，因此默认不参与普通 native-25 位置 loss，但代码和参数接口必须保留，方便以后实验。

其他保留项：

```text
w_hyper=0.5, soft_min=0.0
  对 active PIP/DIP qpos 做软超伸惩罚

w_couple=0.0
  当前关闭；L20 mimic 已经表达机械耦合，不能随意开启

lp_alpha
  qpos 低通滤波系数，越小越平滑但延迟越大
```

当前左右手 `lp_alpha` 不同：

```text
left:  0.20
right: 0.50
```

MuJoCo launch 还会把 `filter_alpha` 默认设为 `1.0`，并直接覆盖 Retargeter 的 `lp_filter.alpha`；因此 MuJoCo 默认基本不做 qpos 低通，这不是一个独立的显示滤波器。真机不接收这个 launch 参数，使用 YAML 中的 `lp_alpha`。

### 10.4 拇指 target 不可达时的行为

当前没有“target 是否在拇指工作空间内”的显式判定。拇指 target 超出工作空间时，
NLopt 仍会在 URDF 关节限位内寻找损失较小的 qpos：

```text
可达 target        -> 尽量拟合 target
不可达 target      -> 停在限位内的近似最优姿态，可能贴近一个或多个关节边界
NLopt RuntimeError  -> 回退到本次初始 qpos，通常是上一帧 qpos
首次求解且无上一帧  -> 使用 URDF 关节限位中值
```

L20 左手拇指的 URDF 限位包括：

```text
thumb_cmc_roll   0 .. 1.3090 rad
thumb_cmc_yaw    0 .. 1.5882 rad
thumb_cmc_pitch  0 .. 0.7854 rad
thumb_mcp        0 .. 1.2217 rad
```

## 11. MuJoCo 和真机的差异

### 11.1 MuJoCo

`thumb_sim_mode:=angles` 是当前唯一支持的仿真模式。MuJoCo 每帧：

```text
求解 L20 qpos
-> canonical command bytes
-> 四指按 command bytes 反解 qpos
-> 拇指保留连续 L20 qpos
-> 写入 MuJoCo
```

因此仿真中的拇指保持连续角度，四指模拟 L20 command mapping。MuJoCo 还显示 MANUS 原始 25 点、L20 固定长度 target 和 L20 FK/native FK overlay；青色拇指链来自 L20 FK，不是额外的 target 骨架。

MuJoCo 不使用真机 command limiter，也不通过 CAN。

### 11.2 真机

真机控制器每帧：

```text
MANUS -> target -> L20 qpos -> LPFilter -> canonical 20-byte command
-> command bounds/slew limiter（默认开启）
-> ROS command topic
-> thumb roll/yaw SDK adapter
-> l20_driver
-> CAN
```

真机控制器缓存的是经过实际 command 反解后的 qpos，作为下一帧 `norm_delta` 的 warm-start 参考。因此 limiter 开启时，优化器会逐渐跟随“实际正在发送的姿态”。

## 12. L20 20-byte command 和安全层

canonical command slot：

```text
0..4    thumb/index/middle/ring/pinky root flexion
5..9    thumb roll + four long-finger MCP roll/abduction
10      thumb yaw
11..14  reserved/fixed
15      thumb MCP
16..19  index/middle/ring/pinky PIP-derived distal flexion
```

具体关节量程、byte polarity、multiplier、safe pose 和 safety envelope 都在 side-specific `l20_command_*.yaml`。不要从 slot 编号推测真实 SDK 槽位，因为安装的 L20 SDK 存在拇指 roll/yaw 槽位交换。

发送前：

```text
canonical slot 5 = thumb roll
canonical slot 10 = thumb yaw
        |
        v
sdk adapter 交换 slot 5 和 slot 10
        |
        v
L20 SDK / CAN
```

当前 limiter 类 `L20CommandRateLimiter` 做两件事：

```text
1. 每个 slot clamp 到 safety.min_command/max_command
2. 每个 control cycle 限制变化不超过 max_delta_per_cycle
```

当前配置值：

```text
left  max_delta_per_cycle: 30
right max_delta_per_cycle: 2
```

左手的 `30` 在 60 Hz 下允许单周期最多变化 30 个 byte，属于较宽的输出 slew
限制；它只限制真机命令输出。关闭
`command_limiter_enabled` 后连这一层保护也没有，不能用来修复 IK 分支问题。

`command_limiter_enabled:=false` 时，控制器直接发布 mapper 生成的 command（仍为 uint8），但 watchdog 超时和软件 estop 仍会发布 safe command；在真机上使用该开关必须明确接受失去 per-cycle slew protection 的风险。

MANUS watchdog 默认 0.30 秒。输入超时或软件 estop 后，控制器向 `safe_command` 运动；物理急停由真实硬件侧提供。

## 13. geometry_msgs 为什么必须保留

`geometry_msgs` 不是 analytical optimizer依赖，而是 MANUS ROS 消息和 publisher 的依赖：

```text
manus_ros2_msgs/ManusRawNode.msg
  -> geometry_msgs/Pose

manus_ros2_msgs/ManusGlove.msg
  -> geometry_msgs/Pose / Quaternion

manus_ros2 C++ publisher
  -> geometry_msgs::msg::Pose
```

所以必须保留：

```text
src/input_devices/manus_input/manus_ros2_msgs/package.xml
src/input_devices/manus_input/manus_ros2_msgs/CMakeLists.txt
src/input_devices/manus_input/manus_ros2/package.xml
src/input_devices/manus_input/manus_ros2/CMakeLists.txt
```

`manus_l20_controller` Python 代码没有直接构造 `geometry_msgs`，不要因为优化器不 import 它就从 MANUS 消息包删除；删除会导致消息生成或 C++ publisher 编译失败。

## 14. 当前保留但 active launch 不调用的能力

这些不是当前两条命令的必要路径，但暂时保留给后续适配和实验：

### 14.1 `VectorOptimizer`

代码：

```text
src/manus-l20-retargeting/manus_l20_retargeting/opt/vector.py
```

它通过显式 `retarget.key_vectors` 配置最小化人手和机器人之间的多组向量误差。当前 MANUS-L20 YAML 选择的是 `AdaptiveOptimizerAnalytical`，因此 `VectorOptimizer` 不会被 launch 加载。

### 14.2 通用 21 点 helper

`manus_raw_nodes_to_mediapipe()`、`Retargeter.retarget()` 和部分 FullHand/TipDir helper 仍支持 通用历史 21 点接口。active L20 controller 使用的是：

```text
manus_raw_nodes_to_l20_25()
transform_native_keypoints()
native_25_target_keypoints()
solve_native25()
```

21 点接口是兼容和测试能力，不是第二条 MANUS-L20 运行链路。

### 14.3 `pinch_thumb_enabled`

原 analytical optimizer 的 adaptive pinch 分支仍保留。当前 L20 YAML 设置为 `false`，防止拇指走 pinch 分支；而 active 的长手指 native-25 `solve_native25()` 使用固定的 native-25 方向/位置 objective，不调用通用 21 点的 pinch alpha 混合。不要把“参数存在”理解为当前拇指或长手指一定使用 pinch objective。

### 14.4 `native_25_position_weights`

当前全 0，数值上关闭，但解析、校验、loss 分支和测试保留。后续若启用，必须同时考虑方向项、位置项归一化和 L20 mimic 结构。

### 14.5 第三方优化器来源

```text
temp/external-retargeting-snapshot
third_party/external-retargeting-snapshot
```

这两个目录是参考/备份，不是 active Python import 来源。当前真正加载的 analytical package 是：

```text
src/manus-l20-retargeting/manus_l20_retargeting
```

检查实际 import：

```bash
source tools/setup_xr_env.sh
python -c "import manus_l20_retargeting; print(manus_l20_retargeting.__file__)"
```

不能把 `temp/` 或 `third_party/` 中的代码直接复制回 active 包，除非先比较当前本地修改和 L20 接口。

## 15. 不要误删或误判为残留的内容

当前两条 launch 不需要的旧 teleoperation 方向可以视为非 active 参考路径，例如旧 alternate hand path、PICO、SteamVR、Tianji、camera 或 Docker 流程。但删除前仍需用 `rg` 检查 ROS package、setup entry point 和测试是否引用它。

以下内容虽然不是每个节点都直接 import，但属于当前 runtime contract：

```text
manus_ros2_msgs
geometry_msgs
L20 URDF 的 mimic 标签
l20_description meshes
l20_command_mapper.py
l20_sdk_layout.py（真机）
l20_driver（真机）
MANUS .mcal 标定文件
```

当前只支持 `l20_native_25`。旧的 `standard`、`l20_root_mcp`、`l20_cmc_mcp` 如果在历史文档或参考代码中出现，不代表 launch 仍可用；active launch 和 controller 参数已经只接受 `l20_native_25`。

## 16. 构建、测试和导入路径检查

运行环境初始化：

```bash
source tools/setup_xr_env.sh
```

该脚本会激活 `xr` Conda 环境、source ROS Humble、加载已构建的 workspace install，并设置 Pinocchio/cmeel、NLopt、MuJoCo、L20 SDK 和左右手 URDF 路径。

构建：

```bash
colcon build --symlink-install
source install/setup.bash
```

脚本内部会把 colcon 构建隔离到系统 Python；不要因为运行时使用 Conda 就手动把 Conda Python 强行传给 ROS CMake。

纯 Python 测试：

```bash
source tools/setup_xr_env.sh
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 \
"$XR_CONDA_PREFIX/bin/python" -m pytest -q \
  src/manus-l20-controller/test src/manus-l20-retargeting/test
```

当前已知验证结果：

```text
最近一次 target offset 相关测试：11 passed
完整测试和 colcon build 的结果以当前工作区重新执行为准
左右手 Retargeter 配置应分别加载各自 YAML 和 URDF
```

检查 import 来源：

```bash
python -c "import manus_l20_retargeting; print(manus_l20_retargeting.__file__)"
```

应指向当前 workspace 的 `build/` 或 `install/`，不应指向 `temp/external-retargeting-snapshot`。

## 17. 资源、Git 和跨机器运行

以下资源可能被 `.gitignore` 忽略或依赖本机授权/硬件，不能假设仅 clone Git 就能完整运行：

```text
vendor/l20_sdk/
src/l20_description/urdf/*.urdf
src/input_devices/manus_input/manus_ros2/calibration/Calibration_left.mcal
src/input_devices/manus_input/manus_ros2/calibration/Calibration_right.mcal
MANUS SDK binaries / device permissions
CAN interface configuration
xr Conda environment
```

换机器时至少准备 ROS Humble、Python 3.10 xr environment、MANUS SDK、左右手 `.mcal`、左右手 L20 URDF 和 meshes、L20 SDK、Pinocchio/NLopt/MuJoCo/NumPy/SciPy/PyYAML，以及 CAN 权限和 bitrate。

启动真机前检查：

```bash
ip -details link show can0
```

必要时按硬件文档设置 CAN bitrate 并执行 `ip link set can0 up`。`Network is down` 通常是 CAN 未上电、未 up 或设备链路问题，不是 IK 代码错误。

## 18. 给其他 AI 的修改规则

1. 先读本文件、`MANUS_L20_WORKFLOW.md`、`docs/manus-l20.md`，再读 active launch 和当前左右手 YAML。

2. 修改前执行：

```bash
git status --short
git log -5 --oneline
python -c "import manus_l20_retargeting; print(manus_l20_retargeting.__file__)"
```

3. 不要把“单一 25 点输入骨架”和“单一 NLopt 优化问题”混为一谈。当前 `split_thumb_optimizer: true`，确实是两个 optimizer instance；如果改为单一全手，必须做左右手仿真对比和拇指局部解稳定性测试。

4. 不要用旋转参数替代 Cartesian target offset。旋转改变方向，target offset 才是位置偏置；但位置偏置是否能传到某个实际 L20 qpos，还取决于对应 loss 是否启用。

5. 不要删除 `geometry_msgs`、`manus_ros2_msgs`、L20 URDF mimic 或真机 adapter；它们属于输入消息、机械模型或 SDK 边界，不是 analytical optimizer残留。

6. 不要只改 YAML 而不检查对应的解析和 loss 分支。尤其是 `native_25_position_weights`、`long_finger_target_offset_m`、`split_thumb_optimizer` 和 `command_limiter_enabled`。

7. 不要把 `command_limiter_enabled:=false` 当成算法修复。它只绕过真机输出的 command clamp/slew 层，适合诊断限幅造成的慢动作，不改变 target、IK 或 qpos。

8. 修改 native-25 时必须维护以下契约的一致性：

```text
manus_landmarks.py
l20_geometry.py
Retargeter.transform_native_keypoints()
AdaptiveOptimizerAnalytical.solve_native25()
MuJoCo overlay
controller tests
```

9. 修改后至少运行：

```bash
git diff --check
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 "$XR_CONDA_PREFIX/bin/python" -m pytest -q \
  src/manus-l20-controller/test src/manus-l20-retargeting/test
colcon build --symlink-install
```

10. 任何清理动作都必须先确认 `rg` 引用、ROS entry point、安装规则和测试；不要使用 `git reset --hard`、`git checkout --` 或递归删除来处理工作区。

## 19. 最短接手摘要

```text
这是一个 ROS2 MANUS-to-LinkerHand-L20 项目。

workspace:
/home/huangzizhe/work/manus-l20-teleop

active layout:
l20_native_25

25 points:
0 wrist
1..4 thumb CMC/MCP/IP/TIP（实际来自 MANUS MCP/PIP/DIP/TIP）
5..9 index MCP/PIP/IP/DIP/TIP
10..14 middle MCP/PIP/IP/DIP/TIP
15..19 ring MCP/PIP/IP/DIP/TIP
20..24 pinky MCP/PIP/IP/DIP/TIP

active optimizer:
AdaptiveOptimizerAnalytical
use_mimic_joints=true
split_thumb_optimizer=true

因此：一套 25 点输入，但当前内部是 thumb optimizer + long-finger optimizer 两个 NLopt 实例，最后合并 disjoint qpos。

active flow:
MANUS raw_nodes
-> manus_landmarks.py
-> transform_native_keypoints
-> l20_geometry.py
-> solve_native25
-> LPFilter
-> l20_command_mapper.py
-> MuJoCo 或 command_limiter / SDK adapter / CAN

target offset:
拇指 CMC 固定、MCP/IP/TIP target 加 thumb_target_offset_m
四指 MCP/PIP/IP/DIP/TIP target 整条链加 long_finger_target_offset_m

拇指 target 不可达:
不可达 target 不会自动报“无解”；优化器会在 URDF 限位内找近似解。

不要从 temp/external-retargeting-snapshot 或 third_party/external-retargeting-snapshot 加载 active analytical code。
先检查 git status、当前 YAML 和 manus_l20_retargeting.__file__。

```

## 20. 触觉反馈模块

触觉模块只在硬件 launch 设置 `enable_haptics:=true` 时启动，默认不会改变原有
运动控制链：

```text
L20 tactile CAN query (0x20 through 0x23)
  -> manus_l20_tactile_source
  -> /manus_l20_haptics/{side}/force (FingerForce)
  -> manus_l20_haptic_feedback
  -> /manus_glove_1/vibration_cmd (left) or /manus_glove_0/vibration_cmd (right)
  -> manus_data_publisher
  -> MANUS five-finger vibration
```

新增包和职责：

```text
manus_l20_haptics_msgs
  -> FingerForce: 法向力、切向力、切向方向、接近量、valid
manus_l20_haptics
  -> tactile_source_node: 通过 vendor/l20_sdk 读取 L20 触觉查询帧
  -> haptic_feedback_node: 法向力归一化、阈值、attack/release 低通、五指映射
```

触觉查询使用 `hand_joint=L20`，和实际运动 driver 使用同一 L20 SDK 协议。`read_mode=auto`
会根据 SDK 的触觉类型选择矩阵或标量压力协议；矩阵传感器下每根手指的矩阵取最大
有效单元作为接触力。矩阵查询默认 20 Hz、单次请求间隔 5 ms，以降低触觉延迟；若
现场出现 CAN 争用或运动控制抖动，再把 `tactile_rate_hz` 调低。`normal_force` 默认
按 100.0 满幅归一化，触觉映射使用零阈值、接触强度下限 0.10、线性强度、立即上升和
立即释放，具体参数在
`src/manus-l20-haptics/config/` 中调整。

MANUS 发布器的公共 topic 编号固定为右手 `manus_glove_0`、左手
`manus_glove_1`，不依赖手套发现顺序；振动回调使用真实 SDK glove ID 调用
`CoreSdk_VibrateFingersForGlove()`。发布器退出时会发送五指零振动。

触觉单独 smoke test：

```bash
ros2 launch manus_l20_haptics manus_l20_haptics.launch.py \
  hand_side:=left can:=can0 glove_id:=1 mock:=true
ros2 topic echo /manus_l20_haptics/force
ros2 topic echo /manus_glove_1/vibration_cmd
```

完整左手真机启动：

```bash
ros2 launch manus_l20_bringup manus_l20_hybrid_hardware.launch.py \
  side:=left manus_layout:=l20_native_25 enable_l20_hardware:=true \
  enable_haptics:=true l20_can:=can0 debug_thumb_command:=false
```

触觉源和 L20 运动驱动会并行访问同一 SocketCAN 接口。若现场出现查询延迟或
运动控制抖动，先将 `tactile_rate_hz` 降到 5，再分别检查两条 CAN 数据流；不要
把触觉查询塞入 60 Hz 运动控制回调。
