# MANUS 到 L20 的重定向

当前工作区只保留两条运行链路：MANUS 到 L20 的 MuJoCo 仿真，以及 MANUS 到
真实 L20 的 CAN 控制。通过 `side:=left`、`side:=right` 选择单手，或用
`side:=both` 同时启动双手，布局固定为 `l20_native_25`。

```text
MANUS raw_nodes
  -> manus_landmarks.py
  -> 21 点拇指 companion + native-25 四指 skeleton
  -> MANUS-L20 analytical retargeter / AdaptiveOptimizerAnalytical
  -> L20 qpos
  -> 20-byte control command
  -> SDK adapter / CAN driver
```

## 启动

```bash
cd /home/huangzizhe/work/manus-l20-teleop
source tools/setup_xr_env.sh
colcon build --symlink-install
source install/setup.bash
```

左手仿真：

```bash
ros2 launch manus_l20_bringup manus_l20_hybrid_mujoco.launch.py \
  side:=left \
  manus_layout:=l20_native_25 \
  thumb_sim_mode:=angles
```

右手仿真只需改为 `side:=right`。硬件启动：

```bash
ros2 launch manus_l20_bringup manus_l20_hybrid_hardware.launch.py \
  side:=left \
  manus_layout:=l20_native_25 \
  enable_l20_hardware:=true \
  l20_can:=can0 \
  debug_thumb_command:=false
```

右手同理改为 `side:=right`。硬件测试应先使用
`enable_l20_hardware:=false` 做 dry-run。

双手仿真和真机都使用同一个 launch 文件同时启动左右手节点。双手仿真：

```bash
ros2 launch manus_l20_bringup manus_l20_hybrid_mujoco.launch.py \
  side:=both \
  manus_layout:=l20_native_25 \
  thumb_sim_mode:=angles
```

双手真机：

```bash
ros2 launch manus_l20_bringup manus_l20_hybrid_hardware.launch.py \
  side:=both \
  manus_layout:=l20_native_25 \
  enable_l20_hardware:=true \
  l20_can:=can0 \
  debug_thumb_command:=false
```

双手真机默认共用 `l20_can`（通常为 `can0`）。如果左右手使用不同 CAN
接口，可额外设置 `l20_left_can:=can0 l20_right_can:=can1`。

## 依赖筛选

两条命令共同使用：

- `manus_ros2` 和 `manus_ros2_msgs`：读取 MANUS raw skeleton；
- `manus_l20_controller/manus_landmarks.py`：按语义字段生成固定骨架；
- `manus-l20-retargeting`：native-25 analytical IK；
- 左右手 retarget YAML、L20 command YAML 和 L20 URDF；
- `manus_l20_bringup`：只包含两个当前 launch 文件；
- `tools/setup_xr_env.sh`：ROS Humble、Python 3.10 `xr` 环境以及 MuJoCo、
  Pinocchio、NLopt 等运行库。

只有硬件命令额外使用：

- `l20_driver` 和 `vendor/l20_sdk`：CAN/SDK 发送；
- `l20_sdk_command_adapter.py` 和 `l20_sdk_layout.py`：control-layout 到
  SDK-layout 的拇指 roll/yaw 槽位转换。

仿真不启动 CAN driver，也不需要 SDK adapter。

MANUS `.mcal` 标定文件由 launch 自动加载。标定 UI 和
`tools/manus_calibration_ui.py` 只用于生成这些文件，不参与运行时 IK。

## 骨架约定

21 点 companion 只服务已标定的拇指求解：

```text
拇指: MANUS MCP/PIP/DIP/TIP -> L20 CMC/MCP/IP/TIP
四指: MCP/PIP/DIP/TIP
```

native-25 skeleton 服务四根长手指：

```text
MANUS MCP -> L20 metacarpals
MANUS PIP -> L20 proximal
MANUS IP  -> L20 middle
MANUS DIP -> L20 distal
MANUS TIP -> L20 tip
```

L20 的 distal 是 URDF mimic 关节的观测点，不会增加独立 command byte。缺失、
重复、非有限或退化的 MANUS frame 会被丢弃。palm frame 固定使用 wrist、index
MCP、middle MCP，不随旧的输入槽位变化。

## 安全边界

`l20_command_left.yaml` 和 `l20_command_right.yaml` 中的 slot 范围、safe pose
及 `max_delta_per_cycle` 会由物理控制器启用。MANUS watchdog 或软件急停时，
控制器向配置的 safe command 逐步靠近。不要通过旧的 limiter 开关绕过这一层。
