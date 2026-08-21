# MANUS 到 L20 的 Wuji 重定向

This integration keeps Wuji's complete `Retargeter` and
`AdaptiveOptimizerAnalytical` path.  Only the two hardware boundaries are
replaced:

```text
MANUS raw_nodes -> semantic 21-point MediaPipe skeleton -> Wuji optimizer -> L20 SDK uint8[20]
```

当前控制器入口是 `manus_l20_hybrid_controller`。它接收 MANUS 的
`ManusGlove` 话题，不依赖旧的 `wujihand_output`，也不再运行另一套 IK。

## Preconditions

The workspace includes local L20 URDFs for both hands. The URDF must contain
its `mimic` declarations. Pinocchio parses them with
`use_mimic_joints: true`, so L20's five distal joints share their physical
source qpos slots rather than being optimized independently.

MuJoCo 和真机 launch 都会根据 `side:=left/right` 自动选择对应文件。只有在测试
其他 URDF 时才需要覆盖路径：

```bash
export L20_LEFT_URDF=/absolute/path/to/other-left.urdf
export L20_RIGHT_URDF=/absolute/path/to/other-right.urdf
```

### Host Build And Runtime Environment

ROS Humble's interface generator does not build this workspace reliably from
the current path containing Chinese characters.  Put a real copy of the ROS
workspace under an ASCII-only path such as `~/work/wuji-hand-teleop-main`; do
not rely on a symlink, since CMake may resolve it back to the original path.
Build it with the ROS system Python, not Miniconda's Python 3.13:

```bash
env PATH=/usr/bin:/bin:/usr/sbin:/sbin bash -c '
  source /opt/ros/humble/setup.bash
  colcon build --symlink-install
'
```

On this host, the controller also needs the Conda Pinocchio package.  ROS ships
an older Pinocchio ABI, so put the Conda `cmeel` libraries ahead of ROS before
launching.  The following combination has been verified with ROS Humble,
NumPy 2.2.6, and `pin 4.0.0`:

```bash
source tools/setup_xr_env.sh
```

The workspace now installs its own `wuji_retargeting` package.  No external
Wuji source checkout is required.  `WUJI_RETARGETING_PYTHONPATH` remains an
optional launch override for testing a separate checkout.

Do not globally remove ROS `LD_LIBRARY_PATH` when launching ROS nodes.  That is
useful only for isolated Pinocchio diagnostics; for the live node, prepend the
Conda `cmeel` library directory as shown above.

## 当前启动入口

所有命令都先执行：

```bash
cd /home/huangzizhe/work/wuji-l20-retarget
source tools/setup_xr_env.sh
source install/setup.bash
```

左手 MuJoCo：

```bash
ros2 launch wuji_teleop_bringup manus_l20_hybrid_mujoco.launch.py \
  side:=left \
  manus_layout:=l20_native_25 \
  thumb_sim_mode:=angles
```

右手 MuJoCo：

```bash
ros2 launch wuji_teleop_bringup manus_l20_hybrid_mujoco.launch.py \
  side:=right \
  manus_layout:=l20_native_25 \
  thumb_sim_mode:=angles
```

左手真机 dry-run（不发送 CAN）：

```bash
ros2 launch wuji_teleop_bringup manus_l20_hybrid_hardware.launch.py \
  side:=left \
  manus_layout:=l20_native_25 \
  enable_l20_hardware:=false \
  l20_can:=can0
```

右手真机 dry-run（不发送 CAN）：

```bash
ros2 launch wuji_teleop_bringup manus_l20_hybrid_hardware.launch.py \
  side:=right \
  manus_layout:=l20_native_25 \
  enable_l20_hardware:=false \
  l20_can:=can0
```

左手真机正式启动（发送 CAN）：

```bash
ros2 launch wuji_teleop_bringup manus_l20_hybrid_hardware.launch.py \
  side:=left \
  manus_layout:=l20_native_25 \
  enable_l20_hardware:=true \
  l20_can:=can0
```

右手真机正式启动（发送 CAN）：

```bash
ros2 launch wuji_teleop_bringup manus_l20_hybrid_hardware.launch.py \
  side:=right \
  manus_layout:=l20_native_25 \
  enable_l20_hardware:=true \
  l20_can:=can0
```

确认对应的 dry-run 正常、L20 已固定且急停可用后，才使用正式启动命令。
`side` 会同时选择对应的 MANUS 标定文件、IK YAML、20 字节 YAML、URDF 和
`/l20/{side}/...` 话题。真机启动前请确认 CAN 已配置为 `1000000` bitrate。

控制器也会发布传入 Wuji `Retargeter` 的 `(21, 3)` float32 数组。接入 CAN 前可
记录原始和转换后的数据：

```bash
ros2 bag record -o manus_l20_contract \
  /manus_glove_0 /manus_glove_1 \
  /manus/right/mediapipe_landmarks /l20/command
```

The controller logs the first-frame palm width in meters and warns if it is
outside a broad human-hand range.  Replay this bag and check the converted
topic against the 21-point order below before enabling the L20 driver.

真机 launch 已内置控制器、SDK 字节适配器和 `l20_driver`，不需要再启动其他旧的
双手控制入口或额外的左右手开关参数。
首次真机测试应使用低速度、低力矩，并固定 L20 后再将硬件开关设为 `true`。

## MANUS Contract

`controller/manus_landmarks.py` constructs this exact order in meters.  The
L20 launch files default to `manus_layout=l20_root_mcp`:

```text
0 wrist
1..4 thumb: MCP, PIP, DIP/IP, TIP
5..8 index: virtual root, MANUS MCP, MANUS PIP, MANUS TIP
9..12 middle: virtual root, MANUS MCP, MANUS PIP, MANUS TIP
13..16 ring: virtual root, MANUS MCP, MANUS PIP, MANUS TIP
17..20 pinky: virtual root, MANUS MCP, MANUS PIP, MANUS TIP
```

The virtual root is placed halfway between the MANUS wrist root and each
finger's MCP.  Thus `landmarks[6/10/14/18]` are the real MANUS MCP points, and
the `MCP -> PIP` vector is available without forcing either point to coincide
with an L20 link.  The standard `landmark`/`metaglove_pro` layouts remain
available for non-L20 consumers.  The converter reads MANUS `chain_type` and
`joint_type`, not `node_id`; incomplete, duplicate, non-finite, or degenerate
frames are dropped.  This same conversion now also replaces the old fixed-id
mapping in `wujihand_controller`.

The default coordinate transform is `manus_legacy_wuji`, equivalent to the old
`[x, -y, z]` branch.  Record a MANUS bag of open hand, fist, thumb-index pinch,
and four-finger spread before tuning.  First verify the 21-point order and
left/right orientation from the bag; then adjust only
`retarget.mediapipe_rotation` and `segment_scaling` in the L20 retarget YAML.

### Native 25-Point L20 Layout

`manus_layout:=l20_native_25` keeps the existing calibrated thumb path, but
uses a distinct five-point, segment-direction target for every long finger:

```text
MANUS MCP -> L20 metacarpals
MANUS PIP -> L20 proximal
MANUS IP  -> L20 middle
MANUS DIP -> L20 distal (URDF mimic observation)
MANUS TIP -> L20 tip
```

The cyan target uses the corresponding L20 URDF segment lengths. Its direction
objective gives MCP->PIP priority for `mcp_pitch/mcp_roll`, PIP->IP priority
for `pip`, and uses IP->DIP plus DIP->TIP as mimic/terminal-direction terms.
The yellow overlay is the transformed native MANUS 25-point skeleton, and the
white overlay is L20 FK in that same 25-point topology. The distal point
remains coupled to PIP by the L20 URDF; it is constrained by IK but does not
introduce an additional command joint.

先在 MuJoCo 中运行，让四根长手指都使用 IK。通过 `side:=left` 或
`side:=right` 选择手，启动文件会自动选择对应的 MANUS 话题、IK YAML、
20 字节 YAML 和本地 L20 URDF。默认值为左手。

左手：

```bash
ros2 launch wuji_teleop_bringup manus_l20_hybrid_mujoco.launch.py \
  side:=left \
  manus_layout:=l20_native_25
```

右手：

```bash
ros2 launch wuji_teleop_bringup manus_l20_hybrid_mujoco.launch.py \
  side:=right \
  manus_layout:=l20_native_25
```

## L20 Calibration

`l20_command_left.yaml` and `l20_command_right.yaml` define all 20 SDK slots
as named URDF joint sources.  Slots 15..19 use the official URDF mimic ratios:
thumb `1.0142 * thumb_mcp`; other fingers `0.7879 * finger_pip`.

The checked-in safety limits are deliberately conservative: root and distal
slots use the recorded open/fist envelope while roll, abduction, yaw, and
reserved slots stay at known neutral commands.  They are not a universal
calibration for every L20 revision.  Before widening a slot, record its:

1. byte direction and no-load minimum/maximum;
2. neutral/open byte for this exact hand side;
3. corresponding URDF joint range and any mechanical stop;
4. safe command to use on MANUS loss and software e-stop.

Put those values in the matching `slots`, `safe_command`, and `safety` blocks.
The controller limits each command step and moves toward `safe_command` after
300 ms without a valid MANUS skeleton.  This is a software boundary only; the
LinkerHand driver's physical e-stop policy must be independently verified.
