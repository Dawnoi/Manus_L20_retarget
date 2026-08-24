# MANUS L20 Workflow

This workspace is scoped to the MANUS-to-LinkerHand L20 hand path. The same
launch files support `side:=left` and `side:=right`.

```text
MANUS SDK -> manus_ros2 -> ManusGlove/raw_nodes
          -> 21-point thumb companion + native-25 long fingers
          -> Wuji Retargeter / AdaptiveOptimizerAnalytical
          -> canonical L20 uint8[20]
          -> MuJoCo or SDK adapter -> L20 CAN
```

## Build

```bash
cd /home/huangzizhe/work/wuji-l20-retarget
source tools/setup_xr_env.sh
colcon build --symlink-install
source install/setup.bash
```

`tools/setup_xr_env.sh` activates the `xr` Conda environment, sources ROS
Humble, and provides NumPy, SciPy, MuJoCo, NLopt, Pinocchio and PyYAML. The
workspace itself provides `wuji_retargeting`; no external Wuji checkout is
required.

## Required Runtime Pieces

Both launch files start `manus_ros2/manus_data_publisher`, so both simulation
and hardware require MANUS SDK libraries, the MANUS message packages, and a
left/right `.mcal` calibration file. The launch selects the calibration file
from `MANUS_CALIBRATION_DIR`, or from `MANUS_LEFT_CALIBRATION` and
`MANUS_RIGHT_CALIBRATION`.

The shared software path requires:

```text
src/controller
src/wuji-retargeting
src/input_devices/manus_input/manus_ros2
src/input_devices/manus_input/manus_ros2_msgs
src/l20_description
src/wuji_teleop_bringup
```

The hardware path additionally requires the local `l20_driver` package and
`vendor/l20_sdk`. It also starts `l20_sdk_command_adapter` to convert the
canonical control layout to the installed SDK layout.

The MuJoCo path requires the side-specific L20 URDF and meshes, but does not
require CAN, `l20_driver`, or the SDK adapter.

## MuJoCo

Left hand:

```bash
ros2 launch wuji_teleop_bringup manus_l20_hybrid_mujoco.launch.py \
  side:=left \
  manus_layout:=l20_native_25 \
  thumb_sim_mode:=angles
```

Right hand:

```bash
ros2 launch wuji_teleop_bringup manus_l20_hybrid_mujoco.launch.py \
  side:=right \
  manus_layout:=l20_native_25 \
  thumb_sim_mode:=angles
```

`l20_native_25` is the only accepted layout. `angles` is the only accepted
MuJoCo thumb mode: the thumb keeps its calibrated continuous qpos while the
four long fingers use the L20 command mapping. MuJoCo never sends CAN.

Useful non-motion diagnostics are `filter_alpha`, `frame`, and the published
`/manus/{side}/mediapipe_landmarks` and `/l20/{side}/sim_joint_states` topics.
They are not additional control paths.

## Hardware

Start with dry-run mode (`enable_l20_hardware:=false`) and verify the hand is
fixed, the MANUS skeleton is valid, and the software e-stop is available.

Left hand:

```bash
ros2 launch wuji_teleop_bringup manus_l20_hybrid_hardware.launch.py \
  side:=left \
  manus_layout:=l20_native_25 \
  enable_l20_hardware:=true \
  l20_can:=can0 \
  debug_thumb_command:=false
```

Right hand: use the same command with `side:=right`.

The dry-run command is identical except for
`enable_l20_hardware:=false`. The CAN interface must be configured for the
hand's documented bitrate before enabling hardware. `debug_thumb_command` is
only a rate-limited log switch and is not required for motion.

The controller's command safety limiter remains enabled. It applies the
per-slot bounds and `max_delta_per_cycle` from `l20_command_left.yaml` or
`l20_command_right.yaml`, and moves toward `safe_command` after a MANUS
watchdog timeout or software e-stop.

## Native-25 Contract

The MANUS converter reads `chain_type` and `joint_type`, never raw node IDs.
The fixed 21-point companion is retained for the calibrated thumb optimizer:

```text
0       wrist
1..4    thumb: MANUS MCP/PIP/DIP/TIP -> Wuji CMC/MCP/IP/TIP
5..8    index: MCP/PIP/DIP/TIP
9..12   middle: MCP/PIP/DIP/TIP
13..16  ring: MCP/PIP/DIP/TIP
17..20  pinky: MCP/PIP/DIP/TIP
```

The native 25-point skeleton is used for the four long-finger objective:

```text
0       wrist
1..4    thumb: MCP/PIP/DIP/TIP
5..9    index: MCP/PIP/IP/DIP/TIP
10..14  middle: MCP/PIP/IP/DIP/TIP
15..19  ring: MCP/PIP/IP/DIP/TIP
20..24  pinky: MCP/PIP/IP/DIP/TIP
```

MANUS MCP/PIP/IP/DIP/TIP therefore targets the L20 metacarpals/proximal/
middle/distal/tip links. L20 distal links remain mechanically coupled by the
URDF mimic declarations; native-25 does not create extra hardware joints.

Incomplete, duplicate, non-finite, or degenerate frames are dropped before
retargeting. The palm frame always uses wrist, index MCP, and middle MCP.

## MANUS Calibration

Calibration is a prerequisite, but the calibration UI is not part of either
motion launch. To generate the per-side `.mcal` files:

```bash
source tools/setup_xr_env.sh
./tools/run_calibration_ui.sh
```

Close the calibration UI before starting MuJoCo or hardware. The UI only
creates MANUS calibration files; it does not create L20 command YAML or
thumb-zero calibration data.

## Deliberately Removed From This Path

The active runtime no longer contains selectable legacy layouts, distal-mode
switches, thumb-zero calibration, MuJoCo byte/compare modes, Tianji static
transforms, or a second Wuji Hand controller path. The retained SDK adapter,
command mapper, rate limiter, L20 driver, both hands' URDF/configuration, and
MANUS calibration code are all consumed by the two launch commands above.
