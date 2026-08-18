# MANUS To L20 With Wuji Retargeting

This integration keeps Wuji's complete `Retargeter` and
`AdaptiveOptimizerAnalytical` path.  Only the two hardware boundaries are
replaced:

```text
MANUS raw_nodes -> semantic 21-point MediaPipe skeleton -> Wuji optimizer -> L20 SDK uint8[20]
```

The controller executable is `manus_l20_wuji_controller`.  It receives the
same `ManusGlove` topics as the existing Wuji-hand controller, but it does not
use `wujihand_output` and does not run another IK implementation.

## Preconditions

Use the official L20 URDF that matches the physical left/right hand.  The URDF
must contain its `mimic` declarations.  Pinocchio parses them with
`use_mimic_joints: true`, so L20's five distal joints share their physical
source qpos slots rather than being optimized independently.

Set the URDF paths in the shell that starts ROS:

```bash
export L20_LEFT_URDF=/absolute/path/linkerhand_L20v10.1_left_wuji_compatible.urdf
export L20_RIGHT_URDF=/absolute/path/linkerhand_L20v10.1_right.urdf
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
source /opt/ros/humble/setup.bash
source install/setup.bash
export PIN_CMEEL_PREFIX=/home/huangzizhe/.conda/envs/dex-retargeting/lib/python3.10/site-packages/cmeel.prefix
export CONDA_RETARGET_SITE=/home/huangzizhe/.conda/envs/dex-retargeting/lib/python3.10/site-packages
export PYTHONNOUSERSITE=1
export PYTHONPATH="$PIN_CMEEL_PREFIX/lib/python3.10/site-packages:$CONDA_RETARGET_SITE:${PYTHONPATH:-}"
export LD_LIBRARY_PATH="$PIN_CMEEL_PREFIX/lib:$LD_LIBRARY_PATH"
```

The workspace now installs its own `wuji_retargeting` package.  No external
Wuji source checkout is required.  `WUJI_RETARGETING_PYTHONPATH` remains an
optional launch override for testing a separate checkout.

Do not globally remove ROS `LD_LIBRARY_PATH` when launching ROS nodes.  That is
useful only for isolated Pinocchio diagnostics; for the live node, prepend the
Conda `cmeel` library directory as shown above.

The right hand starts by default:

```bash
ros2 launch wuji_teleop_bringup manus_l20_wuji.launch.py
```

The right controller publishes `std_msgs/UInt8MultiArray` to `/l20/command`.
It also publishes the exact flattened `(21, 3)` float32 array passed into the
Wuji `Retargeter` on `/manus/right/mediapipe_landmarks` (left uses the matching
left topic).  Record both raw and converted streams before connecting CAN:

```bash
ros2 bag record -o manus_l20_contract \
  /manus_glove_0 /manus_glove_1 \
  /manus/right/mediapipe_landmarks /l20/command
```

The controller logs the first-frame palm width in meters and warns if it is
outside a broad human-hand range.  Replay this bag and check the converted
topic against the 21-point order below before enabling the L20 driver.

For a left controller as well, choose a separate driver topic:

```bash
ros2 launch wuji_teleop_bringup manus_l20_wuji.launch.py left_enabled:=true left_command_topic:=/l20/left/command
```

Start the LinkerHand CAN/SDK driver separately and configure its command topic
to match.  Its `safe_command` parameter must exactly match the checked and
calibrated `safe_command` in the corresponding L20 YAML.  The companion
`l20_driver` in the MANUS workspace now uses this parameter on `/l20/estop`
instead of assuming all-zero bytes are safe.  Do the first run with the L20
secured, low driver speed/torque, and hardware e-stop available.

## MANUS Contract

`controller/manus_landmarks.py` constructs this exact order in meters:

```text
0 wrist
1..4 thumb: MCP, PIP, DIP/IP, TIP
5..8 index: MCP, PIP, DIP/IP, TIP
9..12 middle: MCP, PIP, DIP/IP, TIP
13..16 ring: MCP, PIP, DIP/IP, TIP
17..20 pinky: MCP, PIP, DIP/IP, TIP
```

It reads MANUS `chain_type` and `joint_type`, not `node_id`.  For default
`distal_mode=dip`, every finger must contain `MCP/PIP/DIP/TIP`; incomplete,
duplicate, non-finite, or degenerate frames are dropped.  This same conversion
now also replaces the old fixed-id mapping in `wujihand_controller`.

The default coordinate transform is `manus_legacy_wuji`, equivalent to the old
`[x, -y, z]` branch.  Record a MANUS bag of open hand, fist, thumb-index pinch,
and four-finger spread before tuning.  First verify the 21-point order and
left/right orientation from the bag; then adjust only
`retarget.mediapipe_rotation` and `segment_scaling` in the L20 retarget YAML.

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
