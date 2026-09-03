# MANUS to LinkerHand L20

This ROS 2 workspace contains one supported hand teleoperation path:

```text
MANUS glove -> MANUS ROS 2 publisher -> native-25 MANUS-L20 retargeting
            -> L20 20-byte command -> MuJoCo or L20 CAN hardware
```

Both hands use the same code. Pass `side:=left` or `side:=right` to select one
hand, or `side:=both` to start both hand paths together. Each side keeps its
own calibration, retargeting YAML, command YAML, URDF and ROS topics.

## Quick Start

```bash
cd /home/huangzizhe/work/manus-l20-teleop
source tools/setup_xr_env.sh
colcon build --symlink-install
source install/setup.bash
```

Left-hand MuJoCo:

```bash
ros2 launch manus_l20_bringup manus_l20_hybrid_mujoco.launch.py \
  side:=left \
  manus_layout:=l20_native_25 \
  thumb_sim_mode:=angles
```

Left-hand hardware:

```bash
ros2 launch manus_l20_bringup manus_l20_hybrid_hardware.launch.py \
  side:=left \
  manus_layout:=l20_native_25 \
  enable_l20_hardware:=true \
  l20_can:=can0 \
  debug_thumb_command:=false
```

For the right hand, change `side:=left` to `side:=right`. Before enabling a
physical hand, run the hardware command with `enable_l20_hardware:=false` and
verify the dry-run output with the hand fixed and the e-stop available.

Both-hand MuJoCo:

```bash
ros2 launch manus_l20_bringup manus_l20_hybrid_mujoco.launch.py \
  side:=both \
  manus_layout:=l20_native_25 \
  thumb_sim_mode:=angles
```

Both-hand hardware:

```bash
ros2 launch manus_l20_bringup manus_l20_hybrid_hardware.launch.py \
  side:=both \
  manus_layout:=l20_native_25 \
  enable_l20_hardware:=true \
  l20_can:=can0 \
  debug_thumb_command:=false
```

Enable the optional L20 tactile to MANUS vibration path on hardware:

```bash
ros2 launch manus_l20_bringup manus_l20_hybrid_hardware.launch.py \
  side:=left \
  manus_layout:=l20_native_25 \
  enable_l20_hardware:=true \
  enable_haptics:=true \
  l20_can:=can0 \
  tactile_rate_hz:=20.0 \
  tactile_read_mode:=auto \
  debug_thumb_command:=false
```

The motion driver and tactile reader both use the L20 protocol. With
`tactile_read_mode:=auto`, the reader selects the matrix protocol reported by
the L20 sensor and reduces each fingertip matrix to its maximum active cell.
The MANUS publisher forwards the mapped five-finger intensities through
`CoreSdk_VibrateFingersForGlove`. Positive contact force is mapped linearly to
vibration intensity, with a default minimum contact intensity of `0.10`; zero
force stops vibration on the next tactile frame. The force scale and minimum
can be adjusted with `haptic_normal_force_full_scale` and
`haptic_contact_min_intensity`.
For a CAN-free smoke test, run `manus_l20_haptics.launch.py` with `mock:=true`.

By default both hardware drivers use `l20_can` (usually `can0`). For separate
interfaces, add `l20_left_can:=can0 l20_right_can:=can1`.

## What Is Used

The two launch commands share:

- `manus_ros2` and `manus_ros2_msgs` for MANUS data;
- `src/manus-l20-controller/manus_l20_controller/manus_landmarks.py` for semantic skeleton parsing;
- the `src/manus-l20-retargeting` package for analytical IK;
- both side-specific L20 retargeting and command YAML files;
- `l20_description` for the L20 URDF and meshes;
- `manus_l20_bringup` for the two active launch files;
- the `xr` runtime configured by `tools/setup_xr_env.sh`.

Hardware additionally uses the local `l20_driver`, `vendor/l20_sdk`,
`l20_sdk_command_adapter.py`, and `l20_sdk_layout.py`. MuJoCo does not use CAN,
the hardware driver, or the SDK adapter.

Hardware haptics additionally uses `manus_l20_haptics_msgs` and
`manus_l20_haptics`; it is disabled unless `enable_haptics:=true` is passed.

MANUS `.mcal` files are loaded by both launches. Generate them with the
optional calibration tool:

```bash
source tools/setup_xr_env.sh
./tools/run_calibration_ui.sh
```

Close the calibration UI before starting either motion launch.

## Native-25 Contract

`manus_layout:=l20_native_25` is the only supported layout. The thumb keeps a
fixed 21-point companion for its calibrated thumb objective:

```text
thumb: MANUS MCP/PIP/DIP/TIP -> L20 CMC/MCP/IP/TIP
long fingers: MCP/PIP/DIP/TIP
```

The four long fingers use the complete native skeleton:

```text
MANUS MCP/PIP/IP/DIP/TIP -> L20 metacarpals/proximal/middle/distal/tip
```

The L20 distal links remain URDF mimic observations and do not create extra
independent command joints. Invalid or incomplete MANUS frames are dropped.

## Source Map

```text
src/input_devices/manus_input/manus_ros2/   MANUS SDK publisher
src/manus-l20-controller/                   parser, IK boundary, L20 commands
src/manus-l20-retargeting/                   MANUS-L20 analytical optimizer
src/l20_description/                        L20 URDF and meshes
src/l20_driver/                             CAN/SDK driver (local package)
src/manus_l20_bringup/                    two launch files
tools/                                      environment and MANUS calibration UI
```

The old alternate glove, hand, PICO, SteamVR, Tianji, camera and Docker
teleoperation paths are outside this workspace's supported L20 runtime and are
not required by the commands above.
