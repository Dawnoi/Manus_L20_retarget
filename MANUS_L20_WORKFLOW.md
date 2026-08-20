# MANUS L20 Workflow

This guide is the operator workflow for the left MANUS glove and left L20.
The control path is:

```text
MANUS -> Wuji all-finger IK -> L20 bytes -> MuJoCo or CAN L20
```

The Qt glove calibration file is loaded automatically by every launch in this
guide. Its default location is:

```text
src/input_devices/manus_input/manus_ros2/calibration/Calibration_left.mcal
```

Do not run the Qt calibration UI, MuJoCo simulation, and hardware launch at
the same time. Each one connects to the MANUS SDK. Stop a running workflow
with `Ctrl+C` before starting the next one.

## One-Time Build

Run this after pulling code or changing controller/launch files:

```bash
cd '/home/huangzizhe/work/wuji-l20-retarget'
env PATH=/usr/bin:/bin:/usr/sbin:/sbin bash -c '
  source /opt/ros/humble/setup.bash
  colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
'
```

The Wuji optimizer is built from `src/wuji-retargeting`. After sourcing the
workspace, verify that Python is using the installed package rather than the
old external checkout:

```bash
source tools/setup_xr_env.sh
python -c 'import wuji_retargeting; print(wuji_retargeting.__file__)'
```

The printed path must contain `wuji-l20-retarget/install/`.

The launch files solve all five fingers with Wuji IK. The Qt MANUS glove
calibration tool is included in this workspace at
`tools/manus_calibration_ui.py`; its bridge and SDK publisher are also built
from the current workspace. It only produces MANUS `.mcal` files and does not
generate YAML files.

## MANUS Qt Calibration

Make sure MANUS Core is running and the glove is powered, connected, and
paired. Stop any previous simulation or L20 launch first.

```bash
cd '/home/huangzizhe/work/wuji-l20-retarget'
source tools/setup_xr_env.sh

# Build the MANUS publisher explicitly when its C++ sources changed.
colcon build --packages-select manus_ros2_msgs manus_ros2 --symlink-install
source install/setup.bash

./tools/run_calibration_ui.sh
```

The calibration launcher does not build implicitly. For a one-off automatic
build, set `MANUS_CALIBRATION_AUTO_BUILD=1`. During calibration it does not
load an existing `.mcal` by default; use
`MANUS_CALIBRATION_LOAD_EXISTING=true` only when that is intentional.

No `MANUS_SDK_LIBRARY` setting is needed for the checked-out workspace. Only
set it to override the automatic SDK selection:

```bash
MANUS_SDK_LIBRARY=/absolute/path/to/libManusSDK_Integrated.so \
  ./tools/run_calibration_ui.sh
```

In the Qt window, select the left glove, start calibration, complete each
MANUS prompt, and finish the workflow. The tool writes
`Calibration_left.mcal` to the default location above. It does not send L20
motion commands. Close the Qt window before launching simulation or hardware.

To store calibration files elsewhere, set the same environment variable for
both calibration and launch:

```bash
export MANUS_CALIBRATION_DIR=/absolute/path/to/manus-calibration
./tools/run_calibration_ui.sh
```

Every launch below then loads
`$MANUS_CALIBRATION_DIR/Calibration_left.mcal`. `MANUS_LEFT_CALIBRATION` can
override the left-hand file directly when needed.

## MuJoCo Simulation

启动当前验证过的左手 MuJoCo 全指 Wuji IK 模式：

```bash
cd /home/huangzizhe/work/wuji-l20-retarget
source tools/setup_xr_env.sh

ros2 launch wuji_teleop_bringup manus_l20_hybrid_mujoco.launch.py \
  manus_layout:=l20_native_25 \
  thumb_sim_mode:=angles
```

启动前确保已停止其他 MANUS、标定界面或 MuJoCo 进程。

Use the comparison mode before sending commands to the physical hand:

```bash
cd '/home/huangzizhe/work/wuji-l20-retarget'
source tools/setup_xr_env.sh

ros2 launch wuji_teleop_bringup manus_l20_hybrid_mujoco.launch.py \
  thumb_sim_mode:=compare
```

The native-25 layout keeps the calibrated thumb solver unchanged and sends all
four long fingers through the strict joint-separated IK contract:

```text
MANUS MCP -> PIP -> L20 mcp_pitch/mcp_roll
MANUS PIP -> IP  -> L20 pip
MANUS IP  -> DIP -> L20 mimicked distal
MANUS DIP -> TIP -> L20 tip direction
```

To compare the native MANUS points against L20
metacarpals/proximal/middle/distal/tip:

```bash
ros2 launch wuji_teleop_bringup manus_l20_hybrid_mujoco.launch.py \
  manus_layout:=l20_native_25
```

In `compare` mode, the white MuJoCo hand is the continuous all-finger Wuji IK
path. The magenta FK skeleton is the same command after conversion to L20
bytes and inverse conversion to joint angles. Large separation identifies
byte-range clipping or byte mapping differences.

Other modes:

```bash
# Continuous all-finger Wuji view.
ros2 launch wuji_teleop_bringup manus_l20_hybrid_mujoco.launch.py \
  thumb_sim_mode:=angles

# Only the L20-byte-reconstructed pose.
ros2 launch wuji_teleop_bringup manus_l20_hybrid_mujoco.launch.py \
  thumb_sim_mode:=l20_bytes
```

MuJoCo sends no CAN command. Stop it with `Ctrl+C` before starting the real
hand.

## Real L20 Hardware

Keep the hand clear of people and objects before enabling hardware. First
check the CAN interface:

```bash
ip -details link show can0
```

The installed L20 SDK and the current `can0` configuration use bitrate
`1000000`. If `can0` is down, bring it up:

```bash
sudo /usr/sbin/ip link set can0 up type can bitrate 1000000
```

If the interface is already up with a different bitrate, stop every L20
program first, then configure the interface to the hand's documented bitrate.

Start the real hand only after the MuJoCo result is acceptable:

```bash
cd '/home/huangzizhe/work/wuji-l20-retarget'
source tools/setup_xr_env.sh

ros2 launch wuji_teleop_bringup manus_l20_hybrid_hardware.launch.py \
  enable_l20_hardware:=true \
  l20_can:=can0 \
  debug_thumb_command:=false
```

This launch uses Wuji IK for all five fingers. Its controller launch explicitly
disables the command rate limiter.
For qpos and byte diagnostics, change only the final launch argument:

```bash
debug_thumb_command:=true
```

Stop the hardware launch with `Ctrl+C`. Do not use `Ctrl+Z`, because it leaves
the process suspended instead of shutting down the SDK and CAN driver.
