# MANUS L20 Workflow

This guide is the operator workflow for the left MANUS glove and left L20.
The control path is:

```text
MANUS -> Wuji thumb IK + four-finger Ergonomics -> L20 bytes -> MuJoCo or CAN L20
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
source /opt/ros/humble/setup.bash
source /home/huangzizhe/ManusSDK_v3.1.1/ROS2/install/setup.bash

colcon build \
  --packages-select wuji_retargeting manus_ros2_msgs manus_ros2 controller wuji_teleop_bringup \
  --symlink-install \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

The Wuji optimizer is built from `src/wuji-retargeting`. After sourcing the
workspace, verify that Python is using the installed package rather than the
old external checkout:

```bash
python3 -c 'import wuji_retargeting; print(wuji_retargeting.__file__)'
```

The printed path must contain `wuji-l20-retarget/install/`.

The four Ergonomics calibration tables used at runtime are versioned under
`src/controller/config/ergonomics`; the MuJoCo and hardware launches no longer
read them from the local MANUS reference project. The Qt calibration tool is a
separately licensed local dependency. If it is not copied into
`Manus_L20_retarget-pick/`, set `MANUS_L20_CALIBRATION_UI_ROOT` to its existing
licensed location before running `tools/run_calibration_ui.sh`.

## MANUS Qt Calibration

Make sure MANUS Core is running and the glove is powered, connected, and
paired. Stop any previous simulation or L20 launch first.

```bash
cd '/home/huangzizhe/work/wuji-l20-retarget'
source /opt/ros/humble/setup.bash
source /home/huangzizhe/ManusSDK_v3.1.1/ROS2/install/setup.bash
source install/setup.bash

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

Use the comparison mode before sending commands to the physical hand:

```bash
cd '/home/huangzizhe/work/wuji-l20-retarget'
source /opt/ros/humble/setup.bash
source /home/huangzizhe/ManusSDK_v3.1.1/ROS2/install/setup.bash
source install/setup.bash

ros2 launch wuji_teleop_bringup manus_l20_hybrid_mujoco.launch.py \
  thumb_sim_mode:=compare
```

In `compare` mode, the white MuJoCo hand is the continuous Wuji-thumb path
with four-finger Ergonomics. The magenta FK skeleton is the same command after
conversion to L20 bytes and inverse conversion to joint angles. Large
separation identifies byte-range clipping or byte mapping differences.

Other modes:

```bash
# Original continuous Wuji-thumb view.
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
source /opt/ros/humble/setup.bash
source /home/huangzizhe/ManusSDK_v3.1.1/ROS2/install/setup.bash
source install/setup.bash

ros2 launch wuji_teleop_bringup manus_l20_hybrid_hardware.launch.py \
  enable_l20_hardware:=true \
  l20_can:=can0 \
  debug_thumb_command:=false
```

This launch uses Wuji IK for the thumb and Ergonomics targets for the four
fingers. Its controller launch explicitly disables the command rate limiter.
For qpos and byte diagnostics, change only the final launch argument:

```bash
debug_thumb_command:=true
```

Stop the hardware launch with `Ctrl+C`. Do not use `Ctrl+Z`, because it leaves
the process suspended instead of shutting down the SDK and CAN driver.
