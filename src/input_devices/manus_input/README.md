# MANUS Input

This package supplies the MANUS ROS 2 publisher used by both active L20 launch
files. It is the only input device retained in this workspace.

## Runtime Files

```text
manus_ros2/ManusSDK/                 vendor SDK headers and libraries
manus_ros2/src/                      manus_data_publisher
manus_ros2_msgs/msg/                 ManusGlove and ManusRawNode messages
config/udev/99-manus-libusb.rules    USB permission rule
manus_ros2/calibration/              per-side .mcal files
```

The publisher emits `/manus_glove_0` and `/manus_glove_1`. The L20 controller
subscribes to both and selects the hand from `ManusGlove.side`; topic numbering
does not determine left/right assignment.

## Prerequisites

The MANUS SDK libraries must be real ELF shared objects. If they are Git LFS
objects, install Git LFS and fetch the binaries before building. Install the
USB rule once, then reconnect the MANUS dongle:

```bash
sudo cp src/input_devices/manus_input/config/udev/99-manus-libusb.rules \
  /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
```

The publisher also needs MANUS Core and connected gloves.

## Calibration

Use the workspace calibration UI:

```bash
cd /home/huangzizhe/work/wuji-l20-retarget
source tools/setup_xr_env.sh
colcon build --packages-select manus_ros2_msgs manus_ros2 --symlink-install
source install/setup.bash
./tools/run_calibration_ui.sh
```

The default output directory is
`src/input_devices/manus_input/manus_ros2/calibration/`, with
`Calibration_left.mcal` and `Calibration_right.mcal` generated for the active
operator. The two motion launch files load those paths automatically. Set
`MANUS_CALIBRATION_DIR` or the per-side calibration environment variables to
use another directory.

The checked-in `LeftMetaglovePro.mcal` and `RightMetaglovePro.mcal` files are
vendor/reference calibration assets. Operator-generated files are ignored by
Git.

## Data Contract

The L20 controller reads `raw_nodes` by `chain_type` and `joint_type`, not by
raw node IDs. It rejects incomplete, duplicate, non-finite and degenerate
frames before passing them to native-25 retargeting. See
`MANUS_L20_WORKFLOW.md` for the exact 21-point and 25-point contracts.
