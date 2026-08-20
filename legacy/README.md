# Legacy components

This directory contains the former Wuji/Tianji teleoperation stack that is
not part of the MANUS-to-LinkerHand-L20 runtime.

The files are retained for reference and possible recovery, but they are
outside `src/`, so `colcon build` does not discover them as ROS packages.

The active runtime remains under `src/`:

- `input_devices/manus_input`
- `controller`
- `wuji-retargeting`
- `l20_description`
- `l20_driver`
- `wuji_teleop_bringup`

The former launch files are also retained under `legacy/ros/launch/`. The
active bringup package intentionally installs only:

- `manus_l20_hybrid_mujoco.launch.py`
- `manus_l20_hybrid_hardware.launch.py`
