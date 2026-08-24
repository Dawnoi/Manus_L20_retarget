# wuji_retargeting

This ROS 2 package vendors the Wuji retargeting library used by the MANUS L20
controller. The importable source is kept under `wuji_retargeting/` and is
installed by `colcon`; it is no longer loaded from a separate checkout under
`/home/huangzizhe/下载/11/`.

The L20 configuration enables Wuji's analytical optimizer for all five fingers
with `retarget.wuji_ik_fingers`. This mask is part of the vendored
`AdaptiveOptimizerAnalytical` implementation and is therefore versioned with
this workspace.

`AdaptiveOptimizerAnalytical` with the native-25 objective is the only
optimizer selected by the MANUS-L20 launch files. The generic `VectorOptimizer`
is retained as an optional experiment through `optimizer.type` and an explicit
`retarget.key_vectors` configuration; it does not add another MANUS landmark
layout or change the active L20 mapping.

The package deliberately does not install or select a Python environment for
Pinocchio/NLopt. Source the environment that provides those dependencies
before launching the controller (for example the existing `dex-retarget`
environment). Once the workspace is built, `import wuji_retargeting` resolves
from this workspace's installed package.

The runtime requirements are listed in `requirements.txt`. `UPSTREAM.md` keeps
the source snapshot and local changes for this vendored package.
