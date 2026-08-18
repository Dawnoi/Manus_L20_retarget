# wuji_retargeting

This ROS 2 package vendors the Wuji retargeting library used by the MANUS L20
controller. The importable source is kept under `wuji_retargeting/` and is
installed by `colcon`; it is no longer loaded from a separate checkout under
`/home/huangzizhe/下载/11/`.

The L20 trial configuration enables Wuji's analytical optimizer for all five
fingers with `retarget.wuji_ik_fingers`. The L20 Ergonomics adapter remains
available as an explicit overlay for ring/pinky fallback tests, but is empty by
default in the launch files. This mask is part of the vendored
`AdaptiveOptimizerAnalytical` implementation and is therefore versioned with
this workspace.

The package deliberately does not install or select a Python environment for
Pinocchio/NLopt. Source the environment that provides those dependencies
before launching the controller (for example the existing `dex-retarget`
environment). Once the workspace is built, `import wuji_retargeting` resolves
from `install/wuji_retargeting` in this workspace. `wuji_pythonpath` remains an
optional launch override for experiments, but is empty by default.

The upstream metadata is retained in `LICENSE`, `requirements.txt`, and
`pyproject.toml`. See `UPSTREAM.md` for the source snapshot and the local
changes carried by this package.
