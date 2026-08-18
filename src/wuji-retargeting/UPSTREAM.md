# Wuji retargeting provenance

The Python implementation in this package was imported from the local Wuji
retargeting checkout that was used by the L20 controller:

```text
/home/huangzizhe/下载/11/wuji-retargeting-main
```

That directory is not a Git repository, so its source is vendored here rather
than referenced as a submodule or runtime `PYTHONPATH` dependency. The
vendored snapshot contains the upstream `AdaptiveOptimizerAnalytical`,
Pinocchio FK/Jacobian wrapper, NLopt SLSQP solve, analytic gradients, joint
limits, hyperextension penalty, and low-pass filtering.

The L20 integration change is intentionally small and explicit:

```yaml
retarget:
  wuji_ik_fingers: [thumb, index, middle, ring, pinky]
```

The optimizer keeps one shared FK/optimization problem. The L20 trial uses the
full five-finger mask; the controller can still overlay ring and pinky from the
calibrated MANUS Ergonomics command by passing
`ergonomics_fingers:=ring,pinky`. The thumb remains on the configured Wuji
full-hand path; no absolute path to the old checkout is needed at runtime.

`third_party/wuji-retargeting-main` and `temp/wuji-retargeting-main` at the
repository root are retained as reference snapshots. They are not imported
by ROS launch files.

The bundled `wuji-description` body assets were imported from official
`wuji-technology/wuji-description` release `v2026.8.3`
(`5e87c436c278d4fe54d46e2d86afec3dfdcb28e8`). The repository contains the
Wuji Hand `hand/body` URDF, MJCF, and meshes needed by the optimizer and
tuning viewer. Unrelated glove, Hand2, CAD/STEP, and USD assets remain local
only and are ignored because they add hundreds of megabytes without affecting
the MANUS L20 runtime.
