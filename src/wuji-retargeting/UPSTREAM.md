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

The optimizer keeps one shared FK/optimization problem. The L20 integration
uses the full five-finger mask and keeps the thumb on the configured Wuji
full-hand path; no absolute path to the old checkout is needed at runtime.

`third_party/wuji-retargeting-main` and `temp/wuji-retargeting-main` at the
repository root are retained as reference snapshots. They are not imported
by ROS launch files.

The upstream `wuji-description` snapshot from official
`wuji-technology/wuji-description` release `v2026.8.3`
(`5e87c436c278d4fe54d46e2d86afec3dfdcb28e8`) is retained under
`legacy/wuji_tools/wuji-description/` for reference. It is not installed or
loaded by the MANUS-L20 package; all active FK/IK initialization requires the
configured L20 URDF.
