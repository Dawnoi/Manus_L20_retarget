# Vendored Wuji Hand description

This directory includes the Wuji Hand body description required by the
vendored retargeter:

- `hand/body/urdf/{left,right}.urdf` for Pinocchio FK and Jacobians;
- `hand/body/mjcf/{left,right}.xml` and matching meshes for the Wuji tuning
  viewer.

Source: `wuji-technology/wuji-description`, release `v2026.8.3`, commit
`5e87c436c278d4fe54d46e2d86afec3dfdcb28e8`.

The complete upstream repository contains unrelated glove/Hand2 designs and
large CAD/STEP/USD files. Those local reference assets are intentionally
ignored by this repository; they are not used by MANUS-to-L20 retargeting.
