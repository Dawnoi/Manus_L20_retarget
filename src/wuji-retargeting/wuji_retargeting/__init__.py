"""Wuji L20 retargeting module.

Provides MANUS companion/native-25 hand retargeting to L20 joint angles.

Main classes:
- Retargeter: High-level unified interface (recommended)
- BaseOptimizer: Low-level optimizer access

Example:
    from wuji_retargeting import Retargeter

    retargeter = Retargeter.from_yaml("config/adaptive_manus.yaml", hand_side="right")
    qpos = retargeter.retarget(raw_keypoints)  # (21, 3) -> L20 independent qpos
"""

from .retarget import Retargeter
from .opt import BaseOptimizer, LPFilter
from .mediapipe import apply_mediapipe_transformations

__all__ = [
    "Retargeter",
    "BaseOptimizer",
    "LPFilter",
    "apply_mediapipe_transformations",
]
