"""Unified retargeting interface for Wuji Hand.

Provides a high-level interface that handles:
- MediaPipe coordinate transformation
- Optional rotation adjustment
- Optimizer selection (TipDirVec/FullHandVec/Adaptive)
- Low-pass filtering

Usage:
    retargeter = Retargeter.from_yaml("config/adaptive_manus.yaml", hand_side="right")
    qpos = retargeter.retarget(raw_keypoints)  # (21, 3) -> (20,)
"""

from __future__ import annotations

from copy import deepcopy
from pathlib import Path
from typing import Optional, Tuple

import numpy as np
import yaml

from .opt import BaseOptimizer, LPFilter
from .mediapipe import apply_mediapipe_transformations


class PartitionedFingerOptimizer:
    """Solve thumb and long fingers in independent NLopt problems.

    Wuji's loss is written as a full-hand objective, so a single SLSQP call
    can change the thumb solution when long-finger targets change, even when
    the Cartesian thumb target is unchanged.  This wrapper gives the thumb
    and long fingers separate optimizer state and merges only their disjoint
    qpos indices after solving.
    """

    def __init__(self, config: dict):
        retarget_config = config.setdefault("retarget", {})
        all_fingers = ("thumb", "index", "middle", "ring", "pinky")
        configured = retarget_config.get("wuji_ik_fingers", all_fingers)
        configured = tuple(str(value).strip().lower() for value in configured)
        if "thumb" not in configured:
            raise ValueError(
                "retarget.isolate_thumb_ik requires thumb in wuji_ik_fingers"
            )
        long_fingers = tuple(finger for finger in all_fingers[1:] if finger in configured)
        if not long_fingers:
            raise ValueError(
                "retarget.isolate_thumb_ik requires at least one long Wuji finger"
            )

        thumb_config = deepcopy(config)
        thumb_config.setdefault("retarget", {})["wuji_ik_fingers"] = ["thumb"]
        long_config = deepcopy(config)
        long_config.setdefault("retarget", {})["wuji_ik_fingers"] = list(long_fingers)

        self.thumb_optimizer = BaseOptimizer.from_config(thumb_config)
        self.long_optimizer = BaseOptimizer.from_config(long_config)
        self.config = config
        self.robot = self.thumb_optimizer.robot
        self.num_joints = self.thumb_optimizer.num_joints

        thumb_indices = getattr(self.thumb_optimizer, "_active_qpos_indices", None)
        long_indices = getattr(self.long_optimizer, "_active_qpos_indices", None)
        if thumb_indices is None or long_indices is None:
            raise TypeError(
                "retarget.isolate_thumb_ik requires AdaptiveOptimizerAnalytical"
            )
        self.thumb_qpos_indices = np.asarray(thumb_indices, dtype=np.int64)
        self.long_qpos_indices = np.asarray(long_indices, dtype=np.int64)
        overlap = np.intersect1d(self.thumb_qpos_indices, self.long_qpos_indices)
        if overlap.size:
            raise ValueError(
                "thumb and long-finger qpos partitions overlap: "
                f"{overlap.tolist()}"
            )
        self.last_qpos: Optional[np.ndarray] = None

    def solve(
        self,
        mediapipe_keypoints: np.ndarray,
        last_qpos: Optional[np.ndarray] = None,
    ) -> np.ndarray:
        previous = self.last_qpos if last_qpos is None else np.asarray(last_qpos)
        thumb_qpos = self.thumb_optimizer.solve(
            mediapipe_keypoints,
            last_qpos=previous,
        )
        # Start the long-finger solve from the thumb result.  Its objective
        # and regularizer only touch long-finger qpos, so the thumb values are
        # retained exactly when the two solutions are merged below.
        long_qpos = self.long_optimizer.solve(
            mediapipe_keypoints,
            last_qpos=thumb_qpos,
        )
        merged = np.asarray(thumb_qpos, dtype=np.float64).copy()
        merged[self.long_qpos_indices] = long_qpos[self.long_qpos_indices]
        self.last_qpos = merged.copy()
        return merged.astype(np.float32)

    def compute_cost(
        self,
        qpos: np.ndarray,
        mediapipe_keypoints: np.ndarray,
    ) -> float:
        return float(
            self.thumb_optimizer.compute_cost(qpos, mediapipe_keypoints)
            + self.long_optimizer.compute_cost(qpos, mediapipe_keypoints)
        )

    def _compute_pinch_alpha(self, mediapipe_keypoints: np.ndarray) -> np.ndarray:
        thumb_alpha = self.thumb_optimizer._compute_pinch_alpha(mediapipe_keypoints)
        long_alpha = self.long_optimizer._compute_pinch_alpha(mediapipe_keypoints)
        result = np.asarray(long_alpha, dtype=np.float64).copy()
        result[0] = thumb_alpha[0]
        return result

    def reset(self) -> None:
        self.thumb_optimizer.last_qpos = None
        self.long_optimizer.last_qpos = None
        self.last_qpos = None

    def __getattr__(self, name):
        """Expose the regular optimizer attributes to existing callers."""
        return getattr(self.thumb_optimizer, name)


class Retargeter:
    """Unified retargeting interface for Wuji Hand.

    Encapsulates the complete retargeting pipeline:
    1. MediaPipe coordinate transformation (raw -> wrist frame)
    2. Optional rotation adjustment (configured via mediapipe_rotation)
    3. IK optimization (TipDirVec/FullHandVec/Adaptive)
    4. Low-pass filtering for smooth output

    Attributes:
        optimizer: The underlying optimizer instance
        lp_filter: Low-pass filter for smoothing
        hand_side: 'left' or 'right'
    """

    def __init__(self, config: dict, hand_side: str = "right"):
        """Initialize retargeter.

        Args:
            config: Configuration dict (from YAML)
            hand_side: 'left' or 'right'
        """
        self.config = config
        self.hand_side = hand_side.lower()

        if self.hand_side not in ['left', 'right']:
            raise ValueError(f"hand_side must be 'left' or 'right', got {hand_side}")

        # Ensure hand_side in config
        if 'optimizer' not in config:
            config['optimizer'] = {}
        config['optimizer']['hand_side'] = self.hand_side

        # Create optimizer. L20 can explicitly isolate the calibrated thumb
        # from the four-finger objective; generic Wuji configurations retain
        # the original single full-hand optimizer by default.
        retarget_config = config.get('retarget', {})
        split_thumb = bool(
            retarget_config.get('split_thumb_optimizer', False)
            or retarget_config.get('isolate_thumb_ik', False)
        )
        if split_thumb:
            optimizer_type = config.get('optimizer', {}).get(
                'type', 'AdaptiveOptimizerAnalytical'
            )
            if optimizer_type != 'AdaptiveOptimizerAnalytical':
                raise ValueError(
                    "retarget.split_thumb_optimizer requires "
                    "optimizer.type=AdaptiveOptimizerAnalytical"
                )
            self.optimizer = PartitionedFingerOptimizer(config)
        else:
            self.optimizer = BaseOptimizer.from_config(config)

        # Create low-pass filter
        lp_alpha = retarget_config.get('lp_alpha', 0.2)
        self.lp_filter = LPFilter(lp_alpha)

        # Rotation adjustment
        self.rotation_xyz = retarget_config.get('mediapipe_rotation', {})
        # Positive values add a counter-clockwise rotation in the current
        # Wuji palm view, without changing the stored base calibration.
        self.palm_rotation_ccw_deg = float(
            retarget_config.get('palm_rotation_ccw_deg', 0.0)
        )
        if not np.isfinite(self.palm_rotation_ccw_deg):
            raise ValueError("retarget.palm_rotation_ccw_deg must be finite")
        self.long_finger_rotation_deg = self._parse_long_finger_rotation(
            retarget_config.get('long_finger_rotation_deg', {})
        )
        self.palm_gap_scale = self._parse_palm_gap_scale(
            retarget_config.get('palm_gap_scale', {})
        )
    @classmethod
    def from_yaml(
        cls,
        yaml_path: str,
        hand_side: str = "right",
        keypoint_layout: str | None = None,
    ) -> "Retargeter":
        """Create retargeter from YAML configuration file.

        Records the yaml's parent directory in ``config['__yaml_dir']`` so that
        downstream consumers (e.g. ``optimizer.urdf_path``) can resolve relative
        paths against the yaml file's location.

        Args:
            yaml_path: Path to YAML configuration file
            hand_side: 'left' or 'right'
            keypoint_layout: Optional runtime override for the Wuji input
                semantics used by a selected MANUS layout.

        Returns:
            Retargeter instance
        """
        yaml_path = Path(yaml_path).resolve()
        with open(yaml_path, 'r') as f:
            config = yaml.safe_load(f)
        config['__yaml_dir'] = str(yaml_path.parent)
        if keypoint_layout is not None:
            config.setdefault('retarget', {})['keypoint_layout'] = str(keypoint_layout)
        return cls(config, hand_side)

    @classmethod
    def from_config(cls, config: dict, hand_side: str = "right") -> "Retargeter":
        """Create retargeter from configuration dict.

        Args:
            config: Configuration dict
            hand_side: 'left' or 'right'

        Returns:
            Retargeter instance
        """
        return cls(config, hand_side)

    def retarget(
        self,
        raw_keypoints: np.ndarray,
        apply_filter: bool = True,
        frame_keypoints: np.ndarray | None = None,
    ) -> np.ndarray:
        """Retarget raw MediaPipe keypoints to joint angles.

        Args:
            raw_keypoints: (21, 3) standard or (25, 3) L20 extended keypoints
            apply_filter: Whether to apply low-pass filter

        Returns:
            qpos: (20,) joint angles
        """
        mediapipe_kp = self.transform_keypoints(raw_keypoints, frame_keypoints)

        # Solve IK
        qpos = self.optimizer.solve(mediapipe_kp)

        # Apply filter
        if apply_filter:
            qpos = self.lp_filter.next(qpos)

        return qpos

    def retarget_verbose(
        self,
        raw_keypoints: np.ndarray,
        apply_filter: bool = True,
        frame_keypoints: np.ndarray | None = None,
    ) -> Tuple[np.ndarray, dict]:
        """Retarget with verbose output for visualization.

        Args:
            raw_keypoints: (21, 3) raw MediaPipe keypoints
            apply_filter: Whether to apply low-pass filter

        Returns:
            Tuple of (qpos, verbose_dict) where verbose_dict contains:
                - mediapipe_kp: Transformed keypoints
                - qpos_unfiltered: Joint angles before filtering
                - qpos: Final joint angles
                - cost: Optimization cost
                - pinch_alphas: (AdaptiveOptimizer only) alpha values
        """
        mediapipe_kp = self.transform_keypoints(raw_keypoints, frame_keypoints)

        # Solve IK
        qpos = self.optimizer.solve(mediapipe_kp)

        # Apply filter
        if apply_filter:
            filtered_qpos = self.lp_filter.next(qpos)
        else:
            filtered_qpos = qpos

        # Build verbose dict
        verbose_dict = {
            'mediapipe_kp': mediapipe_kp.copy(),
            'qpos_unfiltered': qpos.copy(),
            'qpos': filtered_qpos.copy(),
            'cost': self.optimizer.compute_cost(qpos, mediapipe_kp),
        }

        # Add optimizer-specific data
        if hasattr(self.optimizer, '_compute_pinch_alpha'):
            verbose_dict['pinch_alphas'] = self.optimizer._compute_pinch_alpha(mediapipe_kp)

        return filtered_qpos, verbose_dict

    def transform_keypoints(
        self,
        raw_keypoints: np.ndarray,
        frame_keypoints: np.ndarray | None = None,
    ) -> np.ndarray:
        """Return landmarks in the Wuji frame.

        ``frame_keypoints`` optionally supplies the raw MANUS wrist, index MCP,
        and middle MCP used to estimate the palm frame.  Keeping those frame
        references separate from the 21-point IK layout prevents a layout that
        replaces MCP slots with PIP/IP from rotating the whole hand, including
        the thumb target.
        """
        mediapipe_kp = apply_mediapipe_transformations(
            raw_keypoints,
            self.hand_side,
            frame_keypoints=frame_keypoints,
        )
        if self.rotation_xyz:
            mediapipe_kp = self._apply_rotation(mediapipe_kp)
        if abs(self.palm_rotation_ccw_deg) > 1e-12:
            mediapipe_kp = self._apply_palm_rotation(mediapipe_kp)
        wrist = mediapipe_kp[0].copy()
        if self.palm_gap_scale is not None:
            mediapipe_kp = self._apply_palm_gap_scale(mediapipe_kp)
        if np.any(np.abs(self.long_finger_rotation_deg) > 1e-12):
            mediapipe_kp = self._apply_long_finger_rotations(mediapipe_kp)
        return mediapipe_kp

    def _apply_palm_rotation(self, keypoints: np.ndarray) -> np.ndarray:
        """Rotate the wrist-centered skeleton in the palm plane around +X."""
        from scipy.spatial.transform import Rotation

        rot = Rotation.from_euler(
            'x', self.palm_rotation_ccw_deg, degrees=True
        ).as_matrix()
        return keypoints @ rot.T

    @staticmethod
    def _parse_long_finger_rotation(value: object) -> np.ndarray:
        """Parse per-long-finger XYZ rotations in index..pinky order."""
        names = ('index', 'middle', 'ring', 'pinky')
        axes = ('x', 'y', 'z')
        if value is None or value == {}:
            return np.zeros((4, 3), dtype=np.float64)
        if isinstance(value, dict):
            rows = []
            for name in names:
                item = value.get(name, {})
                if item is None or item == {}:
                    rows.append([0.0, 0.0, 0.0])
                elif isinstance(item, dict):
                    rows.append([item.get(axis, 0.0) for axis in axes])
                else:
                    rows.append(item)
            angles = np.asarray(rows, dtype=np.float64)
        else:
            angles = np.asarray(value, dtype=np.float64)
        if angles.shape != (4, 3) or not np.isfinite(angles).all():
            raise ValueError(
                "retarget.long_finger_rotation_deg must contain four XYZ rotations: "
                "index, middle, ring, pinky"
            )
        return angles

    def _apply_long_finger_rotations(self, keypoints: np.ndarray) -> np.ndarray:
        """Rotate each long-finger chain around its MCP root in XYZ."""
        from scipy.spatial.transform import Rotation

        starts = (5, 9, 13, 17)
        rotated = keypoints.copy()
        for start, angles_deg in zip(starts, self.long_finger_rotation_deg):
            if np.all(np.abs(angles_deg) <= 1e-12):
                continue
            rot = Rotation.from_euler('xyz', angles_deg, degrees=True).as_matrix()
            root = keypoints[start].copy()
            rotated[start + 1:start + 4] = (
                keypoints[start + 1:start + 4] - root
            ) @ rot.T + root
        return rotated

    @staticmethod
    def _parse_palm_gap_scale(value: object) -> Optional[np.ndarray]:
        """Return per-gap scales for index-middle/middle-ring/ring-pinky."""
        if value is None or value == {}:
            return None
        if isinstance(value, dict):
            names = ('index_middle', 'middle_ring', 'ring_pinky')
            scales = np.asarray([value.get(name, 1.0) for name in names], dtype=np.float64)
        else:
            scales = np.asarray(value, dtype=np.float64)
        if scales.shape != (3,):
            raise ValueError(
                "retarget.palm_gap_scale must contain three values: "
                "index_middle, middle_ring, ring_pinky"
            )
        if not np.isfinite(scales).all() or np.any(scales <= 0.0):
            raise ValueError("retarget.palm_gap_scale entries must be positive finite scalars")
        if np.allclose(scales, 1.0):
            return None
        return scales

    def _apply_palm_gap_scale(self, keypoints: np.ndarray) -> np.ndarray:
        """Scale adjacent long-finger MCP gaps while preserving each finger shape."""
        long_finger_starts = (5, 9, 13, 17)
        mcp_indices = np.asarray(long_finger_starts, dtype=np.int64)
        mcp_points = keypoints[mcp_indices]
        spread_axis = keypoints[17] - keypoints[5]
        spread_norm = np.linalg.norm(spread_axis)
        if spread_norm <= 1e-8:
            return keypoints
        spread_axis = spread_axis / spread_norm

        center = np.mean(mcp_points, axis=0)
        coords = (mcp_points - center) @ spread_axis
        order = np.argsort(coords)
        sorted_coords = coords[order]
        sorted_starts = np.asarray(long_finger_starts, dtype=np.int64)[order]
        gaps = np.diff(sorted_coords)
        if np.any(gaps <= 1e-8):
            return keypoints
        scaled_gaps = gaps * self.palm_gap_scale
        new_sorted_coords = np.empty_like(sorted_coords)
        new_sorted_coords[0] = 0.0
        new_sorted_coords[1:] = np.cumsum(scaled_gaps)
        new_sorted_coords -= np.mean(new_sorted_coords)

        scaled = keypoints.copy()
        for start, old_coord, new_coord in zip(sorted_starts, sorted_coords, new_sorted_coords):
            shift = (new_coord - old_coord) * spread_axis
            scaled[start:start + 4] += shift
        return scaled

    def _apply_rotation(self, keypoints: np.ndarray) -> np.ndarray:
        """Apply rotation adjustment to keypoints.

        Uses extrinsic XYZ Euler angles (rotations around fixed axes).

        Args:
            keypoints: (21, 3) keypoints in wrist frame

        Returns:
            Rotated keypoints
        """
        from scipy.spatial.transform import Rotation

        x_deg = self.rotation_xyz.get('x', 0.0)
        y_deg = self.rotation_xyz.get('y', 0.0)
        z_deg = self.rotation_xyz.get('z', 0.0)

        if x_deg == 0 and y_deg == 0 and z_deg == 0:
            return keypoints

        rot = Rotation.from_euler('xyz', [x_deg, y_deg, z_deg], degrees=True)
        return keypoints @ rot.as_matrix().T

    def reset_filter(self):
        """Reset low-pass filter state."""
        self.lp_filter.reset()

    def reset(self):
        """Reset all state (filter and optimizer)."""
        self.lp_filter.reset()
        if hasattr(self.optimizer, "reset"):
            self.optimizer.reset()
        else:
            self.optimizer.last_qpos = None

    @property
    def num_joints(self) -> int:
        """Number of joint angles."""
        return self.optimizer.num_joints


__all__ = ["Retargeter"]
