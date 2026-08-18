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

from pathlib import Path
from typing import Optional, Tuple

import numpy as np
import yaml

from .opt import BaseOptimizer, LPFilter
from .mediapipe import apply_mediapipe_transformations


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

        # Create optimizer
        self.optimizer = BaseOptimizer.from_config(config)

        # Create low-pass filter
        retarget_config = config.get('retarget', {})
        lp_alpha = retarget_config.get('lp_alpha', 0.2)
        self.lp_filter = LPFilter(lp_alpha)

        # Rotation adjustment
        self.rotation_xyz = retarget_config.get('mediapipe_rotation', {})
        # A global similarity scale belongs to coordinate registration, not to
        # any individual finger or joint. Apply it about the wrist after Wuji's
        # canonical frame construction, so every position objective sees the
        # same MANUS-to-L20 length scale.
        self.mediapipe_scale = float(retarget_config.get('mediapipe_scale', 1.0))
        if not np.isfinite(self.mediapipe_scale) or self.mediapipe_scale <= 0.0:
            raise ValueError("retarget.mediapipe_scale must be a positive finite scalar")
        # Palm-width registration is independent from finger segment scaling:
        # it only shifts the four long-finger chains along the MCP spread axis.
        self.palm_width_scale = float(retarget_config.get('palm_width_scale', 1.0))
        if not np.isfinite(self.palm_width_scale) or self.palm_width_scale <= 0.0:
            raise ValueError("retarget.palm_width_scale must be a positive finite scalar")
        # Positive values add a counter-clockwise rotation in the current
        # Wuji palm view, without changing the stored base calibration.
        self.palm_rotation_ccw_deg = float(
            retarget_config.get('palm_rotation_ccw_deg', 0.0)
        )
        if not np.isfinite(self.palm_rotation_ccw_deg):
            raise ValueError("retarget.palm_rotation_ccw_deg must be finite")
        self.finger_rotation_deg = self._parse_finger_rotation(
            retarget_config.get('finger_rotation_deg', {})
        )
        self.long_finger_rotation_deg = self._parse_long_finger_rotation(
            retarget_config.get('long_finger_rotation_deg', {})
        )
        self.palm_gap_scale = self._parse_palm_gap_scale(
            retarget_config.get('palm_gap_scale', {})
        )
        self.thumb_wrist_cmc_rotation_deg = self._parse_rotation3(
            retarget_config.get('thumb_wrist_cmc_rotation_deg', {}),
            "retarget.thumb_wrist_cmc_rotation_deg",
        )
        self.thumb_cmc_mcp_zero_offset_deg = self._parse_rotation3(
            retarget_config.get('thumb_cmc_mcp_zero_offset_deg', {}),
            "retarget.thumb_cmc_mcp_zero_offset_deg",
        )
        self.thumb_wrist_cmc_length_scale = float(
            retarget_config.get('thumb_wrist_cmc_length_scale', 1.0)
        )
        if (
            not np.isfinite(self.thumb_wrist_cmc_length_scale)
            or self.thumb_wrist_cmc_length_scale <= 0.0
        ):
            raise ValueError(
                "retarget.thumb_wrist_cmc_length_scale must be a positive finite scalar"
            )


    @classmethod
    def from_yaml(cls, yaml_path: str, hand_side: str = "right") -> "Retargeter":
        """Create retargeter from YAML configuration file.

        Records the yaml's parent directory in ``config['__yaml_dir']`` so that
        downstream consumers (e.g. ``optimizer.urdf_path``) can resolve relative
        paths against the yaml file's location.

        Args:
            yaml_path: Path to YAML configuration file
            hand_side: 'left' or 'right'

        Returns:
            Retargeter instance
        """
        yaml_path = Path(yaml_path).resolve()
        with open(yaml_path, 'r') as f:
            config = yaml.safe_load(f)
        config['__yaml_dir'] = str(yaml_path.parent)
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
    ) -> np.ndarray:
        """Retarget raw MediaPipe keypoints to joint angles.

        Args:
            raw_keypoints: (21, 3) standard or (25, 3) L20 extended keypoints
            apply_filter: Whether to apply low-pass filter

        Returns:
            qpos: (20,) joint angles
        """
        mediapipe_kp = self.transform_keypoints(raw_keypoints)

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
        mediapipe_kp = self.transform_keypoints(raw_keypoints)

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

    def transform_keypoints(self, raw_keypoints: np.ndarray) -> np.ndarray:
        """Return input landmarks in the exact Wuji wrist frame used by IK."""
        mediapipe_kp = apply_mediapipe_transformations(raw_keypoints, self.hand_side)
        if self.rotation_xyz:
            mediapipe_kp = self._apply_rotation(mediapipe_kp)
        if abs(self.palm_rotation_ccw_deg) > 1e-12:
            mediapipe_kp = self._apply_palm_rotation(mediapipe_kp)
        # Keep the wrist fixed and scale every landmark about it. This is a
        # single similarity transform: every MANUS bone vector is multiplied
        # by the same scalar, so skeleton proportions cannot change.
        wrist = mediapipe_kp[0].copy()
        mediapipe_kp = wrist + (mediapipe_kp - wrist) * self.mediapipe_scale
        if self.palm_width_scale != 1.0:
            mediapipe_kp = self._apply_palm_width_scale(mediapipe_kp)
        if self.palm_gap_scale is not None:
            mediapipe_kp = self._apply_palm_gap_scale(mediapipe_kp)
        if np.any(np.abs(self.thumb_wrist_cmc_rotation_deg) > 1e-12):
            mediapipe_kp = self._apply_thumb_wrist_cmc_rotation(mediapipe_kp)
        if abs(self.thumb_wrist_cmc_length_scale - 1.0) > 1e-12:
            mediapipe_kp = self._apply_thumb_wrist_cmc_length_scale(mediapipe_kp)
        if np.any(np.abs(self.thumb_cmc_mcp_zero_offset_deg) > 1e-12):
            mediapipe_kp = self._apply_thumb_cmc_mcp_zero_offset(mediapipe_kp)
        if np.any(np.abs(self.long_finger_rotation_deg) > 1e-12):
            mediapipe_kp = self._apply_long_finger_rotations(mediapipe_kp)
        if np.any(np.abs(self.finger_rotation_deg) > 1e-12):
            mediapipe_kp = self._apply_finger_rotations(mediapipe_kp)
        return mediapipe_kp

    def _apply_palm_rotation(self, keypoints: np.ndarray) -> np.ndarray:
        """Rotate the wrist-centered skeleton in the palm plane around +X."""
        from scipy.spatial.transform import Rotation

        rot = Rotation.from_euler(
            'x', self.palm_rotation_ccw_deg, degrees=True
        ).as_matrix()
        return keypoints @ rot.T

    @staticmethod
    def _parse_finger_rotation(value: object) -> np.ndarray:
        """Parse per-finger in-plane rotations in thumb..pinky order."""
        names = ('thumb', 'index', 'middle', 'ring', 'pinky')
        if value is None or value == {}:
            return np.zeros(5, dtype=np.float64)
        if isinstance(value, dict):
            angles = np.asarray([value.get(name, 0.0) for name in names], dtype=np.float64)
        else:
            angles = np.asarray(value, dtype=np.float64)
        if angles.shape != (5,):
            raise ValueError(
                "retarget.finger_rotation_deg must contain five values: "
                "thumb, index, middle, ring, pinky"
            )
        if not np.isfinite(angles).all():
            raise ValueError("retarget.finger_rotation_deg entries must be finite")
        return angles

    @staticmethod
    def _parse_rotation3(value: object, name: str) -> np.ndarray:
        axes = ("x", "y", "z")
        if value is None or value == {}:
            return np.zeros(3, dtype=np.float64)
        if isinstance(value, dict):
            values = np.asarray([value.get(axis, 0.0) for axis in axes], dtype=np.float64)
        else:
            values = np.asarray(value, dtype=np.float64)
        if values.shape != (3,) or not np.isfinite(values).all():
            raise ValueError(f"{name} must contain three finite values: x, y, z")
        return values

    def _apply_thumb_wrist_cmc_rotation(self, keypoints: np.ndarray) -> np.ndarray:
        """Rotate the whole thumb chain around the wrist, moving wrist->CMC angle."""
        from scipy.spatial.transform import Rotation

        adjusted = keypoints.copy()
        rot = Rotation.from_euler(
            "xyz", self.thumb_wrist_cmc_rotation_deg, degrees=True
        ).as_matrix()
        wrist = keypoints[0].copy()
        adjusted[1:5] = (keypoints[1:5] - wrist) @ rot.T + wrist
        return adjusted

    def _apply_thumb_wrist_cmc_length_scale(self, keypoints: np.ndarray) -> np.ndarray:
        """Move the whole thumb chain along wrist->CMC, preserving thumb shape."""
        adjusted = keypoints.copy()
        wrist = keypoints[0].copy()
        cmc = keypoints[1].copy()
        shift = (cmc - wrist) * (self.thumb_wrist_cmc_length_scale - 1.0)
        adjusted[1:5] = keypoints[1:5] + shift
        return adjusted

    def _apply_thumb_cmc_mcp_zero_offset(self, keypoints: np.ndarray) -> np.ndarray:
        """Apply a fixed zero-offset to the dynamic CMC->MCP thumb vector."""
        from scipy.spatial.transform import Rotation

        adjusted = keypoints.copy()
        cmc = keypoints[1].copy()
        rot = Rotation.from_euler(
            "xyz", self.thumb_cmc_mcp_zero_offset_deg, degrees=True
        ).as_matrix()
        adjusted[2:5] = (keypoints[2:5] - cmc) @ rot.T + cmc
        return adjusted

    def _apply_finger_rotations(self, keypoints: np.ndarray) -> np.ndarray:
        """Rotate each finger chain around its own MCP/CMC root in palm plane."""
        from scipy.spatial.transform import Rotation

        starts = (1, 5, 9, 13, 17)
        rotated = keypoints.copy()
        for start, angle_deg in zip(starts, self.finger_rotation_deg):
            if abs(angle_deg) <= 1e-12:
                continue
            rot = Rotation.from_euler('x', float(angle_deg), degrees=True).as_matrix()
            root = keypoints[start].copy()
            rotated[start + 1:start + 4] = (
                keypoints[start + 1:start + 4] - root
            ) @ rot.T + root
        return rotated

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

    def _apply_palm_width_scale(self, keypoints: np.ndarray) -> np.ndarray:
        """Scale long-finger MCP spread while preserving each finger shape."""
        long_finger_starts = (5, 9, 13, 17)
        mcp_indices = np.asarray(long_finger_starts, dtype=np.int64)
        mcp_points = keypoints[mcp_indices]
        palm_center = np.mean(mcp_points, axis=0)
        spread_axis = keypoints[17] - keypoints[5]
        spread_norm = np.linalg.norm(spread_axis)
        if spread_norm <= 1e-8:
            return keypoints
        spread_axis = spread_axis / spread_norm

        scaled = keypoints.copy()
        for start in long_finger_starts:
            mcp_offset = keypoints[start] - palm_center
            lateral_offset = np.dot(mcp_offset, spread_axis) * spread_axis
            non_lateral_offset = mcp_offset - lateral_offset
            scaled_mcp = (
                palm_center
                + lateral_offset * self.palm_width_scale
                + non_lateral_offset
            )
            scaled[start:start + 4] += scaled_mcp - keypoints[start]
        return scaled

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
        self.optimizer.last_qpos = None

    @property
    def num_joints(self) -> int:
        """Number of joint angles."""
        return self.optimizer.num_joints


__all__ = ["Retargeter"]
