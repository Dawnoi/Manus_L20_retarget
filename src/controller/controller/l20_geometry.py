"""Geometry helpers for MANUS-to-L20 skeleton retargeting."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np


NATIVE_MANUS_LONG_FINGER_SLOTS = (
    (5, 6, 7, 8, 9),
    (10, 11, 12, 13, 14),
    (15, 16, 17, 18, 19),
    (20, 21, 22, 23, 24),
)


def scale_native_manus_long_fingers(
    keypoints: np.ndarray,
    target_chain_lengths: np.ndarray,
) -> np.ndarray:
    """Scale native MANUS long-finger chains to target arc lengths.

    The input is the wrist-relative native MANUS skeleton (25 points). Each
    long finger is scaled independently about the wrist using the sum of its
    bone lengths, not its current wrist-to-tip chord. This keeps segment
    lengths constant while the finger bends. The helper is display-only; it
    does not alter the 21-point skeleton sent to Wuji IK.
    """
    values = np.asarray(keypoints, dtype=np.float64)
    targets = np.asarray(target_chain_lengths, dtype=np.float64)
    if values.shape != (25, 3):
        raise ValueError(f"expected native MANUS keypoints with shape (25, 3), got {values.shape}")
    if targets.shape != (4,) or not np.isfinite(targets).all() or np.any(targets <= 0.0):
        raise ValueError("target chain lengths must contain four positive finite values")
    if not np.isfinite(values).all():
        raise ValueError("native MANUS keypoints contain non-finite coordinates")

    scaled = values.copy()
    wrist = scaled[0].copy()
    for finger_index, slots in enumerate(NATIVE_MANUS_LONG_FINGER_SLOTS):
        points = np.vstack([wrist, scaled[np.asarray(slots, dtype=np.int64)]])
        current_length = float(np.linalg.norm(np.diff(points, axis=0), axis=1).sum())
        if current_length <= 1e-8:
            continue
        scale = float(targets[finger_index] / current_length)
        indices = np.asarray(slots, dtype=np.int64)
        scaled[indices] = wrist + (scaled[indices] - wrist) * scale
    return scaled


@dataclass(frozen=True, slots=True)
class L20RetargetGeometry:
    """Neutral L20 geometry used to rebuild fixed-length finger chains."""

    neutral_keypoints: np.ndarray
    segment_lengths: np.ndarray
    segment_directions: np.ndarray

    @classmethod
    def from_retargeter(cls, retargeter: Any) -> "L20RetargetGeometry":
        """Extract neutral L20 chain geometry from a Wuji retargeter instance."""
        robot = retargeter.optimizer.robot
        optimizer_cfg = retargeter.config.get("optimizer", {})
        link_naming = optimizer_cfg.get("link_naming")
        if not isinstance(link_naming, dict):
            raise ValueError("retargeter config is missing optimizer.link_naming")
        neutral_qpos = np.zeros(robot.model.nq, dtype=np.float64)
        neutral_keypoints = _robot_keypoints_from_fk(robot, link_naming, neutral_qpos)
        segment_lengths, segment_directions = _l20_target_segment_geometry(robot, link_naming)
        return cls(
            neutral_keypoints=neutral_keypoints,
            segment_lengths=segment_lengths,
            segment_directions=segment_directions,
        )

    def full_hand_target_keypoints(self, keypoints: np.ndarray) -> np.ndarray:
        """Rebuild a standard 21-point hand with L20 segment lengths."""
        source = np.asarray(keypoints, dtype=np.float64)
        if source.shape != (21, 3):
            raise ValueError(f"expected keypoints with shape (21, 3), got {source.shape}")

        target = source.copy()
        for finger_index in range(5):
            start = 1 + 4 * finger_index
            target[start] = self.neutral_keypoints[start]
            target_previous = target[start].copy()
            for segment_index, (from_index, to_index) in enumerate(
                zip(range(start, start + 3), range(start + 1, start + 4)),
                start=1,
            ):
                direction = _direction_or_fallback(
                    source[to_index] - source[from_index],
                    self.segment_directions[finger_index, segment_index],
                )
                target_previous = target_previous + (
                    direction * self.segment_lengths[finger_index, segment_index]
                )
                target[to_index] = target_previous
        return target


def _l20_target_segment_geometry(
    robot: Any,
    link_naming: dict[str, Any],
) -> tuple[np.ndarray, np.ndarray]:
    """Return neutral L20 segment lengths and directions for every finger."""
    neutral_keypoints = _robot_keypoints_from_fk(robot, link_naming, np.zeros(robot.model.nq, dtype=np.float64))
    lengths = np.empty((5, 4), dtype=np.float64)
    directions = np.empty((5, 4, 3), dtype=np.float64)
    for finger_index in range(5):
        start = 1 + 4 * finger_index
        chain_indices = (0, start, start + 1, start + 2, start + 3)
        for segment_index, (from_index, to_index) in enumerate(
            zip(chain_indices[:-1], chain_indices[1:])
        ):
            vector = neutral_keypoints[to_index] - neutral_keypoints[from_index]
            length = float(np.linalg.norm(vector))
            if length <= 1e-8:
                raise ValueError(
                    "L20 target segment length is degenerate: "
                    f"finger={finger_index}, segment={segment_index}"
                )
            lengths[finger_index, segment_index] = length
            directions[finger_index, segment_index] = vector / length
    return lengths, directions


def _robot_keypoints_from_fk(
    robot: Any,
    link_naming: dict[str, Any],
    qpos: np.ndarray,
) -> np.ndarray:
    """Return robot FK landmarks in the standard 21-point layout."""
    values = np.asarray(qpos, dtype=np.float64)
    robot.compute_forward_kinematics(values)
    prefix = str(link_naming.get("prefix", ""))
    fingers = list(link_naming.get("fingers", []))
    if len(fingers) != 5:
        raise ValueError("retargeter link_naming must define five fingers")

    points = np.empty((21, 3), dtype=np.float64)
    points[0] = _link_pose(robot, prefix + str(link_naming["palm"]))
    for finger_index, finger in enumerate(fingers):
        start = 1 + 4 * finger_index
        for point_offset, role in enumerate(("link1", "pip", "dip", "tip")):
            link_name = prefix + _link_name_for_role(link_naming, role, finger_index, str(finger))
            points[start + point_offset] = _link_pose(robot, link_name)
    return points


def _link_pose(robot: Any, link_name: str) -> np.ndarray:
    """Resolve a link name and return its world position."""
    try:
        link_index = robot.get_link_index(link_name)
    except Exception as exc:
        raise ValueError(f"unknown L20 link: {link_name}") from exc
    return np.asarray(robot.get_link_pose(link_index)[:3, 3], dtype=np.float64)


def _link_name_for_role(
    link_naming: dict[str, Any],
    role: str,
    finger_index: int,
    finger: str,
) -> str:
    value = link_naming[role]
    if isinstance(value, (list, tuple)):
        value = value[finger_index]
    return str(value).format(finger=finger)


def _direction_or_fallback(vector: np.ndarray, fallback: np.ndarray) -> np.ndarray:
    norm = float(np.linalg.norm(vector))
    if norm > 1e-8:
        return vector / norm
    fallback_norm = float(np.linalg.norm(fallback))
    if fallback_norm <= 1e-8:
        return np.asarray([0.0, 0.0, 1.0], dtype=np.float64)
    return fallback / fallback_norm
