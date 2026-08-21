"""Geometry helpers for MANUS-to-L20 skeleton retargeting."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np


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

    def _fixed_chain_target(
        self,
        source: np.ndarray,
        neutral: np.ndarray,
        lengths: np.ndarray,
        fallback: np.ndarray,
    ) -> np.ndarray:
        """Build the existing four-point fixed-length chain for the thumb."""
        result = np.asarray(source, dtype=np.float64).copy()
        result[0] = source[0]
        result[1] = neutral[1]
        previous = result[1].copy()
        for segment_index, (from_index, to_index) in enumerate(
            zip(range(1, 4), range(2, 5)), start=1
        ):
            direction = _direction_or_fallback(
                source[to_index] - source[from_index], fallback[segment_index]
            )
            previous = previous + direction * lengths[segment_index]
            result[to_index] = previous
        return result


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


def robot_keypoints_from_fk(
    robot: Any,
    link_naming: dict[str, Any],
    qpos: np.ndarray,
) -> np.ndarray:
    """Return L20 FK landmarks in Wuji's standard 21-point layout."""
    return _robot_keypoints_from_fk(robot, link_naming, qpos)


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
    return _link_name_from_value(link_naming[role], finger_index, finger)


def _link_name_from_value(value: Any, finger_index: int, finger: str) -> str:
    """Resolve a scalar/list link-name template from a naming block."""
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
