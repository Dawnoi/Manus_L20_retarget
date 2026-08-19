"""Visualize MANUS-to-L20 retargeting with Wuji and MuJoCo, without CAN output."""
from __future__ import annotations

import argparse
import os
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Optional

import mujoco
import mujoco.viewer
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray, UInt8MultiArray

from .common import get_default_qos, get_package_config_path
from .l20_command_mapper import L20CommandMapper
from .l20_four_finger_ergonomics import (
    DEFAULT_ERGONOMICS_FINGERS,
    LONG_FINGER_SLOTS,
    FourFingerErgonomics,
    apply_four_finger_slots,
    parse_ergonomics_fingers,
)
from .l20_geometry import (
    L20RetargetGeometry,
    native_l20_keypoints_from_fk,
    scale_native_manus_long_fingers,
)
from .manus_landmarks import (
    TRANSFORMS,
    manus_raw_nodes_to_mediapipe,
    manus_raw_nodes_to_native_manus,
    manus_raw_nodes_to_palm_frame_reference,
)


FRAME_TYPES = {
    "none": mujoco.mjtFrame.mjFRAME_NONE,
    "body": mujoco.mjtFrame.mjFRAME_BODY,
    "geom": mujoco.mjtFrame.mjFRAME_GEOM,
    "world": mujoco.mjtFrame.mjFRAME_WORLD,
}
SIMULATION_RATE_HZ = 60.0


class ManusL20MujocoSim(Node):
    """Visualize either pure Wuji or the hybrid L20 command path in MuJoCo."""

    def __init__(
        self,
        *,
        side: str,
        retarget_config: str,
        urdf_path: str,
        landmarks_topic: str,
        manus_transform: str,
        distal_mode: str,
        manus_layout: str,
        filter_alpha: float,
        command_config: Optional[str] = None,
        finger_flexion_calibration: Optional[str] = None,
        finger_yaw_calibration: Optional[str] = None,
        root_gamma: float = 1.0,
        tip_gamma: float = 1.0,
        ergonomics_fingers: tuple[str, ...] = DEFAULT_ERGONOMICS_FINGERS,
        sim_command_topic: Optional[str] = None,
        thumb_sim_mode: str = "angles",
    ) -> None:
        super().__init__(f"manus_l20_mujoco_{side}")
        if side not in ("left", "right"):
            raise ValueError(f"side must be 'left' or 'right', got {side!r}")

        from manus_ros2_msgs.msg import ManusGlove
        from wuji_retargeting import Retargeter
        from wuji_retargeting.viz.skeleton_drawer import SkeletonDrawer

        self._side = side
        self._manus_transform = manus_transform
        self._distal_mode = distal_mode
        self._manus_layout = manus_layout
        if thumb_sim_mode not in ("angles", "l20_bytes", "compare"):
            raise ValueError(
                "thumb_sim_mode must be 'angles', 'l20_bytes', or 'compare', "
                f"got {thumb_sim_mode!r}"
            )
        self._thumb_sim_mode = thumb_sim_mode
        retarget_layout = (
            "l20_cmc_mcp"
            if manus_layout == "l20_cmc_mcp"
            else "l20_native_25"
            if manus_layout == "l20_native_25"
            else "l20_root_mcp"
            if manus_layout == "l20_root_mcp"
            else "standard"
        )
        self._retargeter = Retargeter.from_yaml(
            retarget_config,
            side,
            keypoint_layout=retarget_layout,
        )
        if not 0.0 < filter_alpha <= 1.0:
            raise ValueError(f"filter_alpha must be in (0, 1], got {filter_alpha}")
        # The viewer compares each MANUS frame with the L20 pose from that same
        # frame. Defaulting this diagnostic path to 1.0 avoids visual phase lag;
        # the physical-hand controller retains its configured smoothing.
        self._retargeter.lp_filter.alpha = filter_alpha
        self._ergonomics_fingers = parse_ergonomics_fingers(ergonomics_fingers)
        if self._ergonomics_fingers and bool(finger_flexion_calibration) != bool(finger_yaw_calibration):
            raise ValueError("both four-finger Ergonomics calibration files are required")
        if self._ergonomics_fingers and (finger_flexion_calibration or finger_yaw_calibration) and not command_config:
            raise ValueError("command_config is required for hybrid MuJoCo simulation")
        self._mapper = L20CommandMapper.from_yaml(command_config) if command_config else None
        if self._thumb_sim_mode != "angles" and self._mapper is None:
            raise ValueError("command_config is required for byte-mapped thumb simulation")
        self._four_finger = (
            FourFingerErgonomics.from_files(finger_flexion_calibration, finger_yaw_calibration)
            if self._ergonomics_fingers and finger_flexion_calibration else None
        )
        self._root_gamma = max(0.05, float(root_gamma))
        self._tip_gamma = max(0.05, float(tip_gamma))
        self._model = mujoco.MjModel.from_xml_path(urdf_path)
        self._data = mujoco.MjData(self._model)
        try:
            self._skeleton_drawer = SkeletonDrawer(
                self._model,
                self._data,
                side,
                viz_config={
                    "native_manus": {
                        # Draw native MANUS long-finger chains in cyan. The
                        # overlay is display-only and does not enter IK.
                        "enabled": True,
                        "color": [1.0, 0.9, 0.0, 0.90] if manus_layout == "l20_native_25" else [0.0, 1.0, 1.0, 1.0],
                        "line_color": [1.0, 0.9, 0.0, 0.85] if manus_layout == "l20_native_25" else [0.0, 1.0, 1.0, 0.95],
                        "point_size": 0.0045,
                        "line_width": 0.0025,
                        # The native skeleton is first put through the same
                        # MANUS coordinate transform as the 21-point input.
                        # This display rotation then aligns it with MuJoCo.
                        # MANUS native frame is rotated -90 degrees around X
                        # to match the MuJoCo wrist display frame.
                        "rotation_xyz": [0.0, 0.0, 0.0] if manus_layout == "l20_native_25" else [0.0, 0.0, -90.0],
                        "mirror": [1.0, 1.0, 1.0],
                    },
                    "mediapipe_input": {
                        # Yellow is the exact 21-point skeleton used by
                        # Wuji after the MANUS-to-L20 frame transform. It
                        # shares the wrist frame and orientation with the
                        # cyan L20-length target below.
                        "enabled": True,
                        "color": [1.0, 0.9, 0.0, 0.90],
                        "line_color": [1.0, 0.9, 0.0, 0.85],
                        "point_size": 0.005,
                        "line_width": 0.003,
                    },
                    "scaled_target": {
                        "color": [0.0, 1.0, 1.0, 1.0],
                        "line_color": [0.0, 1.0, 1.0, 0.95],
                        "point_size": 0.0065,
                        "line_width": 0.0035,
                    },
                    "robot_fk": {
                        "color": [1.0, 0.0, 1.0, 1.0],
                        "line_color": [1.0, 0.0, 1.0, 0.95],
                        "point_size": 0.005,
                        "line_width": 0.003,
                    },
                },
                link_naming=self._retargeter.config["optimizer"].get("link_naming"),
            )
        except ValueError as exc:
            self._skeleton_drawer = None
            self.get_logger().warn(f"MANUS/L20 overlay unavailable: {exc}")
        self._joint_names = self._joint_names_in_qpos_order()
        self._pin_qpos_indices = self._retargeter.optimizer.robot.qpos_indices_by_joint_name(
            self._joint_names
        )
        self._command_qpos_indices = (
            self._retargeter.optimizer.robot.qpos_indices_by_joint_name(
                self._mapper.required_joint_names()
            )
            if self._mapper is not None
            else {}
        )
        self._mimic = self._read_mimic_joints(urdf_path)
        (
            self._l20_target_segment_lengths,
            self._l20_target_segment_directions,
        ) = self._l20_target_segment_geometry()
        self._geometry = L20RetargetGeometry.from_retargeter(self._retargeter)
        self._l20_neutral_keypoints = self._robot_keypoints_from_fk(
            np.zeros(self._retargeter.optimizer.robot.model.nq, dtype=np.float64)
        )
        self._native_long_finger_chain_lengths = np.asarray(
            [self._l20_target_segment_lengths[finger_index].sum() for finger_index in range(1, 5)],
            dtype=np.float64,
        )
        self._l20_thumb_chain_segment_vectors: Optional[np.ndarray]
        self._l20_thumb_chain_segment_lengths: Optional[np.ndarray]
        self._l20_thumb_chain_keypoints: Optional[np.ndarray]
        try:
            (
                self._l20_thumb_chain_keypoints,
                self._l20_thumb_chain_segment_vectors,
                self._l20_thumb_chain_segment_lengths,
            ) = self._l20_thumb_chain_geometry()
        except ValueError as exc:
            self._l20_thumb_chain_keypoints = None
            self._l20_thumb_chain_segment_vectors = None
            self._l20_thumb_chain_segment_lengths = None
            self.get_logger().warn(f"L20 extended thumb target overlay unavailable: {exc}")
        self._latest_keypoints: Optional[np.ndarray] = None
        self._latest_frame_keypoints: Optional[np.ndarray] = None
        self._latest_four_finger_command: Optional[np.ndarray] = None
        self._latest_native_manus_keypoints: Optional[np.ndarray] = None
        # Keep the optimizer's temporal prior aligned with the final hybrid
        # pose that MuJoCo displays (IK + Ergonomics + byte inversion).
        self._last_fused_qpos: Optional[np.ndarray] = None
        self._overlay_native_manus_keypoints: Optional[np.ndarray] = None
        self._overlay_keypoints: Optional[np.ndarray] = None
        self._overlay_scaled_keypoints: Optional[np.ndarray] = None
        self._overlay_scaled_thumb_keypoints: Optional[np.ndarray] = None
        self._overlay_robot_keypoints: Optional[np.ndarray] = None
        self._overlay_native_target_keypoints: Optional[np.ndarray] = None
        self._overlay_native_robot_keypoints: Optional[np.ndarray] = None
        self._last_error_log_time = 0.0

        qos = get_default_qos()
        self.create_subscription(ManusGlove, "/manus_glove_0", self._on_manus, qos)
        self.create_subscription(ManusGlove, "/manus_glove_1", self._on_manus, qos)
        self._landmarks_pub = self.create_publisher(Float32MultiArray, landmarks_topic, qos)
        self._joint_state_pub = self.create_publisher(
            JointState, f"/l20/{side}/sim_joint_states", qos
        )
        self._sim_command_pub = (
            self.create_publisher(UInt8MultiArray, sim_command_topic, qos)
            if sim_command_topic
            else None
        )
        # A ROS timer keeps headless bag-replay diagnostics on the exact same
        # retargeting path as the interactive viewer.
        self.create_timer(1.0 / SIMULATION_RATE_HZ, self.step)
        self.get_logger().info(
            f"MuJoCo simulation ready: side={side}, nq={self._model.nq}, "
            f"Wuji independent_qpos={len(self._retargeter.optimizer.robot.dof_joint_names)}, "
            f"filter_alpha={filter_alpha:.2f}, "
            f"four_finger_ergonomics={'enabled' if self._four_finger else 'disabled'}, "
            f"ergonomics_fingers={self._ergonomics_fingers if self._four_finger else 'disabled'}, "
            f"wuji_keypoint_layout={self._retargeter.optimizer.keypoint_layout}, "
            f"thumb_sim_mode={self._thumb_sim_mode}"
        )

    def _on_manus(self, msg) -> None:
        if str(msg.side).lower() != self._side:
            return
        try:
            raw_nodes = list(msg.raw_nodes)
            keypoints = manus_raw_nodes_to_mediapipe(
                raw_nodes,
                transform=self._manus_transform,
                distal_mode=self._distal_mode,
                layout=self._manus_layout,
            )
            frame_keypoints = manus_raw_nodes_to_palm_frame_reference(
                raw_nodes,
                transform=self._manus_transform,
            )
            # Match the 21-point conversion exactly: the configured MANUS
            # basis conversion happens before Wuji estimates the palm frame.
            native_keypoints = manus_raw_nodes_to_native_manus(raw_nodes)
            native_keypoints = native_keypoints - native_keypoints[0:1]
            native_transform = TRANSFORMS.get(self._manus_transform)
            if native_transform is None:
                raise ValueError(f"unknown MANUS coordinate transform: {self._manus_transform!r}")
            native_keypoints = native_keypoints @ native_transform.T
            four_finger_command = None
            if self._four_finger is not None:
                ergonomics = {str(item.type): float(item.value) for item in msg.ergonomics if item.type}
                four_finger_command = self._four_finger.command(
                    ergonomics, root_gamma=self._root_gamma, tip_gamma=self._tip_gamma
                )
        except ValueError as exc:
            self._log_error(f"dropped invalid MANUS skeleton: {exc}")
            return

        landmarks = Float32MultiArray()
        landmarks.data = keypoints.astype(np.float32).reshape(-1).tolist()
        self._landmarks_pub.publish(landmarks)
        self._latest_keypoints = keypoints
        self._latest_frame_keypoints = frame_keypoints
        self._latest_native_manus_keypoints = native_keypoints
        self._latest_four_finger_command = four_finger_command

    def step(self) -> None:
        """Apply only the newest MANUS frame and keep the viewer responsive."""
        keypoints = self._latest_keypoints
        self._latest_keypoints = None
        frame_keypoints = self._latest_frame_keypoints
        self._latest_frame_keypoints = None
        native_keypoints = self._latest_native_manus_keypoints
        self._latest_native_manus_keypoints = None
        four_finger_command = self._latest_four_finger_command
        self._latest_four_finger_command = None
        if keypoints is None:
            return
        try:
            overlay_keypoints = self._retargeter.transform_keypoints(
                keypoints,
                frame_keypoints=frame_keypoints,
            )
            overlay_scaled_keypoints = self._geometry.full_hand_target_keypoints(overlay_keypoints)
            native_target_keypoints = None
            transformed_native_keypoints = None
            if self._manus_layout == "l20_native_25":
                transformed_native_keypoints = self._retargeter.transform_native_keypoints(
                    native_keypoints,
                    frame_keypoints=frame_keypoints,
                )
                native_target_keypoints = self._geometry.native_25_target_keypoints(
                    transformed_native_keypoints
                )
            # Drive the MuJoCo L20 with the same L20-length target skeleton
            # that is drawn as the cyan overlay.
            if native_target_keypoints is None:
                qpos = self._retargeter.optimizer.solve(
                    overlay_scaled_keypoints,
                    last_qpos=self._last_fused_qpos,
                )
            else:
                qpos = self._retargeter.optimizer.solve_native25(
                    overlay_scaled_keypoints,
                    native_target_keypoints,
                    last_qpos=self._last_fused_qpos,
                )
            qpos = self._retargeter.lp_filter.next(qpos)

            command = None
            if self._mapper is not None:
                command = self._mapper.command_from_qpos(qpos, self._command_qpos_indices)
            if self._four_finger is not None:
                if four_finger_command is None:
                    raise ValueError("MANUS frame has no usable four-finger Ergonomics data")
                command = apply_four_finger_slots(
                    command,
                    four_finger_command,
                    fingers=self._ergonomics_fingers,
                )

            if command is None:
                angle_qpos = qpos
                byte_qpos = qpos
            else:
                # Preserve the existing visualization: Wuji's continuous
                # thumb qpos plus Ergonomics-derived four-finger qpos.
                angle_qpos = self._qpos_from_l20_command(
                    qpos, command, include_thumb=False
                )
                # This is the pose representable by L20's 8-bit command
                # values, including byte quantization and configured limits.
                byte_qpos = self._qpos_from_l20_command(
                    qpos, command, include_thumb=True
                )
                self._publish_sim_command(command)

            self._last_fused_qpos = np.asarray(byte_qpos, dtype=np.float64).copy()

            if self._thumb_sim_mode == "l20_bytes":
                simulated_qpos = byte_qpos
                comparison_qpos = byte_qpos
            else:
                simulated_qpos = angle_qpos
                comparison_qpos = (
                    byte_qpos if self._thumb_sim_mode == "compare" else angle_qpos
                )
            self._write_mujoco_qpos(simulated_qpos)
            mujoco.mj_forward(self._model, self._data)
            # The extended cyan thumb is a diagnostic overlay of the actual
            # solved L20 mechanism. Read its current FK after mimic joints have
            # been applied, so every cyan point coincides with the L20 model.
            overlay_scaled_thumb_keypoints = self._l20_thumb_fk_keypoints(simulated_qpos)
            self._overlay_keypoints = overlay_keypoints
            if self._manus_layout == "l20_native_25":
                self._overlay_native_manus_keypoints = transformed_native_keypoints
                self._overlay_native_target_keypoints = native_target_keypoints
                native_link_naming = dict(
                    self._retargeter.config["optimizer"]["link_naming"]
                )
                native_link_naming["flex_link_naming"] = self._retargeter.config[
                    "optimizer"
                ].get("flex_link_naming", {})
                self._overlay_native_robot_keypoints = native_l20_keypoints_from_fk(
                    self._retargeter.optimizer.robot,
                    native_link_naming,
                    comparison_qpos,
                )
            else:
                native_long_overlay = scale_native_manus_long_fingers(
                    native_keypoints,
                    self._native_long_finger_chain_lengths,
                )
                native_long_overlay[1:5] = np.nan
                self._overlay_native_manus_keypoints = native_long_overlay
                self._overlay_native_target_keypoints = None
                self._overlay_native_robot_keypoints = None
            scaled_thumb_overlay = overlay_scaled_keypoints.copy()
            scaled_thumb_overlay[5:] = np.nan
            self._overlay_scaled_keypoints = scaled_thumb_overlay
            self._overlay_scaled_thumb_keypoints = overlay_scaled_thumb_keypoints
            self._overlay_robot_keypoints = self._robot_keypoints_from_fk(comparison_qpos)
            self._publish_joint_state()
        except Exception as exc:
            self._log_error(f"retargeting frame dropped: {exc}")

    def _write_mujoco_qpos(self, qpos: np.ndarray) -> None:
        values = np.asarray(qpos, dtype=np.float64)
        if values.ndim != 1 or not np.isfinite(values).all():
            raise ValueError(f"Wuji qpos must be a finite vector, got {values.shape}")
        for joint_id, joint_name in enumerate(self._joint_names):
            source_name, multiplier, offset = self._mimic.get(
                joint_name, (joint_name, 1.0, 0.0)
            )
            source_index = self._pin_qpos_indices[source_name]
            self._data.qpos[self._model.jnt_qposadr[joint_id]] = (
                values[source_index] * multiplier + offset
            )

    def _qpos_from_l20_command(
        self,
        wuji_qpos: np.ndarray,
        command: np.ndarray,
        *,
        include_thumb: bool,
    ) -> np.ndarray:
        """Invert L20 command bytes into the MuJoCo independent qpos vector.

        With ``include_thumb=False``, this preserves the continuous Wuji thumb
        behavior and reconstructs the final long-finger command bytes. Those
        bytes contain IK for index/middle and Ergonomics for ring/pinky.
        With ``include_thumb=True``, every mapped L20 joint is reconstructed
        from its actual 8-bit command value for a hardware-faithful preview.
        """
        if self._mapper is None:
            return np.asarray(wuji_qpos, dtype=np.float64)
        result = np.asarray(wuji_qpos, dtype=np.float64).copy()
        targets = self._mapper.qpos_targets_from_command(command)
        slot_indices = range(len(self._mapper.slots)) if include_thumb else LONG_FINGER_SLOTS
        for slot_index in slot_indices:
            joint_name = self._mapper.slots[slot_index].get("joint")
            if joint_name is None:
                continue
            target = targets[joint_name]
            result[self._command_qpos_indices[joint_name]] = target
        return result

    def _publish_sim_command(self, command: np.ndarray) -> None:
        if self._sim_command_pub is None:
            return
        message = UInt8MultiArray()
        message.data = [int(value) for value in command]
        self._sim_command_pub.publish(message)

    def draw_overlay(self, scene) -> None:
        """Overlay MANUS/Wuji target landmarks and L20 FK in one wrist frame."""
        if self._skeleton_drawer is not None:
            self._skeleton_drawer.draw(
                scene,
                native_manus_kp=self._overlay_native_manus_keypoints,
                mediapipe_kp=(
                    None if self._manus_layout == "l20_native_25" else self._overlay_keypoints
                ),
                scaled_kp=self._overlay_scaled_keypoints,
                scaled_thumb_kp=self._overlay_scaled_thumb_keypoints,
                robot_keypoints=self._overlay_robot_keypoints,
                native_target_kp=self._overlay_native_target_keypoints,
                robot_native_kp=self._overlay_native_robot_keypoints,
            )

    def _full_hand_target_keypoints(
        self,
        keypoints: np.ndarray,
    ) -> np.ndarray:
        """Visualize MANUS bend directions rebuilt with fixed L20 segment lengths."""
        source = np.asarray(keypoints, dtype=np.float64)
        target = source.copy()
        for finger_index in range(5):
            start = 1 + 4 * finger_index
            # Anchor the finger root at the L20 neutral pose instead of letting
            # the MANUS wrist-to-root vector drift the whole chain outward.
            target[start] = self._l20_neutral_keypoints[start]
            target_previous = target[start].copy()
            input_indices = (start, start + 1, start + 2, start + 3)
            for segment_index, (from_index, to_index) in enumerate(
                zip(input_indices[:-1], input_indices[1:]), start=1
            ):
                direction = self._direction_or_fallback(
                    source[to_index] - source[from_index],
                    finger_index,
                    segment_index,
                )
                target[to_index] = (
                    target_previous
                    + direction * self._l20_target_segment_lengths[finger_index, segment_index]
                )
                target_previous = target[to_index]
        return target

    def _l20_thumb_fk_keypoints(self, qpos: np.ndarray) -> Optional[np.ndarray]:
        """Return the current L20 thumb mechanism in the wrist-relative frame."""
        if (
            self._l20_thumb_chain_keypoints is None
            or self._l20_thumb_chain_segment_vectors is None
            or self._l20_thumb_chain_segment_lengths is None
        ):
            return None

        points, _, _ = self._l20_thumb_chain_geometry(qpos)
        return points - points[0:1]

    def _direction_or_fallback(
        self,
        vector: np.ndarray,
        finger_index: int,
        segment_index: int,
    ) -> np.ndarray:
        norm = np.linalg.norm(vector)
        if norm <= 1e-8:
            return self._l20_target_segment_directions[finger_index, segment_index]
        return vector / norm

    @staticmethod
    def _direction_or_vector_fallback(
        vector: np.ndarray,
        fallback_vector: np.ndarray,
    ) -> np.ndarray:
        norm = np.linalg.norm(vector)
        if norm > 1e-8:
            return vector / norm
        fallback_norm = np.linalg.norm(fallback_vector)
        if fallback_norm <= 1e-8:
            return np.array([0.0, 0.0, 1.0], dtype=np.float64)
        return fallback_vector / fallback_norm

    @staticmethod
    def _rotation_between_vectors(
        from_vector: np.ndarray,
        to_vector: np.ndarray,
    ) -> np.ndarray:
        from_norm = np.linalg.norm(from_vector)
        to_norm = np.linalg.norm(to_vector)
        if from_norm <= 1e-8 or to_norm <= 1e-8:
            return np.eye(3, dtype=np.float64)

        source = from_vector / from_norm
        target = to_vector / to_norm
        dot = float(np.clip(np.dot(source, target), -1.0, 1.0))
        if dot > 0.999999:
            return np.eye(3, dtype=np.float64)

        if dot < -0.999999:
            axis = np.cross(source, np.array([1.0, 0.0, 0.0], dtype=np.float64))
            if np.linalg.norm(axis) <= 1e-8:
                axis = np.cross(source, np.array([0.0, 1.0, 0.0], dtype=np.float64))
            axis = axis / np.linalg.norm(axis)
            k = np.array(
                [
                    [0.0, -axis[2], axis[1]],
                    [axis[2], 0.0, -axis[0]],
                    [-axis[1], axis[0], 0.0],
                ],
                dtype=np.float64,
            )
            return np.eye(3, dtype=np.float64) + 2.0 * (k @ k)

        axis = np.cross(source, target)
        s = np.linalg.norm(axis)
        k = np.array(
            [
                [0.0, -axis[2], axis[1]],
                [axis[2], 0.0, -axis[0]],
                [-axis[1], axis[0], 0.0],
            ],
            dtype=np.float64,
        )
        return np.eye(3, dtype=np.float64) + k + k @ k * ((1.0 - dot) / (s * s))

    def _l20_target_segment_geometry(self) -> tuple[np.ndarray, np.ndarray]:
        """Return L20 wrist-to-tip segment lengths and neutral fallback directions."""
        neutral_qpos = np.zeros(self._retargeter.optimizer.robot.model.nq, dtype=np.float64)
        points = self._robot_keypoints_from_fk(neutral_qpos)
        lengths = np.empty((5, 4), dtype=np.float64)
        directions = np.empty((5, 4, 3), dtype=np.float64)
        for finger_index in range(5):
            start = 1 + 4 * finger_index
            chain_indices = (0, start, start + 1, start + 2, start + 3)
            for segment_index, (from_index, to_index) in enumerate(
                zip(chain_indices[:-1], chain_indices[1:])
            ):
                vector = points[to_index] - points[from_index]
                length = np.linalg.norm(vector)
                if length <= 1e-8:
                    raise ValueError(
                        "L20 target segment length is degenerate: "
                        f"finger={finger_index}, segment={segment_index}"
                    )
                lengths[finger_index, segment_index] = length
                directions[finger_index, segment_index] = vector / length
        return lengths, directions

    def _l20_thumb_chain_geometry(
        self,
        qpos: Optional[np.ndarray] = None,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Return L20 thumb points, segment vectors, and lengths for ``qpos``."""
        robot = self._retargeter.optimizer.robot
        values = (
            np.zeros(robot.model.nq, dtype=np.float64)
            if qpos is None
            else np.asarray(qpos, dtype=np.float64)
        )
        robot.compute_forward_kinematics(values)

        names = self._retargeter.config["optimizer"]["link_naming"]
        prefix = names.get("prefix", "")
        fingers = names["fingers"]
        thumb_name = fingers[0]

        link_chain = [
            prefix + names["palm"],
            self._first_existing_robot_link(
                prefix,
                "thumb_metacarpals_base1",
                self._link_name_for_role(names, "link1", 0, thumb_name),
            ),
            self._first_existing_robot_link(prefix, "thumb_metacarpals_base2"),
            self._first_existing_robot_link(prefix, "thumb_metacarpals"),
            self._first_existing_robot_link(
                prefix,
                self._link_name_for_role(names, "pip", 0, thumb_name),
                "thumb_middle",
                "thumb_proximal",
            ),
            self._first_existing_robot_link(
                prefix,
                self._link_name_for_role(names, "dip", 0, thumb_name),
                "thumb_distal",
            ),
            self._first_existing_robot_link(
                prefix,
                self._link_name_for_role(names, "tip", 0, thumb_name),
                "thumb_tip",
            ),
        ]

        points = np.empty((len(link_chain), 3), dtype=np.float64)
        for index, link_name in enumerate(link_chain):
            points[index] = robot.get_link_pose(robot.get_link_index(link_name))[:3, 3]

        vectors = points[1:] - points[:-1]
        lengths = np.linalg.norm(vectors, axis=1)
        if np.any(lengths <= 1e-8):
            raise ValueError(
                "L20 full thumb chain contains a degenerate segment: "
                f"links={link_chain}, lengths={lengths.tolist()}"
            )
        return points, vectors, lengths

    def _first_existing_robot_link(self, prefix: str, *candidates: str) -> str:
        robot = self._retargeter.optimizer.robot
        seen: set[str] = set()
        for candidate in candidates:
            if not candidate:
                continue
            link_name = candidate if candidate.startswith(prefix) else prefix + candidate
            if link_name in seen:
                continue
            seen.add(link_name)
            try:
                robot.get_link_index(link_name)
            except Exception:
                continue
            return link_name
        raise ValueError(f"none of the candidate L20 thumb links exist: {list(candidates)}")

    def _robot_keypoints_from_fk(self, qpos: np.ndarray) -> np.ndarray:
        """Return L20 FK landmarks in Wuji's standard 21-point layout."""
        robot = self._retargeter.optimizer.robot
        robot.compute_forward_kinematics(qpos)
        names = self._retargeter.config["optimizer"]["link_naming"]
        prefix = names.get("prefix", "")
        points = np.empty((21, 3), dtype=np.float64)
        points[0] = robot.get_link_pose(robot.get_link_index(prefix + names["palm"]))[:3, 3]
        for finger_index, finger in enumerate(names["fingers"]):
            start = 1 + 4 * finger_index
            # The L20 engineering chain is root/CMC, MCP, PIP, TIP. The
            # metacarpals frame is the fixed root anchor; the distal frame is
            # omitted from the four-point target because it mimics PIP.
            roles = ("link1", "pip", "dip", "tip")
            for point_offset, role in enumerate(roles):
                link_name = prefix + self._link_name_for_role(
                    names,
                    role,
                    finger_index,
                    finger,
                )
                points[start + point_offset] = robot.get_link_pose(
                    robot.get_link_index(link_name)
                )[:3, 3]
        return points

    @staticmethod
    def _link_name_for_role(
        names: dict,
        role: str,
        finger_index: int,
        finger: str,
    ) -> str:
        value = names[role]
        if isinstance(value, (list, tuple)):
            value = value[finger_index]
        return value.format(finger=finger)

    def _joint_names_in_qpos_order(self) -> list[str]:
        names: list[str] = []
        for joint_id in range(self._model.njnt):
            if self._model.jnt_type[joint_id] != mujoco.mjtJoint.mjJNT_HINGE:
                continue
            name = mujoco.mj_id2name(self._model, mujoco.mjtObj.mjOBJ_JOINT, joint_id)
            if name is None:
                raise ValueError(f"MuJoCo joint {joint_id} has no name")
            names.append(name)
        if len(names) != self._model.nq:
            raise ValueError("L20 simulation expects one qpos per named hinge joint")
        return names

    @staticmethod
    def _read_mimic_joints(urdf_path: str) -> dict[str, tuple[str, float, float]]:
        root = ET.parse(urdf_path).getroot()
        mimic: dict[str, tuple[str, float, float]] = {}
        for joint in root.findall("joint"):
            tag = joint.find("mimic")
            if tag is None:
                continue
            name = joint.get("name")
            source = tag.get("joint")
            if not name or not source:
                raise ValueError("URDF mimic joint is missing a joint name")
            mimic[name] = (
                source,
                float(tag.get("multiplier", "1.0")),
                float(tag.get("offset", "0.0")),
            )
        return mimic

    def _publish_joint_state(self) -> None:
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = self._joint_names
        message.position = [
            float(self._data.qpos[self._model.jnt_qposadr[joint_id]])
            for joint_id in range(self._model.njnt)
            if self._model.jnt_type[joint_id] == mujoco.mjtJoint.mjJNT_HINGE
        ]
        self._joint_state_pub.publish(message)

    def _log_error(self, message: str) -> None:
        now = time.monotonic()
        if now - self._last_error_log_time >= 1.0:
            self._last_error_log_time = now
            self.get_logger().warn(message)


def _default_config(filename: str) -> str:
    path = get_package_config_path("controller", filename)
    if path is None or not path.exists():
        raise RuntimeError(f"Cannot find installed controller config {filename!r}")
    return str(path)


def _parse_args(argv: Optional[list[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="MANUS -> Wuji -> L20 MuJoCo simulation")
    parser.add_argument("--side", required=True, choices=("left", "right"))
    parser.add_argument("--retarget-config")
    parser.add_argument("--command-config")
    parser.add_argument("--urdf", required=True)
    parser.add_argument("--landmarks-topic")
    parser.add_argument("--manus-transform", default="manus_legacy_wuji")
    parser.add_argument("--distal-mode", default="dip", choices=("dip", "ip"))
    parser.add_argument(
        "--manus-layout",
        default="l20_root_mcp",
        choices=("landmark", "metaglove_pro", "l20_root_mcp", "l20_cmc_mcp", "l20_native_25"),
    )
    parser.add_argument(
        "--filter-alpha",
        type=float,
        default=1.0,
        help="L20 FK low-pass coefficient for visualization; 1.0 disables filtering.",
    )
    parser.add_argument("--frame", default="body", choices=tuple(FRAME_TYPES))
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--finger-flexion-calibration")
    parser.add_argument("--finger-yaw-calibration")
    parser.add_argument("--root-gamma", type=float, default=1.0)
    parser.add_argument("--tip-gamma", type=float, default=1.0)
    parser.add_argument(
        "--ergonomics-fingers",
        default=",".join(DEFAULT_ERGONOMICS_FINGERS),
        help="Comma-separated long fingers overridden by Ergonomics; empty keeps Wuji IK",
    )
    parser.add_argument(
        "--thumb-sim-mode",
        choices=("angles", "l20_bytes", "compare"),
        default="angles",
        help=(
            "angles keeps Wuji's continuous thumb qpos; l20_bytes reconstructs "
            "the thumb from L20 bytes; compare overlays both paths."
        ),
    )
    parser.add_argument(
        "--sim-command-topic",
        help="Optional diagnostic topic for raw hybrid L20 bytes. Never drives hardware.",
    )
    return parser.parse_args(argv)


def main(argv: Optional[list[str]] = None) -> None:
    program_name = sys.argv[0] if sys.argv else "manus_l20_mujoco_sim"
    raw_argv = sys.argv if argv is None else [program_name, *argv]
    args = _parse_args(remove_ros_args(raw_argv)[1:])
    retarget_config = args.retarget_config or _default_config(
        f"retarget_manus_l20_{args.side}.yaml"
    )
    command_config = args.command_config
    urdf_path = str(Path(args.urdf).expanduser().resolve())
    for path in (
        retarget_config,
        command_config,
        args.finger_flexion_calibration,
        args.finger_yaw_calibration,
    ):
        if path is not None and not Path(path).expanduser().exists():
            raise FileNotFoundError(f"configuration file not found: {path}")
    if not Path(urdf_path).exists():
        raise FileNotFoundError(f"L20 URDF not found: {urdf_path}")

    rclpy.init(args=raw_argv)
    node = ManusL20MujocoSim(
        side=args.side,
        retarget_config=str(Path(retarget_config).expanduser()),
        urdf_path=urdf_path,
        landmarks_topic=args.landmarks_topic or f"/manus/{args.side}/mediapipe_landmarks",
        manus_transform=args.manus_transform,
        distal_mode=args.distal_mode,
        manus_layout=args.manus_layout,
        filter_alpha=args.filter_alpha,
        command_config=str(Path(command_config).expanduser()) if command_config else None,
        finger_flexion_calibration=args.finger_flexion_calibration,
        finger_yaw_calibration=args.finger_yaw_calibration,
        root_gamma=args.root_gamma,
        tip_gamma=args.tip_gamma,
        ergonomics_fingers=parse_ergonomics_fingers(args.ergonomics_fingers),
        sim_command_topic=args.sim_command_topic,
        thumb_sim_mode=args.thumb_sim_mode,
    )
    try:
        if args.headless:
            rclpy.spin(node)
        else:
            with mujoco.viewer.launch_passive(node._model, node._data) as viewer:
                viewer.cam.azimuth = 180.0
                viewer.cam.elevation = -20.0
                viewer.cam.distance = 0.45
                viewer.cam.lookat[:] = [0.0, 0.0, 0.08]
                viewer.opt.frame = FRAME_TYPES[args.frame]
                while rclpy.ok() and viewer.is_running():
                    rclpy.spin_once(node, timeout_sec=0.0)
                    node.draw_overlay(viewer.user_scn)
                    viewer.sync()
                    time.sleep(1.0 / 60.0)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":  # pragma: no cover
    main()
