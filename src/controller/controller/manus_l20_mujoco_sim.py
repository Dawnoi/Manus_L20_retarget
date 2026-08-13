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
from std_msgs.msg import Float32MultiArray

from .common import get_default_qos, get_package_config_path
from .manus_landmarks import (
    manus_raw_nodes_to_mediapipe,
    manus_raw_nodes_to_native_manus,
)


FRAME_TYPES = {
    "none": mujoco.mjtFrame.mjFRAME_NONE,
    "body": mujoco.mjtFrame.mjFRAME_BODY,
    "geom": mujoco.mjtFrame.mjFRAME_GEOM,
    "world": mujoco.mjtFrame.mjFRAME_WORLD,
}
SIMULATION_RATE_HZ = 60.0


class ManusL20MujocoSim(Node):
    """Run the existing Wuji retargeter against the L20 URDF in MuJoCo."""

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
        self._retargeter = Retargeter.from_yaml(retarget_config, side)
        self._model = mujoco.MjModel.from_xml_path(urdf_path)
        self._data = mujoco.MjData(self._model)
        try:
            self._skeleton_drawer = SkeletonDrawer(
                self._model,
                self._data,
                side,
                viz_config={
                    "native_manus": {
                        "enabled": True,
                        "color": [1.0, 0.9, 0.0, 0.90],
                        "line_color": [1.0, 0.9, 0.0, 0.85],
                        "point_size": 0.0045,
                        "line_width": 0.0025,
                        # MANUS native palm is rotated in-plane and mirrored
                        # relative to L20. This display-only reflection keeps
                        # the native skeleton visually comparable; IK input
                        # remains unchanged.
                        "rotation_xyz": [0.0, 0.0, 90.0],
                        "mirror": [1.0, -1.0, 1.0],
                    },
                    "mediapipe_input": {
                        # Orange is the exact Wuji palm-frame input. Keeping
                        # it visible distinguishes global-frame errors from
                        # the FullHand target / robot-FK residual.
                        "enabled": False,
                        "color": [1.0, 0.45, 0.0, 0.95],
                        "line_color": [1.0, 0.45, 0.0, 0.9],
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
        self._mimic = self._read_mimic_joints(urdf_path)
        (
            self._l20_target_segment_lengths,
            self._l20_target_segment_directions,
        ) = self._l20_target_segment_geometry()
        self._latest_keypoints: Optional[np.ndarray] = None
        self._latest_native_manus_keypoints: Optional[np.ndarray] = None
        self._overlay_native_manus_keypoints: Optional[np.ndarray] = None
        self._overlay_keypoints: Optional[np.ndarray] = None
        self._overlay_scaled_keypoints: Optional[np.ndarray] = None
        self._overlay_robot_keypoints: Optional[np.ndarray] = None
        self._last_error_log_time = 0.0

        qos = get_default_qos()
        self.create_subscription(ManusGlove, "/manus_glove_0", self._on_manus, qos)
        self.create_subscription(ManusGlove, "/manus_glove_1", self._on_manus, qos)
        self._landmarks_pub = self.create_publisher(Float32MultiArray, landmarks_topic, qos)
        self._joint_state_pub = self.create_publisher(
            JointState, f"/l20/{side}/sim_joint_states", qos
        )
        # A ROS timer keeps headless bag-replay diagnostics on the exact same
        # retargeting path as the interactive viewer.
        self.create_timer(1.0 / SIMULATION_RATE_HZ, self.step)
        self.get_logger().info(
            f"MuJoCo simulation ready: side={side}, nq={self._model.nq}, "
            f"Wuji independent_qpos={len(self._retargeter.optimizer.robot.dof_joint_names)}"
        )

    def _on_manus(self, msg) -> None:
        if str(msg.side).lower() != self._side:
            return
        try:
            keypoints = manus_raw_nodes_to_mediapipe(
                msg.raw_nodes,
                transform=self._manus_transform,
                distal_mode=self._distal_mode,
                layout=self._manus_layout,
            )
            native_raw_keypoints = manus_raw_nodes_to_native_manus(msg.raw_nodes)
            native_keypoints = native_raw_keypoints - native_raw_keypoints[0:1]
        except ValueError as exc:
            self._log_error(f"dropped invalid MANUS skeleton: {exc}")
            return

        landmarks = Float32MultiArray()
        landmarks.data = keypoints.astype(np.float32).reshape(-1).tolist()
        self._landmarks_pub.publish(landmarks)
        self._latest_keypoints = keypoints
        self._latest_native_manus_keypoints = native_keypoints

    def step(self) -> None:
        """Apply only the newest MANUS frame and keep the viewer responsive."""
        keypoints = self._latest_keypoints
        self._latest_keypoints = None
        native_keypoints = self._latest_native_manus_keypoints
        self._latest_native_manus_keypoints = None
        if keypoints is None:
            return
        try:
            overlay_keypoints = self._retargeter.transform_keypoints(keypoints)
            overlay_scaled_keypoints = self._full_hand_target_keypoints(overlay_keypoints)
            # Drive the MuJoCo L20 with the same L20-length target skeleton
            # that is drawn as the cyan overlay.
            qpos = self._retargeter.optimizer.solve(overlay_scaled_keypoints)
            qpos = self._retargeter.lp_filter.next(qpos)
            self._write_mujoco_qpos(qpos)
            mujoco.mj_forward(self._model, self._data)
            self._overlay_keypoints = overlay_keypoints
            self._overlay_native_manus_keypoints = native_keypoints
            self._overlay_scaled_keypoints = overlay_scaled_keypoints
            self._overlay_robot_keypoints = self._robot_keypoints_from_fk(qpos)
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

    def draw_overlay(self, scene) -> None:
        """Overlay MANUS/Wuji target landmarks and L20 FK in one wrist frame."""
        if self._skeleton_drawer is not None:
            self._skeleton_drawer.draw(
                scene,
                native_manus_kp=self._overlay_native_manus_keypoints,
                mediapipe_kp=self._overlay_keypoints,
                scaled_kp=self._overlay_scaled_keypoints,
                robot_keypoints=self._overlay_robot_keypoints,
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
            target[start] = source[0] + self._direction_or_fallback(
                source[start] - source[0],
                finger_index,
                0,
            ) * self._l20_target_segment_lengths[finger_index, 0]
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
            # Thumb is CMC/MCP/IP/TIP; long fingers are MCP/PIP/DIP/TIP.
            # The FK layer retains the mcp_roll/yaw child frame (metacarpals)
            # as its MCP definition. Cyan input offsets are handled upstream.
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
    parser.add_argument("--urdf", required=True)
    parser.add_argument("--landmarks-topic")
    parser.add_argument("--manus-transform", default="manus_legacy_wuji")
    parser.add_argument("--distal-mode", default="dip", choices=("dip", "ip"))
    parser.add_argument("--manus-layout", default="metaglove_pro", choices=("landmark", "metaglove_pro"))
    parser.add_argument("--frame", default="body", choices=tuple(FRAME_TYPES))
    parser.add_argument("--headless", action="store_true")
    return parser.parse_args(argv)


def main(argv: Optional[list[str]] = None) -> None:
    program_name = sys.argv[0] if sys.argv else "manus_l20_mujoco_sim"
    raw_argv = sys.argv if argv is None else [program_name, *argv]
    args = _parse_args(remove_ros_args(raw_argv)[1:])
    retarget_config = args.retarget_config or _default_config(
        f"retarget_manus_l20_{args.side}.yaml"
    )
    urdf_path = str(Path(args.urdf).expanduser().resolve())
    if not Path(retarget_config).expanduser().exists():
        raise FileNotFoundError(f"retarget configuration not found: {retarget_config}")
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
