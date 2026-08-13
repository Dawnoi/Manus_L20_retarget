"""MANUS glove to LinkerHand L20 controller using Wuji's Retargeter.

The data path stays short, but now makes the geometry step explicit:
MANUS raw_nodes -> semantic MediaPipe 21 points -> L20-shaped target skeleton
-> Wuji Retargeter -> L20 bytes.
"""
from __future__ import annotations

import argparse
import sys
import threading
import time
from pathlib import Path
from typing import Optional

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from std_msgs.msg import Bool, Float32MultiArray, UInt8MultiArray

from .common import get_default_qos, get_package_config_path
from .l20_geometry import L20RetargetGeometry
from .l20_command_mapper import L20CommandMapper, L20CommandRateLimiter
from .manus_landmarks import manus_raw_nodes_to_mediapipe


DEFAULT_CONTROL_RATE_HZ = 60.0
DEFAULT_WATCHDOG_TIMEOUT_SEC = 0.30


class ManusL20WujiNode(Node):
    """One L20 hand controlled by one independent Wuji retargeter instance."""

    def __init__(
        self,
        *,
        side: str,
        retarget_config: str,
        command_config: str,
        command_topic: str,
        landmarks_topic: str,
        manus_transform: str,
        distal_mode: str,
        manus_layout: str,
        control_rate_hz: float,
        watchdog_timeout_sec: float,
        estop_topic: str,
    ) -> None:
        super().__init__(f"manus_l20_wuji_{side}")
        if side not in ("left", "right"):
            raise ValueError(f"side must be 'left' or 'right', got {side!r}")
        if control_rate_hz <= 0.0:
            raise ValueError("control_rate_hz must be > 0")
        if watchdog_timeout_sec <= 0.0:
            raise ValueError("watchdog_timeout_sec must be > 0")

        # Importing here makes the pure MANUS/L20 mapping modules testable on a
        # host that has no Pinocchio/retargeter installation.
        from wuji_retargeting import Retargeter
        from manus_ros2_msgs.msg import ManusGlove

        self._side = side
        self._manus_transform = manus_transform
        self._distal_mode = distal_mode
        self._manus_layout = manus_layout
        self._watchdog_timeout_sec = watchdog_timeout_sec
        self._retargeter = Retargeter.from_yaml(retarget_config, side)
        self._geometry = L20RetargetGeometry.from_retargeter(self._retargeter)
        self._mapper = L20CommandMapper.from_yaml(command_config)
        self._joint_qpos_indices = self._retargeter.optimizer.robot.qpos_indices_by_joint_name(
            self._mapper.required_joint_names()
        )
        self._limiter = L20CommandRateLimiter(self._mapper)
        self._limiter.reset(self._mapper.safe_command)

        self._latest_keypoints: Optional[np.ndarray] = None
        self._last_input_time: Optional[float] = None
        self._input_lock = threading.Lock()
        self._estop = False
        self._watchdog_active = False
        self._last_error_log_time = 0.0
        self._reported_landmark_contract = False

        qos = get_default_qos()
        self._command_pub = self.create_publisher(UInt8MultiArray, command_topic, qos)
        self._landmarks_pub = self.create_publisher(Float32MultiArray, landmarks_topic, qos)
        self.create_subscription(ManusGlove, "/manus_glove_0", self._on_manus, qos)
        self.create_subscription(ManusGlove, "/manus_glove_1", self._on_manus, qos)
        self.create_subscription(Bool, estop_topic, self._on_estop, qos)
        self.create_timer(1.0 / control_rate_hz, self._on_timer)

        self.get_logger().info(
            f"MANUS -> geometry retarget -> Wuji Retargeter -> L20 ready: side={side}, "
            f"command_topic={command_topic}, landmarks_topic={landmarks_topic}, "
            f"rate={control_rate_hz:.1f}Hz, "
            f"retarget_config={retarget_config}, command_config={command_config}"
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
        except ValueError as exc:
            self._log_input_error(f"dropped invalid MANUS skeleton: {exc}")
            return

        landmark_message = Float32MultiArray()
        landmark_message.data = keypoints.astype(np.float32).reshape(-1).tolist()
        self._landmarks_pub.publish(landmark_message)
        self._report_landmark_contract(keypoints)

        with self._input_lock:
            # Keep only the newest full skeleton.  Retargeting stale samples
            # increases latency without improving the control signal.
            self._latest_keypoints = keypoints
            self._last_input_time = time.monotonic()

    def _on_estop(self, msg: Bool) -> None:
        self._estop = bool(msg.data)
        if self._estop:
            self._retargeter.reset_filter()
            self.get_logger().warn("L20 software estop active; moving toward configured safe command")
        else:
            self.get_logger().info("L20 software estop released")

    def _on_timer(self) -> None:
        with self._input_lock:
            keypoints = self._latest_keypoints
            self._latest_keypoints = None
            last_input_time = self._last_input_time

        if self._estop:
            self._publish_limited(self._mapper.safe_command)
            return

        if keypoints is not None:
            self._watchdog_active = False
            try:
                transformed = self._retargeter.transform_keypoints(keypoints)
                target_keypoints = self._geometry.full_hand_target_keypoints(transformed)
                qpos = self._retargeter.optimizer.solve(target_keypoints)
                qpos = self._retargeter.lp_filter.next(qpos)
                command = self._mapper.command_from_qpos(qpos, self._joint_qpos_indices)
            except Exception as exc:  # Retargeter errors must never publish stale motion.
                self._log_input_error(f"retargeting failed; frame dropped: {exc}")
                return
            self._publish_limited(command)
            return

        if last_input_time is None:
            return
        if time.monotonic() - last_input_time > self._watchdog_timeout_sec:
            if not self._watchdog_active:
                self._watchdog_active = True
                self._retargeter.reset_filter()
                self.get_logger().warn(
                    "MANUS watchdog expired; moving toward configured L20 safe command"
                )
            # Continue rate-limited steps until the known safe command is
            # reached.  The L20 driver must additionally provide the physical
            # e-stop behavior required by the deployment.
            self._publish_limited(self._mapper.safe_command)

    def _publish_limited(self, command: np.ndarray) -> None:
        limited = self._limiter.apply(command)
        message = UInt8MultiArray()
        message.data = [int(value) for value in limited]
        self._command_pub.publish(message)

    def _log_input_error(self, message: str) -> None:
        now = time.monotonic()
        if now - self._last_error_log_time >= 1.0:
            self._last_error_log_time = now
            self.get_logger().warn(message)

    def _report_landmark_contract(self, keypoints: np.ndarray) -> None:
        if self._reported_landmark_contract:
            return
        self._reported_landmark_contract = True
        palm_width_m = float(np.linalg.norm(keypoints[17] - keypoints[5]))
        self.get_logger().info(
            "MANUS 21-point contract: order=MediaPipe wrist/thumb/index/middle/ring/pinky, "
            f"unit=meters, first-frame palm_width={palm_width_m:.4f}m"
        )
        if not 0.015 <= palm_width_m <= 0.20:
            self.get_logger().warn(
                "MANUS palm width is outside the expected meter-scale range; "
                "verify SDK units and --manus-transform before enabling the L20 driver"
            )


def _default_config(filename: str) -> str:
    path = get_package_config_path("controller", filename)
    if path is None or not path.exists():
        raise RuntimeError(
            f"Cannot find installed controller config {filename!r}; pass an explicit path."
        )
    return str(path)


def _parse_args(argv: Optional[list[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="MANUS -> Wuji Retargeter -> LinkerHand L20")
    parser.add_argument("--side", required=True, choices=("left", "right"))
    parser.add_argument("--retarget-config")
    parser.add_argument("--command-config")
    parser.add_argument("--command-topic", default="/l20/command")
    parser.add_argument("--landmarks-topic")
    parser.add_argument("--estop-topic", default="/l20/estop")
    parser.add_argument("--manus-transform", default="manus_legacy_wuji")
    parser.add_argument("--distal-mode", default="dip", choices=("dip", "ip"))
    parser.add_argument("--manus-layout", default="metaglove_pro", choices=("landmark", "metaglove_pro"))
    parser.add_argument("--control-rate", type=float, default=DEFAULT_CONTROL_RATE_HZ)
    parser.add_argument("--watchdog-timeout", type=float, default=DEFAULT_WATCHDOG_TIMEOUT_SEC)
    return parser.parse_args(argv)


def main(argv: Optional[list[str]] = None) -> None:
    program_name = sys.argv[0] if sys.argv else "manus_l20_wuji_controller"
    raw_argv = sys.argv if argv is None else [program_name, *argv]
    args = _parse_args(remove_ros_args(raw_argv)[1:])
    retarget_config = args.retarget_config or _default_config(
        f"retarget_manus_l20_{args.side}.yaml"
    )
    command_config = args.command_config or _default_config(
        f"l20_command_{args.side}.yaml"
    )
    landmarks_topic = args.landmarks_topic or f"/manus/{args.side}/mediapipe_landmarks"
    for path in (retarget_config, command_config):
        if not Path(path).expanduser().exists():
            raise FileNotFoundError(f"configuration file not found: {path}")

    rclpy.init(args=raw_argv)
    node = ManusL20WujiNode(
        side=args.side,
        retarget_config=str(Path(retarget_config).expanduser()),
        command_config=str(Path(command_config).expanduser()),
        command_topic=args.command_topic,
        landmarks_topic=landmarks_topic,
        manus_transform=args.manus_transform,
        distal_mode=args.distal_mode,
        manus_layout=args.manus_layout,
        control_rate_hz=args.control_rate,
        watchdog_timeout_sec=args.watchdog_timeout,
        estop_topic=args.estop_topic,
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
