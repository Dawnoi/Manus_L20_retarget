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
from .l20_four_finger_ergonomics import (
    DEFAULT_ERGONOMICS_FINGERS,
    FourFingerErgonomics,
    apply_four_finger_slots,
    parse_ergonomics_fingers,
)
from .l20_sdk_layout import sdk_command_from_control_command
from .manus_landmarks import (
    TRANSFORMS,
    manus_raw_nodes_to_mediapipe,
    manus_raw_nodes_to_native_manus,
    manus_raw_nodes_to_palm_frame_reference,
)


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
        finger_flexion_calibration: Optional[str] = None,
        finger_yaw_calibration: Optional[str] = None,
        root_gamma: float = 1.0,
        tip_gamma: float = 1.0,
        ergonomics_fingers: tuple[str, ...] = DEFAULT_ERGONOMICS_FINGERS,
        command_limiter_enabled: bool = True,
        thumb_zero_calibration: Optional[str] = None,
        debug_thumb_command: bool = False,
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
        self._geometry = L20RetargetGeometry.from_retargeter(self._retargeter)
        self._mapper = L20CommandMapper.from_yaml(command_config)
        if thumb_zero_calibration:
            self._mapper.apply_thumb_zero_calibration(
                L20CommandMapper.load_thumb_zero_calibration(thumb_zero_calibration)
            )
        self._joint_qpos_indices = self._retargeter.optimizer.robot.qpos_indices_by_joint_name(
            self._mapper.required_joint_names()
        )
        self._thumb_joint_qpos_indices = tuple(
            self._joint_qpos_indices[self._mapper.slots[slot]["joint"]]
            for slot in (0, 5, 10, 15)
        )
        self._limiter = L20CommandRateLimiter(self._mapper)
        self._limiter.reset(self._mapper.safe_command)
        self._command_limiter_enabled = command_limiter_enabled
        self._debug_thumb_command = debug_thumb_command
        self._last_thumb_debug_time = 0.0
        self._ergonomics_fingers = parse_ergonomics_fingers(ergonomics_fingers)
        if self._ergonomics_fingers and bool(finger_flexion_calibration) != bool(finger_yaw_calibration):
            raise ValueError("both four-finger Ergonomics calibration files are required")
        self._four_finger = (
            FourFingerErgonomics.from_files(finger_flexion_calibration, finger_yaw_calibration)
            if self._ergonomics_fingers and finger_flexion_calibration else None
        )
        self._root_gamma = max(0.05, float(root_gamma))
        self._tip_gamma = max(0.05, float(tip_gamma))

        self._latest_keypoints: Optional[np.ndarray] = None
        self._latest_frame_keypoints: Optional[np.ndarray] = None
        self._latest_native_keypoints: Optional[np.ndarray] = None
        self._latest_four_finger_command: Optional[np.ndarray] = None
        # The temporal regularizer must follow the command that was actually
        # fused (IK + Ergonomics + optional safety filter), not the discarded
        # ring/pinky portion of the previous pure Wuji solve.
        self._last_fused_qpos: Optional[np.ndarray] = None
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
            f"command_limiter={'enabled' if command_limiter_enabled else 'disabled'}, "
            f"ergonomics_fingers={self._ergonomics_fingers if self._four_finger else 'disabled'}, "
            f"wuji_keypoint_layout={self._retargeter.optimizer.keypoint_layout}, "
            f"retarget_config={retarget_config}, command_config={command_config}"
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
            # Palm-frame estimation must use native MCP references even when
            # the selected IK layout replaces 21-point slots with PIP/IP.
            frame_keypoints = manus_raw_nodes_to_palm_frame_reference(
                raw_nodes,
                transform=self._manus_transform,
            )
            native_keypoints = None
            if self._manus_layout == "l20_native_25":
                native_keypoints = manus_raw_nodes_to_native_manus(raw_nodes)
                native_keypoints = native_keypoints - native_keypoints[0:1]
                transform = TRANSFORMS.get(self._manus_transform)
                if transform is None:
                    raise ValueError(f"unknown MANUS coordinate transform: {self._manus_transform!r}")
                native_keypoints = native_keypoints @ transform.T
            four_finger_command = None
            if self._four_finger is not None:
                ergonomics = {str(item.type): float(item.value) for item in msg.ergonomics if item.type}
                four_finger_command = self._four_finger.command(
                    ergonomics, root_gamma=self._root_gamma, tip_gamma=self._tip_gamma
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
            self._latest_frame_keypoints = frame_keypoints
            self._latest_native_keypoints = native_keypoints
            self._latest_four_finger_command = four_finger_command
            self._last_input_time = time.monotonic()

    def _on_estop(self, msg: Bool) -> None:
        self._estop = bool(msg.data)
        if self._estop:
            self._retargeter.reset_filter()
            self._last_fused_qpos = None
            self.get_logger().warn("L20 software estop active; moving toward configured safe command")
        else:
            self.get_logger().info("L20 software estop released")

    def _on_timer(self) -> None:
        with self._input_lock:
            keypoints = self._latest_keypoints
            self._latest_keypoints = None
            frame_keypoints = self._latest_frame_keypoints
            self._latest_frame_keypoints = None
            native_keypoints = self._latest_native_keypoints
            self._latest_native_keypoints = None
            four_finger_command = self._latest_four_finger_command
            self._latest_four_finger_command = None
            last_input_time = self._last_input_time

        if self._estop:
            self._publish_limited(self._mapper.safe_command)
            return

        if keypoints is not None:
            self._watchdog_active = False
            try:
                transformed = self._retargeter.transform_keypoints(
                    keypoints,
                    frame_keypoints=frame_keypoints,
                )
                target_keypoints = self._geometry.full_hand_target_keypoints(transformed)
                if self._manus_layout == "l20_native_25":
                    if native_keypoints is None:
                        raise ValueError("MANUS frame has no native 25-point skeleton")
                    native_transformed = self._retargeter.transform_native_keypoints(
                        native_keypoints,
                        frame_keypoints=frame_keypoints,
                    )
                    native_target = self._geometry.native_25_target_keypoints(native_transformed)
                    qpos = self._retargeter.optimizer.solve_native25(
                        target_keypoints,
                        native_target,
                        last_qpos=self._last_fused_qpos,
                    )
                else:
                    qpos = self._retargeter.optimizer.solve(
                        target_keypoints,
                        last_qpos=self._last_fused_qpos,
                    )
                qpos = self._retargeter.lp_filter.next(qpos)
                command = self._mapper.command_from_qpos(qpos, self._joint_qpos_indices)
                if self._four_finger is not None:
                    if four_finger_command is None:
                        raise ValueError("MANUS frame has no usable four-finger Ergonomics data")
                    command = apply_four_finger_slots(
                        command,
                        four_finger_command,
                        fingers=self._ergonomics_fingers,
                    )
                self._log_thumb_command(qpos, command)
            except Exception as exc:  # Retargeter errors must never publish stale motion.
                self._log_input_error(f"retargeting failed; frame dropped: {exc}")
                return
            published = self._publish_limited(command)
            self._last_fused_qpos = self._qpos_from_command(qpos, published)
            return

        if last_input_time is None:
            return
        if time.monotonic() - last_input_time > self._watchdog_timeout_sec:
            if not self._watchdog_active:
                self._watchdog_active = True
                self._retargeter.reset_filter()
                self._last_fused_qpos = None
                self.get_logger().warn(
                    "MANUS watchdog expired; moving toward configured L20 safe command"
                )
            # Continue rate-limited steps until the known safe command is
            # reached.  The L20 driver must additionally provide the physical
            # e-stop behavior required by the deployment.
            self._publish_limited(self._mapper.safe_command)

    def _publish_limited(self, command: np.ndarray) -> np.ndarray:
        limited = (
            self._limiter.apply(command)
            if self._command_limiter_enabled
            else np.asarray(command, dtype=np.uint8)
        )
        message = UInt8MultiArray()
        message.data = [int(value) for value in limited]
        self._command_pub.publish(message)
        return limited.copy()

    def _qpos_from_command(self, base_qpos: np.ndarray, command: np.ndarray) -> np.ndarray:
        """Reconstruct the final fused independent qpos for norm_delta."""
        result = np.asarray(base_qpos, dtype=np.float64).copy()
        targets = self._mapper.qpos_targets_from_command(command)
        for joint_name, qpos_index in self._joint_qpos_indices.items():
            target = targets.get(joint_name)
            if target is not None:
                result[qpos_index] = target
        return result

    def _log_thumb_command(self, qpos: np.ndarray, command: np.ndarray) -> None:
        """Print the solved thumb qpos and canonical bytes at a usable rate."""
        if not self._debug_thumb_command:
            return
        now = time.monotonic()
        if now - self._last_thumb_debug_time < 0.2:
            return
        self._last_thumb_debug_time = now
        pitch, roll, yaw, mcp = (
            float(qpos[index]) for index in self._thumb_joint_qpos_indices
        )
        sdk_command = sdk_command_from_control_command(command)
        self.get_logger().info(
            "thumb debug q(rad): "
            f"pitch={pitch:.3f} roll={roll:.3f} yaw={yaw:.3f} mcp={mcp:.3f}; "
            "canonical [0=pitch,5=roll,10=yaw,15=mcp]: "
            f"{int(command[0])}, {int(command[5])}, {int(command[10])}, {int(command[15])}; "
            "L20 SDK [0=pitch,10=roll,5=yaw,15=mcp]: "
            f"{int(sdk_command[0])}, {int(sdk_command[10])}, "
            f"{int(sdk_command[5])}, {int(sdk_command[15])}"
        )

    def _log_input_error(self, message: str) -> None:
        now = time.monotonic()
        if now - self._last_error_log_time >= 1.0:
            self._last_error_log_time = now
            self.get_logger().warn(message)

    def _report_landmark_contract(self, keypoints: np.ndarray) -> None:
        if self._reported_landmark_contract:
            return
        self._reported_landmark_contract = True
        # The root/MCP mode's virtual-root slot is not a native MCP.  The
        # CMC/MCP mode still uses the native index and middle MCP references
        # for this diagnostic, even though its IK chain starts at PIP.
        palm_indices = (18, 6) if self._manus_layout == "l20_root_mcp" else (17, 5)
        palm_width_m = float(np.linalg.norm(keypoints[palm_indices[0]] - keypoints[palm_indices[1]]))
        if self._manus_layout == "l20_root_mcp":
            long_contract = "root,MCP,PIP,TIP"
        elif self._manus_layout == "l20_cmc_mcp":
            long_contract = "PIP,IP,DIP,TIP (L20 CMC,MCP,PIP,TIP)"
        elif self._manus_layout == "l20_native_25":
            long_contract = "MCP,PIP,IP,DIP,TIP (native L20 metacarpals/proximal/middle/distal/tip)"
        else:
            long_contract = "MCP,PIP,DIP,TIP"
        contract = f"thumb=CMC,MCP,IP,TIP; long={long_contract}"
        self.get_logger().info(
            "MANUS 21-point contract: order=MediaPipe wrist/thumb/index/middle/ring/pinky, "
            f"layout={self._manus_layout}, chain={contract}, unit=meters, "
            f"first-frame palm_width={palm_width_m:.4f}m"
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
    parser.add_argument(
        "--manus-layout",
        default="l20_root_mcp",
        choices=("landmark", "metaglove_pro", "l20_root_mcp", "l20_cmc_mcp", "l20_native_25"),
    )
    parser.add_argument("--control-rate", type=float, default=DEFAULT_CONTROL_RATE_HZ)
    parser.add_argument("--watchdog-timeout", type=float, default=DEFAULT_WATCHDOG_TIMEOUT_SEC)
    parser.add_argument("--finger-flexion-calibration")
    parser.add_argument("--finger-yaw-calibration")
    parser.add_argument("--root-gamma", type=float, default=1.0)
    parser.add_argument("--tip-gamma", type=float, default=1.0)
    parser.add_argument(
        "--ergonomics-fingers",
        default=",".join(DEFAULT_ERGONOMICS_FINGERS),
        help="Comma-separated long fingers overridden by Ergonomics; empty keeps Wuji IK",
    )
    parser.add_argument("--disable-command-limiter", action="store_true")
    parser.add_argument("--thumb-zero-calibration")
    parser.add_argument("--debug-thumb-command", default="false")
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
    for path in (
        retarget_config,
        command_config,
        args.finger_flexion_calibration,
        args.finger_yaw_calibration,
        args.thumb_zero_calibration,
    ):
        if path is None:
            continue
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
        finger_flexion_calibration=args.finger_flexion_calibration,
        finger_yaw_calibration=args.finger_yaw_calibration,
        root_gamma=args.root_gamma,
        tip_gamma=args.tip_gamma,
        ergonomics_fingers=parse_ergonomics_fingers(args.ergonomics_fingers),
        command_limiter_enabled=not args.disable_command_limiter,
        thumb_zero_calibration=args.thumb_zero_calibration,
        debug_thumb_command=_parse_bool(args.debug_thumb_command, "--debug-thumb-command"),
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def _parse_bool(value: str, option: str) -> bool:
    normalized = str(value).strip().lower()
    if normalized in ("1", "true", "yes", "on"):
        return True
    if normalized in ("0", "false", "no", "off"):
        return False
    raise ValueError(f"{option} must be true or false, got {value!r}")
