"""Interactive, thumb-only L20 zero calibration publisher."""
from __future__ import annotations

import argparse
import sys
import threading
import time
from pathlib import Path
from typing import Optional

import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from std_msgs.msg import UInt8MultiArray

from .common import get_default_qos, get_package_config_path
from .l20_command_mapper import L20CommandMapper, THUMB_SLOTS


DEFAULT_RATE_HZ = 20.0
THUMB_SLOT_LABELS = {
    0: "pitch",
    5: "roll",
    10: "yaw",
    15: "mcp",
}


class ThumbZeroCalibrationPublisher(Node):
    """Publish only user-confirmed thumb calibration bytes to an L20 driver."""

    def __init__(self, mapper: L20CommandMapper, command_topic: str, rate_hz: float) -> None:
        super().__init__("manus_l20_thumb_zero_calibration")
        self._mapper = mapper
        self._command = mapper.safe_command.copy()
        self._enabled = False
        self._lock = threading.Lock()
        self._publisher = self.create_publisher(UInt8MultiArray, command_topic, get_default_qos())
        self.create_timer(1.0 / rate_hz, self._publish_if_enabled)

    def command(self) -> np.ndarray:
        with self._lock:
            return self._command.copy()

    def set_thumb_slot(self, index: int, value: int) -> None:
        if index not in THUMB_SLOTS:
            raise ValueError(f"only thumb slots {THUMB_SLOTS} can be calibrated")
        if not 0 <= value <= 255:
            raise ValueError("command values must be within [0, 255]")
        with self._lock:
            self._command[index] = value

    def set_enabled(self, enabled: bool) -> None:
        with self._lock:
            self._enabled = enabled

    def send_safe(self) -> None:
        with self._lock:
            self._command = self._mapper.safe_command.copy()
            command = self._command.copy()
        self._publish(command)

    def _publish_if_enabled(self) -> None:
        with self._lock:
            if not self._enabled:
                return
            command = self._command.copy()
        self._publish(command)

    def _publish(self, command: np.ndarray) -> None:
        message = UInt8MultiArray()
        message.data = [int(value) for value in command]
        self._publisher.publish(message)


def _default_config(filename: str) -> str:
    path = get_package_config_path("controller", filename)
    if path is None or not path.exists():
        raise RuntimeError(f"Cannot find installed controller config {filename!r}")
    return str(path)


def _write_calibration(path: Path, side: str, command: np.ndarray) -> None:
    payload = {
        "schema": "controller.l20_thumb_zero_calibration.v1",
        "side": side,
        "reference_qpos": {
            "thumb_cmc_pitch": 0.0,
            "thumb_cmc_roll": 0.0,
            "thumb_cmc_yaw": 0.0,
            "thumb_mcp": 0.0,
        },
        "command": [int(value) for value in command],
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as handle:
        yaml.safe_dump(payload, handle, allow_unicode=False, sort_keys=False)


def _print_status(node: ThumbZeroCalibrationPublisher) -> None:
    command = node.command()
    print(
        "thumb command: "
        + ", ".join(
            f"{index}({THUMB_SLOT_LABELS[index]})={int(command[index])}"
            for index in THUMB_SLOTS
        ),
        flush=True,
    )


def _run_console(node: ThumbZeroCalibrationPublisher, output_path: Path, side: str) -> None:
    print(
        "Thumb zero calibration: 0=pitch, 5=roll, 10=yaw, 15=mcp. "
        "Commands: show, send, pause, set SLOT VALUE, add SLOT DELTA, safe, save, quit",
        flush=True,
    )
    _print_status(node)
    while rclpy.ok():
        try:
            line = input("thumb-cal> ").strip()
        except (EOFError, KeyboardInterrupt):
            print("", flush=True)
            break
        if not line:
            continue
        parts = line.split()
        action = parts[0].lower()
        try:
            if action == "show" and len(parts) == 1:
                _print_status(node)
            elif action == "send" and len(parts) == 1:
                node.set_enabled(True)
                print("sending current thumb command", flush=True)
            elif action == "pause" and len(parts) == 1:
                node.set_enabled(False)
                print("command publishing paused; L20 holds its last pose", flush=True)
            elif action == "set" and len(parts) == 3:
                node.set_thumb_slot(int(parts[1]), int(parts[2]))
                _print_status(node)
            elif action == "add" and len(parts) == 3:
                index = int(parts[1])
                current = int(node.command()[index])
                node.set_thumb_slot(index, current + int(parts[2]))
                _print_status(node)
            elif action == "safe" and len(parts) == 1:
                node.set_enabled(False)
                node.send_safe()
                print("sent configured safe command", flush=True)
            elif action == "save" and len(parts) == 1:
                _write_calibration(output_path, side, node.command())
                print(f"saved {output_path}", flush=True)
            elif action in ("quit", "exit") and len(parts) == 1:
                break
            else:
                print("invalid command", flush=True)
        except ValueError as exc:
            print(f"invalid value: {exc}", flush=True)
    node.set_enabled(False)
    node.send_safe()
    time.sleep(0.15)


def _parse_args(argv: Optional[list[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Interactive L20 thumb zero calibration")
    parser.add_argument("--side", choices=("left", "right"), required=True)
    parser.add_argument("--command-config")
    parser.add_argument("--command-topic", default="/l20/left/command")
    parser.add_argument("--output", required=True)
    parser.add_argument("--rate", type=float, default=DEFAULT_RATE_HZ)
    return parser.parse_args(argv)


def main(argv: Optional[list[str]] = None) -> None:
    program_name = sys.argv[0] if sys.argv else "manus_l20_thumb_zero_calibration"
    raw_argv = sys.argv if argv is None else [program_name, *argv]
    args = _parse_args(remove_ros_args(raw_argv)[1:])
    if args.rate <= 0.0:
        raise ValueError("rate must be positive")
    command_config = args.command_config or _default_config(f"l20_command_{args.side}.yaml")
    if not Path(command_config).expanduser().exists():
        raise FileNotFoundError(f"command configuration not found: {command_config}")
    rclpy.init(args=raw_argv)
    node = ThumbZeroCalibrationPublisher(
        L20CommandMapper.from_yaml(command_config), args.command_topic, args.rate
    )
    spinner = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spinner.start()
    try:
        _run_console(node, Path(args.output).expanduser().resolve(), args.side)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        spinner.join(timeout=1.0)


if __name__ == "__main__":  # pragma: no cover
    main()
