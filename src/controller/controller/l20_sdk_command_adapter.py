"""ROS adapter for the installed L20 SDK's thumb roll/yaw byte layout."""
from __future__ import annotations

import argparse
import sys
from typing import Optional

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from std_msgs.msg import UInt8MultiArray

from .common import get_default_qos
from .l20_sdk_layout import sdk_command_from_control_command


class L20SdkCommandAdapter(Node):
    def __init__(self, input_topic: str, output_topic: str) -> None:
        super().__init__("l20_sdk_command_adapter")
        qos = get_default_qos()
        self._publisher = self.create_publisher(UInt8MultiArray, output_topic, qos)
        self.create_subscription(UInt8MultiArray, input_topic, self._on_command, qos)

    def _on_command(self, message: UInt8MultiArray) -> None:
        try:
            command = sdk_command_from_control_command(np.asarray(message.data, dtype=np.uint8))
        except ValueError as exc:
            self.get_logger().warn(f"ignored invalid L20 command: {exc}")
            return
        output = UInt8MultiArray()
        output.data = [int(value) for value in command]
        self._publisher.publish(output)


def _parse_args(argv: Optional[list[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Adapt canonical L20 commands for the installed SDK")
    parser.add_argument("--input-topic", required=True)
    parser.add_argument("--output-topic", required=True)
    return parser.parse_args(argv)


def main(argv: Optional[list[str]] = None) -> None:
    program_name = sys.argv[0] if sys.argv else "l20_sdk_command_adapter"
    raw_argv = sys.argv if argv is None else [program_name, *argv]
    args = _parse_args(remove_ros_args(raw_argv)[1:])
    rclpy.init(args=raw_argv)
    node = L20SdkCommandAdapter(args.input_topic, args.output_topic)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":  # pragma: no cover
    main()
