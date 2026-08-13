"""Tianji arm + dexterous hand controller nodes.

The package also contains pure mapping helpers used for offline MANUS-bag
validation.  Keep ROS imports lazy so those helpers can run on a non-ROS
analysis host.
"""

__all__ = ["ROS2LoggerAdapter", "TianjiArmControllerNode", "WujiHandControllerNode"]


def __getattr__(name):
    if name == "ROS2LoggerAdapter":
        from .common import ROS2LoggerAdapter
        return ROS2LoggerAdapter
    if name == "TianjiArmControllerNode":
        from .tianji_arm_node import TianjiArmControllerNode
        return TianjiArmControllerNode
    if name == "WujiHandControllerNode":
        from .wujihand_node import WujiHandControllerNode
        return WujiHandControllerNode
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
