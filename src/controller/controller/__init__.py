"""MANUS glove to LinkerHand L20 controller package."""

__all__ = ["ROS2LoggerAdapter"]


def __getattr__(name):
    if name == "ROS2LoggerAdapter":
        from .common import ROS2LoggerAdapter
        return ROS2LoggerAdapter
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
