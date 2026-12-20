"""Robot hardware & mock backends for robot_portal.

Mock/MuJoCo modules are imported lazily via ``__getattr__`` so running ``robot_portal``
in ``real`` mode on the onboard PC never imports or initializes MuJoCo.
"""

from __future__ import annotations

from typing import Any

from .base import RobotBackend
from .camera_adapter import RosCameraAdapter
from .lift_adapter import Ids850ProLiftAdapter
from .navis_adapter import NavisAdapter, OnlineOccupancyMapper
from .piperx_adapter import PiperXHardwareAdapter
from .real_backend import RealRobotBackend
from .ros_nav_adapter import RosNavAdapter

__all__ = [
    "Ids850ProLiftAdapter",
    "MockRobotBackend",
    "MuJoCoCameraRenderer",
    "MuJoCoMockRenderer",
    "NavisAdapter",
    "OnlineOccupancyMapper",
    "PiperXHardwareAdapter",
    "RealRobotBackend",
    "RobotBackend",
    "RobotVisualState",
    "RosCameraAdapter",
    "RosNavAdapter",
]


def __getattr__(name: str) -> Any:
    if name == "MockRobotBackend":
        from .mock_backend import MockRobotBackend

        return MockRobotBackend
    if name in ("MuJoCoCameraRenderer", "MuJoCoMockRenderer", "RobotVisualState"):
        from . import mujoco_sim

        return getattr(mujoco_sim, name)
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
