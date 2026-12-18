"""Phase 2 Drop-in Adapter: Dual AgileX PiperX Arms + Lift Column.

Planned implementation path once URDF/MDH & hardware connection are confirmed:
- Preferred: use official ``pyAgxArm`` over SocketCAN (``can_left`` / ``can_right``) or
  ``piper_ros`` joint topics, driven by ``PiperXKinematics.ik_bounded`` at 50 Hz (MOVE J)
  with ``SafetyGuard`` enforcing ``z_floor_m``, dual-arm clearance, and divergence resync.
- Lift column: wrap vendor CAN / RS232 / ROS topic under ``set_lift_height(height_m)``.
"""

from __future__ import annotations

from typing import Any


class PiperXHardwareAdapter:
    """Placeholder skeleton for Phase 2 physical PiperX dual-arm + lift integration."""

    def __init__(self, config: dict[str, Any]) -> None:
        self.config = config

    def connect(self) -> None:
        raise NotImplementedError(
            "Phase 2 PiperX hardware adapter is a stub until URDF/MDH & CAN/ROS interfaces are verified."
        )
