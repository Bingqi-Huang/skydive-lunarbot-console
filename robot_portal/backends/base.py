"""Abstract RobotBackend interface separating portal transport from ROS / hardware drivers."""

from __future__ import annotations

from abc import ABC, abstractmethod
from typing import Any

from shared.protocol import (
    ActionReceipt,
    CommandEnvelope,
    DepthQueryResponse,
    OccupancyMapMeta,
    RemoteMapInfo,
    TelemetryFrame,
)


class RobotBackend(ABC):
    """Unified hardware contract implemented by MockRobotBackend and RealRobotBackend."""

    def start(self) -> None:
        """Optional startup hook called during server lifespan startup."""

    def close(self) -> None:
        """Optional shutdown hook called during server lifespan teardown."""

    @abstractmethod
    def step(self, dt: float) -> None:
        """Advance periodic state update & watchdog checks."""

    @abstractmethod
    def handle_command(self, envelope: CommandEnvelope) -> ActionReceipt:
        """Execute a validated command envelope and return a structured receipt."""

    @abstractmethod
    def get_telemetry(self) -> TelemetryFrame:
        """Return the latest robot telemetry snapshot."""

    @abstractmethod
    def get_camera_jpeg(self, camera_id: str, depth: bool = False) -> bytes:
        """Return latest encoded JPEG frame (RGB or colormapped depth) for the given camera."""

    def get_stream_camera_jpeg(self, camera_id: str, depth: bool = False) -> bytes:
        """Return a JPEG frame for live MJPEG streaming (may serve throttled/cached frames)."""
        return self.get_camera_jpeg(camera_id, depth=depth)

    @abstractmethod
    def query_depth(self, camera_id: str, u: float, v: float) -> DepthQueryResponse:
        """Return metric depth and camera-frame 3D point at normalized pixel (u, v)."""

    @abstractmethod
    def get_map_meta(self) -> OccupancyMapMeta:
        """Return current 2D occupancy grid metadata."""

    @abstractmethod
    def get_map_png(self) -> bytes:
        """Return current 2D occupancy grid encoded as grayscale PNG."""

    @abstractmethod
    def engage_estop(self, reason: str = "operator") -> dict[str, Any] | None:
        """Immediately halt all actuators and optionally return per-actuator stop diagnostics."""

    @abstractmethod
    def release_estop(self) -> bool:
        """Release software E-Stop latch; return False if refused (e.g. fault-latched)."""

    @property
    def control_loop_fault(self) -> str | None:
        """Return latched fatal control-loop fault reason if any, else None."""
        return getattr(self, "_control_loop_fault", None)

    def latch_control_loop_fault(self, reason: str) -> None:
        """Latch a fatal control-loop fault and engage fail-safe E-Stop."""
        self._control_loop_fault = str(reason)
        self.engage_estop(f"control_loop_fault: {reason}")

    def list_remote_maps(self) -> list[RemoteMapInfo]:
        """List maps stored on an onboard navigation host (empty for mock/plain ROS)."""
        return []

    def select_remote_map(self, map_name: str, start_nav: bool = False) -> dict[str, Any]:
        """Select a remote onboard map and optionally start navigation on it."""
        return {"ok": False, "message": "当前后端不支持远程机载地图"}

    def finish_mapping(self, map_name: str) -> dict[str, Any]:
        """Stop onboard mapping and request saving the resulting map."""
        return {"ok": False, "message": "当前后端不支持机载建图保存"}

    def reset_live_map(self) -> dict[str, Any]:
        """Reset incremental live exploration occupancy map if supported."""
        return {"ok": False, "message": "当前后端不支持重置实时探索地图"}
