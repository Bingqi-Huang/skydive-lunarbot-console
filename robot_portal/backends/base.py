"""Abstract RobotBackend interface separating portal transport from ROS / hardware drivers."""

from __future__ import annotations

from abc import ABC, abstractmethod

from shared.protocol import (
    ActionReceipt,
    CommandEnvelope,
    DepthQueryResponse,
    OccupancyMapMeta,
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
    def engage_estop(self, reason: str = "operator") -> None:
        """Immediately halt all actuators."""

    @abstractmethod
    def release_estop(self) -> None:
        """Release software E-Stop latch."""
