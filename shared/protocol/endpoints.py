"""Canonical HTTP / WebSocket paths and domain constants."""

from __future__ import annotations

from typing import Literal

CameraId = Literal["scene", "left_wrist", "right_wrist"]
CAMERA_IDS: tuple[CameraId, ...] = ("scene", "left_wrist", "right_wrist")

# 8-sector clock order starting from Front (+X) going CCW (robot body frame):
# 0: Front (0 deg), 1: Front-Left (+45), 2: Left (+90), 3: Back-Left (+135),
# 4: Back (180), 5: Back-Right (-135), 6: Right (-90), 7: Front-Right (-45)
SECTOR_LABELS: tuple[str, ...] = (
    "F",
    "FL",
    "L",
    "BL",
    "B",
    "BR",
    "R",
    "FR",
)


class PortalRoutes:
    """Shared endpoint paths exposed by robot_portal."""

    HEALTH = "/api/health"
    WS_CONTROL = "/ws/control"
    STREAM_RGB = "/streams/{camera_id}/rgb"
    STREAM_DEPTH = "/streams/{camera_id}/depth"
    CAMERA_SNAPSHOT = "/api/cameras/{camera_id}/snapshot"
    CAMERA_DEPTH_AT = "/api/cameras/{camera_id}/depth_at"
    MAP_META = "/api/map/meta"
    MAP_IMAGE = "/api/map/image"
    MAPS_REMOTE = "/api/maps/remote"
    MAPS_REMOTE_SELECT = "/api/maps/remote/select"
    MAPPING_FINISH = "/api/mapping/finish"
    MAPPING_RESET = "/api/mapping/reset"
    ESTOP = "/api/estop"
    ESTOP_RELEASE = "/api/estop/release"
