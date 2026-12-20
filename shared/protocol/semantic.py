"""Semantic mapping, occupancy map metadata, and depth query schemas."""

from __future__ import annotations

from typing import Literal, Optional

from pydantic import BaseModel, Field


class OccupancyMapMeta(BaseModel):
    width: int
    height: int
    resolution: float  # meters / pixel
    origin_x: float    # world x of pixel (0, height-1) bottom-left (ROS standard)
    origin_y: float    # world y of pixel (0, height-1) bottom-left (ROS standard)
    version: int = 1


class DepthQueryResponse(BaseModel):
    camera_id: str
    u: float
    v: float
    depth_m: Optional[float] = None
    point_cam_xyz: Optional[list[float]] = None
    valid: bool = False


class SemanticLandmark(BaseModel):
    id: str
    name: str
    category: str = "object"
    x: float
    y: float
    z: float = 0.0
    yaw: float = 0.0
    source: str = "operator"
    note: str = ""
    snapshot_url: Optional[str] = None
    created_at: str


class AnnotateSemanticRequest(BaseModel):
    name: str = Field(..., min_length=1, max_length=80)
    category: str = "object"
    note: str = ""
    source: str = "operator"
    # Mode: "camera_click" projects (u, v) via depth/lidar; "front" uses robot front ray;
    # "here" records current robot pose; "map_point" takes explicit (x, y).
    mode: Literal["camera_click", "front", "here", "map_point"] = "front"
    camera_id: str = "scene"
    u: Optional[float] = Field(default=None, ge=0.0, le=1.0)
    v: Optional[float] = Field(default=None, ge=0.0, le=1.0)
    x: Optional[float] = None
    y: Optional[float] = None


class SavedMapSummary(BaseModel):
    name: str
    saved_at: str
    landmark_count: int
    meta: OccupancyMapMeta


class RemoteMapInfo(BaseModel):
    id: str = ""
    name: str
    map_time: str = ""
    tasks: list[str] = Field(default_factory=list)
