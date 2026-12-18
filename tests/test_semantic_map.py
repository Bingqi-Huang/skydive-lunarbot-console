"""Unit tests for Mac-side semantic landmark projection and map bundle persistence."""

from __future__ import annotations

import math
from pathlib import Path

from mac_console.semantic_map import SemanticMapStore, project_annotation_to_map
from shared.protocol import (
    AnnotateSemanticRequest,
    DepthQueryResponse,
    OccupancyMapMeta,
    Pose2D,
)


def test_camera_click_projection_respects_robot_yaw() -> None:
    # Robot at (1.0, 2.0) facing +Y (yaw = +90 deg)
    pose = Pose2D(x=1.0, y=2.0, yaw=math.pi / 2)
    req = AnnotateSemanticRequest(name="咖啡机", mode="camera_click", u=0.5, v=0.5)
    # Center pixel 1.0 m ahead of camera (mounted 0.25 m ahead of base_link -> 1.25 m along robot +X -> world +Y)
    depth = DepthQueryResponse(
        camera_id="scene",
        u=0.5,
        v=0.5,
        depth_m=1.0,
        point_cam_xyz=[0.0, 0.0, 1.0],
        valid=True,
    )
    mx, my, _ = project_annotation_to_map(
        req, pose, [3.0] * 8, depth_resp=depth, camera_cfg={"mount_x_m": 0.25, "mount_y_m": 0.0, "mount_z_m": 1.0}
    )
    assert abs(mx - 1.0) < 1e-2
    assert abs(my - 3.25) < 1e-2


def test_semantic_bundle_save_and_reload(tmp_path: Path) -> None:
    store = SemanticMapStore(tmp_path)
    lm = store.add_landmark(name="茶水间", x=2.5, y=1.2, source="human_voice", note="靠近门")
    assert len(store.list_landmarks()) == 1

    meta = OccupancyMapMeta(width=100, height=80, resolution=0.05, origin_x=-2.5, origin_y=-2.0, version=3)
    png_stub = b"\x89PNG\r\n\x1a\nmock"
    summary = store.save_bundle("office_v1", png_stub, meta)
    assert summary.landmark_count == 1

    store.clear_landmarks()
    assert len(store.list_landmarks()) == 0

    reloaded = store.load_bundle("office_v1")
    assert reloaded.landmark_count == 1
    assert store.list_landmarks()[0].id == lm.id
    png_loaded, meta_loaded = store.get_override_map()
    assert png_loaded == png_stub
    assert meta_loaded is not None and meta_loaded.version == 3
