"""Mac-side semantic map store, camera-to-map projection, and map+semantic bundle persistence."""

from __future__ import annotations

import json
import math
import re
import uuid
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Optional

from shared.protocol import (
    AnnotateSemanticRequest,
    DepthQueryResponse,
    OccupancyMapMeta,
    Pose2D,
    SavedMapSummary,
    SemanticLandmark,
)


def project_annotation_to_map(
    req: AnnotateSemanticRequest,
    robot_pose: Pose2D,
    lidar_sectors_m: list[float],
    depth_resp: Optional[DepthQueryResponse] = None,
    camera_cfg: Optional[dict[str, Any]] = None,
) -> tuple[float, float, float]:
    """Compute global ``map`` frame (x, y, z) for a semantic annotation request."""
    if req.mode == "map_point" and req.x is not None and req.y is not None:
        return round(float(req.x), 3), round(float(req.y), 3), 0.0

    if req.mode == "here":
        return round(robot_pose.x, 3), round(robot_pose.y, 3), 0.0

    cam = camera_cfg or {}
    mount_x = float(cam.get("mount_x_m", 0.25))
    mount_y = float(cam.get("mount_y_m", 0.0))
    mount_z = float(cam.get("mount_z_m", 1.05))
    fov_h = math.radians(float(cam.get("fov_h_deg", 72.0)))

    if req.mode == "camera_click" and depth_resp is not None and depth_resp.valid and depth_resp.point_cam_xyz:
        # Camera frame: +X right, +Y down, +Z forward -> Robot body frame: +X fwd, +Y left, +Z up
        cx, cy, cz = depth_resp.point_cam_xyz
        bx = mount_x + float(cz)
        by = mount_y - float(cx)
        bz = max(0.0, mount_z - float(cy))
    elif req.mode == "camera_click" and req.u is not None:
        # Fallback when depth is unavailable: project along horizontal pixel angle using front LiDAR distance
        front_d = lidar_sectors_m[0] if lidar_sectors_m else 1.2
        dist = max(0.4, min(2.8, front_d))
        ang_offset = (0.5 - float(req.u)) * fov_h
        bx = mount_x + dist * math.cos(ang_offset)
        by = mount_y + dist * math.sin(ang_offset)
        bz = 0.6
    else:
        # "front": place landmark in front of robot using front LiDAR reading (clamped for usability)
        front_d = lidar_sectors_m[0] if lidar_sectors_m else 1.0
        dist = max(0.4, min(2.2, front_d))
        bx = dist
        by = 0.0
        bz = 0.5

    cy_r, sy_r = math.cos(robot_pose.yaw), math.sin(robot_pose.yaw)
    mx = robot_pose.x + bx * cy_r - by * sy_r
    my = robot_pose.y + bx * sy_r + by * cy_r
    return round(mx, 3), round(my, 3), round(bz, 3)


def _sanitize_name(name: str) -> str:
    clean = re.sub(r"[^A-Za-z0-9_\-\u4e00-\u9fff]+", "_", name.strip()).strip("_")
    return clean or f"map_{datetime.now().strftime('%Y%m%d_%H%M%S')}"


class SemanticMapStore:
    """Persists semantic landmarks and versioned occupancy map bundles on Mac disk."""

    def __init__(self, data_dir: Path) -> None:
        self.data_dir = Path(data_dir)
        self.maps_dir = self.data_dir / "maps"
        self.snapshots_dir = self.data_dir / "snapshots"
        self.active_file = self.data_dir / "active_semantics.json"
        self.maps_dir.mkdir(parents=True, exist_ok=True)
        self.snapshots_dir.mkdir(parents=True, exist_ok=True)
        self._landmarks: list[SemanticLandmark] = self._load_active()
        self._loaded_bundle_png: Optional[bytes] = None
        self._loaded_bundle_meta: Optional[OccupancyMapMeta] = None

    def _load_active(self) -> list[SemanticLandmark]:
        if not self.active_file.exists():
            return []
        try:
            raw = json.loads(self.active_file.read_text(encoding="utf-8"))
            return [SemanticLandmark.model_validate(item) for item in raw]
        except Exception:
            return []

    def _persist_active(self) -> None:
        payload = [lm.model_dump() for lm in self._landmarks]
        self.active_file.write_text(
            json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8"
        )

    def list_landmarks(self) -> list[SemanticLandmark]:
        return list(self._landmarks)

    def find_by_name(self, query: str) -> Optional[SemanticLandmark]:
        q = query.strip().lower()
        for lm in self._landmarks:
            if lm.name.lower() == q or q in lm.name.lower():
                return lm
        return None

    def add_landmark(
        self,
        *,
        name: str,
        x: float,
        y: float,
        z: float = 0.0,
        yaw: float = 0.0,
        category: str = "object",
        source: str = "skydive",
        note: str = "",
        snapshot_bytes: Optional[bytes] = None,
    ) -> SemanticLandmark:
        lm_id = uuid.uuid4().hex[:8]
        snapshot_url: Optional[str] = None
        if snapshot_bytes:
            snap_file = self.snapshots_dir / f"{lm_id}.jpg"
            snap_file.write_bytes(snapshot_bytes)
            snapshot_url = f"/api/semantics/snapshots/{lm_id}.jpg"

        lm = SemanticLandmark(
            id=lm_id,
            name=name.strip(),
            category=category,
            x=round(x, 3),
            y=round(y, 3),
            z=round(z, 3),
            yaw=round(yaw, 3),
            source=source,  # type: ignore[arg-type]
            note=note,
            snapshot_url=snapshot_url,
            created_at=datetime.now(timezone.utc).isoformat(timespec="seconds"),
        )
        self._landmarks.append(lm)
        self._persist_active()
        return lm

    def delete_landmark(self, landmark_id: str) -> bool:
        before = len(self._landmarks)
        self._landmarks = [lm for lm in self._landmarks if lm.id != landmark_id]
        if len(self._landmarks) != before:
            self._persist_active()
            return True
        return False

    def clear_landmarks(self) -> None:
        self._landmarks = []
        self._persist_active()

    def get_snapshot_path(self, filename: str) -> Optional[Path]:
        safe = Path(filename).name
        p = self.snapshots_dir / safe
        return p if p.exists() else None

    def save_bundle(self, name: str, map_png: bytes, meta: OccupancyMapMeta) -> SavedMapSummary:
        safe_name = _sanitize_name(name)
        bundle_dir = self.maps_dir / safe_name
        bundle_dir.mkdir(parents=True, exist_ok=True)
        (bundle_dir / "map.png").write_bytes(map_png)
        (bundle_dir / "map_meta.json").write_text(meta.model_dump_json(indent=2), encoding="utf-8")
        (bundle_dir / "semantics.json").write_text(
            json.dumps([lm.model_dump() for lm in self._landmarks], ensure_ascii=False, indent=2),
            encoding="utf-8",
        )
        saved_at = datetime.now(timezone.utc).isoformat(timespec="seconds")
        summary = SavedMapSummary(
            name=safe_name,
            saved_at=saved_at,
            landmark_count=len(self._landmarks),
            meta=meta,
        )
        (bundle_dir / "bundle.json").write_text(summary.model_dump_json(indent=2), encoding="utf-8")
        return summary

    def list_bundles(self) -> list[SavedMapSummary]:
        results: list[SavedMapSummary] = []
        for entry in sorted(self.maps_dir.iterdir()):
            meta_file = entry / "bundle.json"
            if entry.is_dir() and meta_file.exists():
                try:
                    results.append(SavedMapSummary.model_validate_json(meta_file.read_text(encoding="utf-8")))
                except Exception:
                    continue
        return results

    def load_bundle(self, name: str) -> SavedMapSummary:
        safe_name = _sanitize_name(name)
        bundle_dir = self.maps_dir / safe_name
        if not bundle_dir.exists():
            raise FileNotFoundError(f"Map bundle '{safe_name}' not found")
        summary = SavedMapSummary.model_validate_json((bundle_dir / "bundle.json").read_text(encoding="utf-8"))
        raw_sem = json.loads((bundle_dir / "semantics.json").read_text(encoding="utf-8"))
        self._landmarks = [SemanticLandmark.model_validate(item) for item in raw_sem]
        self._persist_active()
        self._loaded_bundle_png = (bundle_dir / "map.png").read_bytes()
        self._loaded_bundle_meta = OccupancyMapMeta.model_validate_json(
            (bundle_dir / "map_meta.json").read_text(encoding="utf-8")
        )
        return summary

    def get_override_map(self) -> tuple[Optional[bytes], Optional[OccupancyMapMeta]]:
        return self._loaded_bundle_png, self._loaded_bundle_meta

    def clear_override_map(self) -> None:
        self._loaded_bundle_png = None
        self._loaded_bundle_meta = None
