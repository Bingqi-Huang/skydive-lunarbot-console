"""AgileX Navis HTTP + WebSocket (:9090) adapter with incremental live occupancy mapping.

Bridges commercial AgileX Navis (Navis Board / Bridge / Brain; see ``docs/hardware/navis-api.md``)
to ``RealRobotBackend`` with full parity to ``RosNavAdapter`` plus Navis-native remote map
management, SLAM/navigation mode switching, relocalization, and live exploration mapping.
"""

from __future__ import annotations

import asyncio
import base64
from concurrent.futures import ThreadPoolExecutor
import json
import logging
import math
import os
import threading
import time
import uuid
from typing import Any, Sequence

import cv2
import httpx
import numpy as np
import websockets

from robot_portal.backends.ros_nav_adapter import (
    _angle_to_sector_idx,
    _empty_map_png,
    _quat_to_yaw,
    _yaw_to_quat_zw,
    laserscan_to_sectors,
    parse_pointcloud2_xyz,
    pointcloud_xyz_to_sectors,
    query_depth_from_array,
    render_depth_preview_jpeg,
    render_placeholder_jpeg,
)
from shared.protocol import CAMERA_IDS, DepthQueryResponse, OccupancyMapMeta, Pose2D

logger = logging.getLogger("robot_portal.navis_adapter")

# Navis /interface_management/robot_status & /dash_board/robot_status control_mode codes
NAVIS_CONTROL_MODE_MAP: dict[int, str] = {
    0: "standby",
    1: "can",
    3: "remote",
}

# Navis /run_management/global_status status codes (support_ros/GlobalStatus)
NAVIS_GLOBAL_STATUS_MAP: dict[int, str] = {
    0: "idle",        # PENDING
    1: "navigating",  # ACTIVE
    2: "canceled",    # CANCEL
    3: "arrived",     # SUCCEED
    4: "canceled",    # ABROAT / interrupted
    5: "idle",        # PAUSE
    6: "stuck",       # LOST (localization lost)
    7: "stuck",       # ABNORMAL (goal unreachable)
    8: "stuck",       # ABNORMAL_PAUSE
    9: "idle",        # charging
    10: "navigating", # returning to dock
    11: "navigating", # leaving dock
    12: "navigating", # returning to start
    13: "idle",       # not undocked
    14: "idle",       # waiting charge signal
}

# Subscriptions sent to Navis :9090 rosbridge. Known ROS types are passed explicitly so
# rosbridge registers subscribers even when publishers start later (e.g. when entering nav/SLAM).
NAVIS_WS_SUBSCRIPTIONS: tuple[tuple[str, str | None], ...] = (
    ("/slam_status", None),
    ("/interface_management/robot_status", "tools_msgs/RobotStatus"),
    ("/dash_board/robot_status", "tools_msgs/RobotStatus"),
    ("/interface_management/BMS_status", "tools_msgs/RobotBmsStatus"),
    ("/dash_board/BMS_status", "tools_msgs/RobotBmsStatus"),
    ("/sensor_status", "tools_msgs/SensorStatus"),
    ("/odom", "nav_msgs/Odometry"),
    ("/odom_raw", "nav_msgs/Odometry"),
    ("/current_pose", "geometry_msgs/PoseStamped"),
    ("/scan_info", None),
    ("/scan", "sensor_msgs/LaserScan"),
    ("/global_scan_point", "sensor_msgs/PointCloud"),
    ("/points_raw", "sensor_msgs/PointCloud2"),
    ("/run_management/global_status", "support_ros/GlobalStatus"),
    ("/run_management/task_progress", None),
    ("/run_management/visual_path", "nav_msgs/Path"),
    ("/localization_lost", "std_msgs/Bool"),
    ("/map_progress", "std_msgs/Int32"),
)


def _safe_float(val: Any, default: float = 0.0) -> float:
    if val is None:
        return default
    try:
        f = float(val)
        return f if math.isfinite(f) else default
    except (TypeError, ValueError):
        return default


def _parse_scan_ranges(raw_ranges: Sequence[Any]) -> np.ndarray:
    """Parse JSON LaserScan ranges where rosbridge may serialize Inf/NaN as null/strings."""
    out = np.empty(len(raw_ranges), dtype=np.float32)
    for i, item in enumerate(raw_ranges):
        if item is None:
            out[i] = np.inf
            continue
        try:
            out[i] = float(item)
        except (TypeError, ValueError):
            out[i] = np.inf
    return out


def _extract_pose2d(pose_obj: Any) -> Pose2D | None:
    """Extract Pose2D from ROS PoseStamped, Pose, or flat {x, y, yaw/theta} dict."""
    if not isinstance(pose_obj, dict):
        return None
    inner = pose_obj.get("pose", pose_obj)
    if not isinstance(inner, dict):
        return None
    if "pose" in inner and isinstance(inner["pose"], dict):
        inner = inner["pose"]

    if "position" in inner and isinstance(inner["position"], dict):
        pos = inner["position"]
        ori = inner.get("orientation") or {}
        yaw = _quat_to_yaw(
            _safe_float(ori.get("x"), 0.0),
            _safe_float(ori.get("y"), 0.0),
            _safe_float(ori.get("z"), 0.0),
            _safe_float(ori.get("w"), 1.0),
        )
        return Pose2D(
            x=round(_safe_float(pos.get("x"), 0.0), 4),
            y=round(_safe_float(pos.get("y"), 0.0), 4),
            yaw=round(yaw, 4),
        )

    if "x" in inner and "y" in inner:
        yaw = _safe_float(inner.get("yaw"), math.radians(_safe_float(inner.get("theta"), 0.0)))
        return Pose2D(
            x=round(_safe_float(inner.get("x"), 0.0), 4),
            y=round(_safe_float(inner.get("y"), 0.0), 4),
            yaw=round(yaw, 4),
        )
    return None


class OnlineOccupancyMapper:
    """Fast incremental 2D log-odds occupancy grid mapper for live ExplorePage visualization.

    Produces ROS/MapCanvas-compatible grayscale PNGs (254=free, 205=unknown, 0=occupied;
    PNG row 0 is world top, bottom-left pixel corresponds to ``(origin_x, origin_y)``).
    """

    def __init__(
        self,
        *,
        resolution: float = 0.05,
        initial_size_m: float = 24.0,
        max_size_m: float = 80.0,
        min_render_interval_s: float = 0.5,
        max_ray_range_m: float = 8.0,
        robot_footprint_m: float = 0.25,
    ) -> None:
        self.resolution = float(resolution)
        self.initial_size_m = float(initial_size_m)
        self.max_size_m = float(max_size_m)
        self.min_render_interval_s = float(min_render_interval_s)
        self.max_ray_range_m = float(max_ray_range_m)
        self.robot_footprint_m = float(robot_footprint_m)
        self._lock = threading.RLock()

        self._width = max(64, int(round(self.initial_size_m / self.resolution)))
        self._height = max(64, int(round(self.initial_size_m / self.resolution)))
        self._origin_x = -0.5 * self._width * self.resolution
        self._origin_y = -0.5 * self._height * self.resolution
        self._log_odds = np.zeros((self._height, self._width), dtype=np.float32)
        self._centered_on_first_pose = False
        self._has_data = False
        self._dirty = False
        self._last_render_mono = 0.0
        self._cached_png = self._encode_png_unlocked()

    def reset(self, center_pose: Pose2D | None = None) -> None:
        """Clear all cells and recenter grid around ``center_pose`` (or origin)."""
        with self._lock:
            self._width = max(64, int(round(self.initial_size_m / self.resolution)))
            self._height = max(64, int(round(self.initial_size_m / self.resolution)))
            cx = float(center_pose.x) if center_pose is not None else 0.0
            cy = float(center_pose.y) if center_pose is not None else 0.0
            self._origin_x = round(cx - 0.5 * self._width * self.resolution, 4)
            self._origin_y = round(cy - 0.5 * self._height * self.resolution, 4)
            self._log_odds = np.zeros((self._height, self._width), dtype=np.float32)
            self._centered_on_first_pose = center_pose is not None
            self._has_data = False
            self._dirty = False
            self._last_render_mono = 0.0
            self._cached_png = self._encode_png_unlocked()

    def _world_to_grid(self, x: float, y: float) -> tuple[int, int]:
        gx = int(math.floor((x - self._origin_x) / self.resolution))
        gy = int(math.floor((y - self._origin_y) / self.resolution))
        return gx, gy

    def _maybe_expand(self, min_x: float, max_x: float, min_y: float, max_y: float) -> None:
        max_cells = int(round(self.max_size_m / self.resolution))
        pad_step = max(40, int(round(6.0 / self.resolution)))
        margin = 8

        gx_min, gy_min = self._world_to_grid(min_x, min_y)
        gx_max, gy_max = self._world_to_grid(max_x, max_y)

        pad_left = 0
        pad_right = 0
        pad_bottom = 0
        pad_top = 0

        if gx_min < margin:
            need = margin - gx_min
            pad_left = int(math.ceil(need / pad_step) * pad_step)
        if gx_max >= self._width - margin:
            need = gx_max - (self._width - margin) + 1
            pad_right = int(math.ceil(need / pad_step) * pad_step)
        if gy_min < margin:
            need = margin - gy_min
            pad_bottom = int(math.ceil(need / pad_step) * pad_step)
        if gy_max >= self._height - margin:
            need = gy_max - (self._height - margin) + 1
            pad_top = int(math.ceil(need / pad_step) * pad_step)

        if (pad_left + pad_right + pad_bottom + pad_top) == 0:
            return
        if self._width + pad_left + pad_right > max_cells:
            pad_left = pad_right = 0
        if self._height + pad_bottom + pad_top > max_cells:
            pad_bottom = pad_top = 0
        if (pad_left + pad_right + pad_bottom + pad_top) == 0:
            return

        new_h = self._height + pad_bottom + pad_top
        new_w = self._width + pad_left + pad_right
        expanded = np.zeros((new_h, new_w), dtype=np.float32)
        expanded[pad_bottom : pad_bottom + self._height, pad_left : pad_left + self._width] = self._log_odds
        self._log_odds = expanded
        self._width = new_w
        self._height = new_h
        self._origin_x = round(self._origin_x - pad_left * self.resolution, 4)
        self._origin_y = round(self._origin_y - pad_bottom * self.resolution, 4)

    def _encode_png_unlocked(self) -> bytes:
        gray = np.full((self._height, self._width), 205, dtype=np.uint8)
        gray[self._log_odds < -0.25] = 254
        gray[self._log_odds > 0.35] = 0
        flipped = np.flipud(gray)
        ok, buf = cv2.imencode(".png", flipped)
        return buf.tobytes() if ok else b""

    def update_scan_points(
        self,
        pose: Pose2D,
        hit_points_xy: Sequence[Sequence[float]],
        free_points_xy: Sequence[Sequence[float]] = (),
        *,
        now: float | None = None,
        force_render: bool = False,
    ) -> bool:
        """Raycast from ``pose`` to map-frame hit/free endpoints; returns True if PNG refreshed."""
        t_now = time.monotonic() if now is None else float(now)
        with self._lock:
            if not self._centered_on_first_pose and not self._has_data:
                if math.hypot(pose.x, pose.y) > 4.0:
                    self._origin_x = round(pose.x - 0.5 * self._width * self.resolution, 4)
                    self._origin_y = round(pose.y - 0.5 * self._height * self.resolution, 4)
                self._centered_on_first_pose = True

            # Collect valid bounded endpoints in world coords
            valid_hits: list[tuple[float, float]] = []
            valid_free: list[tuple[float, float]] = []
            min_x = max_x = pose.x
            min_y = max_y = pose.y

            for pt in hit_points_xy:
                if len(pt) < 2:
                    continue
                hx, hy = float(pt[0]), float(pt[1])
                if not (math.isfinite(hx) and math.isfinite(hy)):
                    continue
                dist = math.hypot(hx - pose.x, hy - pose.y)
                if dist < 0.12:
                    continue
                if dist > self.max_ray_range_m:
                    scale = self.max_ray_range_m / dist
                    fx = pose.x + (hx - pose.x) * scale
                    fy = pose.y + (hy - pose.y) * scale
                    valid_free.append((fx, fy))
                    min_x, max_x = min(min_x, fx), max(max_x, fx)
                    min_y, max_y = min(min_y, fy), max(max_y, fy)
                else:
                    valid_hits.append((hx, hy))
                    min_x, max_x = min(min_x, hx), max(max_x, hx)
                    min_y, max_y = min(min_y, hy), max(max_y, hy)

            for pt in free_points_xy:
                if len(pt) < 2:
                    continue
                fx, fy = float(pt[0]), float(pt[1])
                if not (math.isfinite(fx) and math.isfinite(fy)):
                    continue
                dist = math.hypot(fx - pose.x, fy - pose.y)
                if dist < 0.12:
                    continue
                if dist > self.max_ray_range_m:
                    scale = self.max_ray_range_m / dist
                    fx = pose.x + (fx - pose.x) * scale
                    fy = pose.y + (fy - pose.y) * scale
                valid_free.append((fx, fy))
                min_x, max_x = min(min_x, fx), max(max_x, fx)
                min_y, max_y = min(min_y, fy), max(max_y, fy)

            if not valid_hits and not valid_free:
                return False

            self._maybe_expand(min_x - 0.5, max_x + 0.5, min_y - 0.5, max_y + 0.5)

            rx, ry = self._world_to_grid(pose.x, pose.y)
            if not (0 <= rx < self._width and 0 <= ry < self._height):
                return False

            # Build tight ROI for fast OpenCV ray rasterization
            fp_px = max(1, int(round(self.robot_footprint_m / self.resolution)))
            c0 = max(0, min(rx - fp_px, self._world_to_grid(min_x, min_y)[0]) - 2)
            r0 = max(0, min(ry - fp_px, self._world_to_grid(min_x, min_y)[1]) - 2)
            c1 = min(self._width - 1, max(rx + fp_px, self._world_to_grid(max_x, max_y)[0]) + 2)
            r1 = min(self._height - 1, max(ry + fp_px, self._world_to_grid(max_x, max_y)[1]) + 2)
            roi_w = c1 - c0 + 1
            roi_h = r1 - r0 + 1
            if roi_w <= 0 or roi_h <= 0:
                return False

            free_roi = np.zeros((roi_h, roi_w), dtype=np.uint8)
            occ_roi = np.zeros((roi_h, roi_w), dtype=np.uint8)
            lrx, lry = rx - c0, ry - r0

            for fx, fy in valid_free:
                gx, gy = self._world_to_grid(fx, fy)
                if c0 <= gx <= c1 and r0 <= gy <= r1:
                    cv2.line(free_roi, (lrx, lry), (gx - c0, gy - r0), 1, 1)

            hit_local: list[tuple[int, int]] = []
            for hx, hy in valid_hits:
                gx, gy = self._world_to_grid(hx, hy)
                if c0 <= gx <= c1 and r0 <= gy <= r1:
                    lx, ly = gx - c0, gy - r0
                    cv2.line(free_roi, (lrx, lry), (lx, ly), 1, 1)
                    hit_local.append((lx, ly))

            # Clear obstacle endpoints from free mask and mark occupied
            for lx, ly in hit_local:
                free_roi[ly, lx] = 0
                occ_roi[ly, lx] = 1

            # Robot footprint is known free space
            cv2.circle(free_roi, (lrx, lry), fp_px, 1, -1)
            occ_roi[max(0, lry - 1) : min(roi_h, lry + 2), max(0, lrx - 1) : min(roi_w, lrx + 2)] = 0

            lo_roi = self._log_odds[r0 : r1 + 1, c0 : c1 + 1]
            lo_roi[free_roi > 0] -= 0.45
            lo_roi[occ_roi > 0] += 1.25
            np.clip(lo_roi, -4.0, 5.0, out=lo_roi)

            self._dirty = True
            was_empty = not self._has_data
            self._has_data = True

            if force_render or was_empty or (t_now - self._last_render_mono) >= self.min_render_interval_s:
                self._cached_png = self._encode_png_unlocked()
                self._dirty = False
                self._last_render_mono = t_now
                return True
            return False

    def update_laserscan(
        self,
        pose: Pose2D,
        ranges: Sequence[float] | np.ndarray,
        angle_min: float,
        angle_increment: float,
        range_min: float = 0.15,
        range_max: float = 8.0,
        *,
        max_rays: int = 180,
        now: float | None = None,
        force_render: bool = False,
    ) -> bool:
        """Update map from a 2D LaserScan including free-space rays at max range."""
        r_arr = np.asarray(ranges, dtype=np.float32)
        if r_arr.size == 0 or abs(angle_increment) < 1e-9:
            return False

        stride = max(1, int(math.ceil(r_arr.size / max(1, max_rays))))
        rmax = min(self.max_ray_range_m, float(range_max) if range_max > 0 else self.max_ray_range_m)
        rmin = max(0.10, float(range_min))
        ca, sa = math.cos(pose.yaw), math.sin(pose.yaw)

        hits: list[list[float]] = []
        free_ends: list[list[float]] = []
        for idx in range(0, r_arr.size, stride):
            r_val = float(r_arr[idx])
            rel_ang = float(angle_min + idx * angle_increment)
            bx_dir = math.cos(rel_ang)
            by_dir = math.sin(rel_ang)
            wx_dir = bx_dir * ca - by_dir * sa
            wy_dir = bx_dir * sa + by_dir * ca
            if math.isfinite(r_val) and rmin <= r_val < (rmax - 0.05):
                hits.append([pose.x + wx_dir * r_val, pose.y + wy_dir * r_val])
            elif math.isinf(r_val) and r_val > 0 or (math.isfinite(r_val) and r_val >= rmax - 0.05):
                free_ends.append([pose.x + wx_dir * rmax, pose.y + wy_dir * rmax])

        return self.update_scan_points(pose, hits, free_ends, now=now, force_render=force_render)

    def render_if_dirty(self, *, now: float | None = None, force: bool = False) -> bool:
        """Flush a throttled render if cells changed since the last PNG encoding."""
        t_now = time.monotonic() if now is None else float(now)
        with self._lock:
            if not self._dirty:
                return False
            if not force and (t_now - self._last_render_mono) < self.min_render_interval_s:
                return False
            self._cached_png = self._encode_png_unlocked()
            self._dirty = False
            self._last_render_mono = t_now
            return True

    def get_meta(self, version: int) -> OccupancyMapMeta:
        with self._lock:
            return OccupancyMapMeta(
                width=self._width,
                height=self._height,
                resolution=self.resolution,
                origin_x=self._origin_x,
                origin_y=self._origin_y,
                version=int(version),
            )

    def get_png(self) -> bytes:
        with self._lock:
            return self._cached_png


class NavisAdapter:
    """Adapter bridging commercial AgileX Navis HTTP (/apiUrl) & WS (:9090) to RealRobotBackend."""

    def __init__(
        self,
        config: dict[str, Any],
        *,
        http_client: httpx.Client | None = None,
        mapper: OnlineOccupancyMapper | None = None,
    ) -> None:
        self.config = config
        self.navis_cfg = config.get("navis", {})
        self.ros_cfg = config.get("ros", {})
        self.cams_cfg = config.get("cameras", {})

        self.host = str(self.navis_cfg.get("host", "192.168.1.102"))
        self.http_port = int(self.navis_cfg.get("http_port", 80))
        self.api_prefix = str(self.navis_cfg.get("api_prefix", "/apiUrl")).rstrip("/")
        self.ws_port = int(self.navis_cfg.get("ws_port", 9090))
        self.username = str(os.environ.get("NAVIS_USERNAME") or self.navis_cfg.get("username", "agilex"))
        self.password_encoded = str(
            os.environ.get("NAVIS_PASSWORD_ENCODED")
            or self.navis_cfg.get("password_encoded", "NTdhMTE5NGNiMDczY2U4YjNiYjM2NWU0YjgwNWE5YWU=")
        )
        self.default_map_name = str(self.navis_cfg.get("default_map_name", "")).strip()
        self.auto_mapping_on_explore = bool(self.navis_cfg.get("auto_mapping_on_explore", True))
        self.ping_interval_s = float(self.navis_cfg.get("ping_interval_s", 1.5))
        self.http_timeout_s = float(self.navis_cfg.get("http_timeout_s", 5.0))
        self.cmd_vel_topic = str(self.navis_cfg.get("cmd_vel_topic", "/run_management/virtual_joy"))

        self.cloud_z_min = float(self.navis_cfg.get("cloud_z_min", self.ros_cfg.get("cloud_z_min", 0.10)))
        self.cloud_z_max = float(self.navis_cfg.get("cloud_z_max", self.ros_cfg.get("cloud_z_max", 1.40)))
        raw_off = self.navis_cfg.get("lidar_offset_xy_m", self.ros_cfg.get("lidar_offset_xy_m"))
        if isinstance(raw_off, (list, tuple)) and len(raw_off) >= 2:
            self.lidar_offset_xy: tuple[float, float] = (float(raw_off[0]), float(raw_off[1]))
        else:
            self.lidar_offset_xy = (0.0, 0.0)
        raw_fx = self.navis_cfg.get("lidar_self_filter_x_m", self.ros_cfg.get("lidar_self_filter_x_m"))
        raw_fy = self.navis_cfg.get("lidar_self_filter_y_m", self.ros_cfg.get("lidar_self_filter_y_m"))
        if (
            isinstance(raw_fx, (list, tuple))
            and len(raw_fx) >= 2
            and isinstance(raw_fy, (list, tuple))
            and len(raw_fy) >= 2
        ):
            self.lidar_self_filter_box_xy: tuple[float, float, float, float] | None = (
                min(float(raw_fx[0]), float(raw_fx[1])),
                max(float(raw_fx[0]), float(raw_fx[1])),
                min(float(raw_fy[0]), float(raw_fy[1])),
                max(float(raw_fy[0]), float(raw_fy[1])),
            )
        else:
            self.lidar_self_filter_box_xy = None
        self.jpeg_quality = int(self.ros_cfg.get("jpeg_quality", 85))

        if self.http_port == 80:
            self.http_base_url = f"http://{self.host}{self.api_prefix}"
        else:
            self.http_base_url = f"http://{self.host}:{self.http_port}{self.api_prefix}"
        self.ws_url = f"ws://{self.host}:{self.ws_port}"

        self._owns_http = http_client is None
        self._http = http_client or httpx.Client(
            base_url=self.http_base_url,
            timeout=self.http_timeout_s,
            trust_env=False,
        )
        self._http_lock = threading.RLock()
        self._token: str = ""
        self._token_mono: float = 0.0

        self._lock = threading.RLock()
        self._ws_connected = False
        self._last_pong_mono = 0.0

        # Base telemetry state
        self._base_pose = Pose2D()
        self._odom_vel: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._last_current_pose_mono = 0.0
        self._last_odom_mono = 0.0
        self._last_scan_mono = 0.0
        self._last_base_status_mono = 0.0
        self._sensor_base_status: str = ""
        self._control_mode: str = "unknown"
        self._base_state: int = 0
        self._fault_code: int = 0
        self._fault_sentence: str = ""
        self._battery_pct: float = 100.0
        self._battery_voltage_v: float = 48.0

        # LiDAR state
        self._lidar_sectors: list[float] = [6.0] * 8
        self._scan_xy_map: list[list[float]] = []

        # Map & SLAM / Navigation runtime state
        self._live_mapper = mapper or OnlineOccupancyMapper()
        self._map_source: str = "live"  # "live" | "remote"
        self._map_version: int = 1
        self._remote_map_meta = OccupancyMapMeta(
            width=200, height=200, resolution=0.05, origin_x=-5.0, origin_y=-5.0, version=1
        )
        self._remote_map_png: bytes = _empty_map_png()
        self._remote_maps_cache: list[dict[str, Any]] = []

        self._robot_mode: str = "mapping"
        self._nav_status: str = "idle"
        self._nav_status_text: str = ""
        self._active_map_name: str | None = None
        self._localization_lost: bool = False
        self._mapping_active: bool = False
        self._map_progress_pct: int = 0
        self._nav_progress: float = 0.0
        self._nav_path: list[list[float]] = []
        self._record_and_map_started: bool = False
        self._auto_mapping_pending: bool = False
        self._pending_map_name: str = "explore_live"
        self._sent_motion_cmd: bool = False
        self._cmd_vel_ttl_s: float = max(0.05, float(self.navis_cfg.get("cmd_vel_ttl_s", 0.35)))
        self._latest_vel: tuple[float, float, float, float] | None = None
        self._vel_signal_pending: bool = False
        self._need_zero_on_reconnect: bool = False
        # Track honest dispatch confirmation for base stop & nav cancel: (ok, status_level, message)
        # status_level in {"confirmed", "sent_unconfirmed", "failed"}
        self._last_base_stop_status: tuple[bool, str, str] = (True, "confirmed", "底盘静止")
        self._last_nav_cancel_status: tuple[bool, str, str] = (True, "confirmed", "未在导航")

        # Camera fallback (placeholder JPEGs for standalone Navis base mode)
        self._cam_rgb_jpeg: dict[str, bytes] = {
            cid: render_placeholder_jpeg(cid, "NAVIS BASE MODE - NO CAMERA STREAM") for cid in CAMERA_IDS
        }
        self._cam_depth_m: dict[str, np.ndarray | None] = {cid: None for cid in CAMERA_IDS}
        self._cam_depth_jpeg: dict[str, bytes] = {
            cid: render_placeholder_jpeg(cid, "NO DEPTH STREAM") for cid in CAMERA_IDS
        }

        # Background WS thread & async HTTP executor
        self._stop_evt = threading.Event()
        self._ws_thread: threading.Thread | None = None
        self._ws_loop: asyncio.AbstractEventLoop | None = None
        self._ws_send_queue: asyncio.Queue[dict[str, Any]] | None = None
        self._bg_executor = ThreadPoolExecutor(max_workers=2, thread_name_prefix="navis-bg")

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------

    def connect(self) -> None:
        """Start background WS (:9090) reconnect + ping loop and preload default map if configured."""
        if self._ws_thread is not None and self._ws_thread.is_alive():
            return
        self._stop_evt.clear()
        self._ws_thread = threading.Thread(target=self._run_ws_loop, name="navis-ws", daemon=True)
        self._ws_thread.start()
        # Non-blocking initial HTTP login + optional default map preload
        self._bg_executor.submit(self._initial_http_sync)

    def _initial_http_sync(self) -> None:
        try:
            self.login()
            maps = self.list_remote_maps()
            if self.default_map_name and any(m["name"] == self.default_map_name for m in maps):
                self.select_map(self.default_map_name, start_nav=False)
        except Exception as exc:
            logger.warning("Initial Navis HTTP sync deferred (%s)", exc)

    def close(self) -> None:
        """Publish zero velocity if motion was sent, stop WS thread, shut down executor, and close HTTP client."""
        if self._sent_motion_cmd:
            try:
                self.publish_cmd_vel(0.0, 0.0, 0.0)
            except Exception:
                pass
        self._stop_evt.set()
        loop = self._ws_loop
        if loop is not None and loop.is_running():
            try:
                loop.call_soon_threadsafe(self._cancel_ws_tasks_in_loop)
            except Exception:
                pass
        if self._ws_thread is not None and self._ws_thread.is_alive():
            self._ws_thread.join(timeout=2.0)
        self._ws_thread = None
        self._bg_executor.shutdown(wait=False, cancel_futures=True)
        if self._owns_http:
            try:
                self._http.close()
            except Exception:
                pass
        with self._lock:
            self._ws_connected = False

    def is_connected(self) -> bool:
        with self._lock:
            return self._ws_connected

    # ------------------------------------------------------------------
    # HTTP Client & Auth
    # ------------------------------------------------------------------

    def login(self) -> str:
        """Authenticate against Navis HTTP /user/passport/login and cache the 24h token."""
        with self._http_lock:
            resp = self._http.post(
                "/user/passport/login",
                json={"username": self.username, "password": self.password_encoded},
            )
            resp.raise_for_status()
            body = resp.json()
            if body.get("code") != 0 or not body.get("data"):
                raise RuntimeError(f"Navis login failed: {body}")
            self._token = str(body["data"])
            self._token_mono = time.monotonic()
            return self._token

    def _ensure_token(self) -> str:
        with self._http_lock:
            # Refresh proactively after 23h
            if not self._token or (time.monotonic() - self._token_mono) > 23 * 3600:
                return self.login()
            return self._token

    def _http_request(
        self,
        method: str,
        path: str,
        *,
        params: dict[str, Any] | None = None,
        json_body: Any | None = None,
        binary: bool = False,
    ) -> Any:
        """Execute an authenticated Navis HTTP request with automatic re-login on 401/403."""
        for attempt in range(2):
            token = self._ensure_token()
            headers = {"Authorization": token}
            with self._http_lock:
                resp = self._http.request(
                    method,
                    path,
                    params=params,
                    json=json_body,
                    headers=headers,
                )
            if resp.status_code in (401, 403) and attempt == 0:
                with self._http_lock:
                    self._token = ""
                continue

            resp.raise_for_status()
            if binary:
                # Some Navis deployments return JSON error even with 200 if token expired
                ctype = resp.headers.get("content-type", "").lower()
                if "application/json" in ctype:
                    body = resp.json()
                    if body.get("code") in (401, 403) and attempt == 0:
                        with self._http_lock:
                            self._token = ""
                        continue
                    raise RuntimeError(f"Navis binary endpoint {path} returned JSON error: {body}")
                return resp.content

            body = resp.json()
            code = body.get("code")
            if code in (401, 403) and attempt == 0:
                with self._http_lock:
                    self._token = ""
                continue
            return body

        raise RuntimeError(f"Navis HTTP request failed after re-login: {method} {path}")

    def slam_operate(
        self,
        op_type: str,
        id_type: str,
        file_name: str = "",
        map_operate: bool = False,
    ) -> dict[str, Any]:
        """Call POST /slam_operate on Navis."""
        payload = {
            "opType": op_type,
            "idType": id_type,
            "fileName": file_name,
            "mapOperate": bool(map_operate),
        }
        body = self._http_request("POST", "/slam_operate", json_body=payload)
        return body if isinstance(body, dict) else {"code": 0, "data": body}

    def list_remote_maps(self) -> list[dict[str, Any]]:
        """Query GET /map_list?page=1&limit=-1&sortType=&reverse= from Navis."""
        body = self._http_request(
            "GET",
            "/map_list",
            params={"page": 1, "limit": -1, "sortType": "", "reverse": ""},
        )
        if body.get("code") != 0:
            raise RuntimeError(f"Navis /map_list error: {body}")
        raw_list = body.get("data", {}).get("mapList") or []
        parsed: list[dict[str, Any]] = []
        for item in raw_list:
            if not isinstance(item, dict):
                continue
            name = str(item.get("mapName", "")).strip()
            if not name:
                continue
            raw_tasks = item.get("tasks") or []
            tasks = [str(t) for t in raw_tasks] if isinstance(raw_tasks, list) else []
            parsed.append(
                {
                    "id": str(item.get("id", "")),
                    "name": name,
                    "map_time": str(item.get("mapTime", "")),
                    "tasks": tasks,
                }
            )
        with self._lock:
            self._remote_maps_cache = list(parsed)
        return parsed

    def select_map(self, map_name: str, start_nav: bool = False) -> dict[str, Any]:
        """Download Navis map metadata & PNG, switch active map, and optionally start navigation."""
        name = map_name.strip()
        if not name:
            return {"ok": False, "message": "地图名称不能为空"}

        info_body = self._http_request("GET", "/map_info", params={"mapName": name})
        if info_body.get("code") != 0:
            return {"ok": False, "message": f"获取地图信息失败: {info_body.get('msg', info_body)}"}
        map_info = info_body.get("data", {}).get("mapInfo") or {}
        width = int(map_info.get("gridWidth", 0))
        height = int(map_info.get("gridHeight", 0))
        resolution = float(map_info.get("resolution", 0.05))
        origin_x = float(map_info.get("originX", 0.0))
        origin_y = float(map_info.get("originY", 0.0))

        png_bytes: bytes = self._http_request("GET", "/downloadpng", params={"mapName": name}, binary=True)
        if not png_bytes or not png_bytes.startswith(b"\x89PNG"):
            return {"ok": False, "message": f"下载地图 PNG 失败: {name}"}

        # Fallback width/height from PNG header if map_info omitted them
        if width <= 0 or height <= 0:
            img = cv2.imdecode(np.frombuffer(png_bytes, np.uint8), cv2.IMREAD_UNCHANGED)
            if img is not None:
                height, width = int(img.shape[0]), int(img.shape[1])

        nav_started = False
        nav_msg = ""
        if start_nav:
            op_resp = self.slam_operate("start", "navigation", file_name=name, map_operate=False)
            nav_started = op_resp.get("code") == 0
            if not nav_started:
                nav_msg = f"（启动导航返回: {op_resp.get('msg', op_resp)}）"

        with self._lock:
            self._map_version += 1
            self._remote_map_meta = OccupancyMapMeta(
                width=width,
                height=height,
                resolution=resolution,
                origin_x=origin_x,
                origin_y=origin_y,
                version=self._map_version,
            )
            self._remote_map_png = png_bytes
            self._active_map_name = name
            self._map_source = "remote"
            if start_nav:
                self._robot_mode = "nav"
                self._mapping_active = False
                self._record_and_map_started = False
            meta_copy = self._remote_map_meta.model_copy()

        action_label = f"已加载地图「{name}」并启动导航{nav_msg}" if start_nav else f"已加载 Navis 地图「{name}」"
        return {
            "ok": True,
            "map_name": name,
            "started_nav": nav_started,
            "meta": meta_copy.model_dump(),
            "message": action_label,
        }

    def set_robot_mode(self, mode: str, map_name: str | None = None) -> dict[str, Any]:
        """Coordinate Navis /slam_operate mode transitions and live vs remote map display."""
        mode_norm = str(mode).lower()
        if mode_norm not in ("mapping", "nav", "idle"):
            return {"ok": False, "message": f"不支持的机器人模式: {mode!r}"}

        if mode_norm == "mapping":
            target_name = (map_name or self._pending_map_name or "explore_live").strip()
            with self._lock:
                self._robot_mode = "mapping"
                self._map_source = "live"
                self._map_version += 1
                self._pending_map_name = target_name
            op_ok = False
            op_note = ""
            try:
                resp = self.slam_operate("start", "record_and_map", file_name=target_name, map_operate=False)
                op_ok = resp.get("code") == 0
                if op_ok:
                    with self._lock:
                        self._mapping_active = True
                        self._record_and_map_started = True
                else:
                    op_note = f" (Navis: {resp.get('msg', resp)})"
            except Exception as exc:
                op_note = f" (离线建图预览: {exc})"
            return {
                "ok": True,
                "mode": "mapping",
                "slam_started": op_ok,
                "message": f"已切换到建图探索模式{op_note}",
            }

        if mode_norm == "nav":
            target_map = (map_name or "").strip()
            if not target_map:
                with self._lock:
                    target_map = self._active_map_name or self.default_map_name or ""
            if not target_map:
                try:
                    maps = self.list_remote_maps()
                    if maps:
                        target_map = maps[0]["name"]
                except Exception:
                    target_map = ""

            if target_map:
                res = self.select_map(target_map, start_nav=True)
                res["mode"] = "nav"
                return res

            with self._lock:
                self._robot_mode = "nav"
                self._mapping_active = False
                self._record_and_map_started = False
            try:
                resp = self.slam_operate("start", "navigation", file_name="", map_operate=False)
                ok = resp.get("code") == 0
                return {
                    "ok": ok,
                    "mode": "nav",
                    "message": "已切换到导航模式" if ok else f"启动导航失败: {resp.get('msg', resp)}",
                }
            except Exception as exc:
                return {"ok": False, "mode": "nav", "message": f"启动导航异常: {exc}"}

        # idle -> close_all
        self.publish_cmd_vel(0.0, 0.0, 0.0)
        with self._lock:
            self._robot_mode = "idle"
            self._mapping_active = False
            self._record_and_map_started = False
        try:
            resp = self.slam_operate("stop", "close_all", file_name="", map_operate=False)
            ok = resp.get("code") == 0
            return {
                "ok": ok,
                "mode": "idle",
                "message": "已切换到待机模式 (close_all)" if ok else f"切换待机返回: {resp.get('msg', resp)}",
            }
        except Exception as exc:
            return {"ok": True, "mode": "idle", "message": f"已切换到本地待机模式 ({exc})"}

    def finish_and_save_mapping(self, map_name: str) -> dict[str, Any]:
        """Stop Navis record_and_map, trigger 2D map export (best-effort), and reload remote map."""
        name = map_name.strip() or "explore_map"
        self.publish_cmd_vel(0.0, 0.0, 0.0)
        stop_resp: dict[str, Any] = {}
        map2d_resp: dict[str, Any] = {}
        try:
            stop_resp = self.slam_operate("stop", "record_and_map", file_name=name, map_operate=False)
        except Exception as exc:
            stop_resp = {"code": -1, "msg": str(exc)}

        try:
            map2d_resp = self.slam_operate("start", "map_2d", file_name=name, map_operate=False)
        except Exception as exc:
            map2d_resp = {"code": -1, "msg": str(exc)}

        with self._lock:
            self._mapping_active = False
            self._record_and_map_started = False

        remote_maps: list[dict[str, Any]] = []
        loaded_remote = False
        try:
            remote_maps = self.list_remote_maps()
            if any(m["name"] == name for m in remote_maps):
                sel = self.select_map(name, start_nav=False)
                loaded_remote = bool(sel.get("ok"))
        except Exception as exc:
            logger.warning("Post-mapping refresh failed for %s: %s", name, exc)

        msg = (
            f"建图已保存并加载 Navis 地图「{name}」"
            if loaded_remote
            else f"已请求保存 Navis 建图「{name}」（若正在后台生成 2D 地图，稍后可在地图列表刷新加载）"
        )
        return {
            "ok": True,
            "map_name": name,
            "loaded_remote": loaded_remote,
            "maps": remote_maps,
            "stop_response": stop_resp,
            "map2d_response": map2d_resp,
            "message": msg,
        }

    def reset_live_map(self) -> dict[str, Any]:
        """Reset the online incremental occupancy map centered on the robot's current pose."""
        with self._lock:
            pose = self._base_pose.model_copy()
        self._live_mapper.reset(center_pose=pose)
        with self._lock:
            self._map_source = "live"
            self._map_version += 1
            ver = self._map_version
        return {"ok": True, "map_version": ver, "message": "已重置实时探索地图"}

    def set_initial_pose(self, x: float, y: float, yaw: float) -> dict[str, Any]:
        """Publish initial pose via both WS /initialpose (with quaternion) and HTTP /initialpose."""
        qz, qw = _yaw_to_quat_zw(float(yaw))
        cov = [0.0] * 36
        cov[0] = 0.25
        cov[7] = 0.25
        cov[35] = 0.0685
        ws_msg = {
            "op": "publish",
            "topic": "/initialpose",
            "msg": {
                "header": {"frame_id": "map"},
                "pose": {
                    "pose": {
                        "position": {"x": float(x), "y": float(y), "z": 0.0},
                        "orientation": {"x": 0.0, "y": 0.0, "z": qz, "w": qw},
                    },
                    "covariance": cov,
                },
            },
        }
        self._enqueue_ws(ws_msg)

        http_ok = False
        http_msg = ""
        try:
            body = self._http_request("POST", "/initialpose", json_body={"x": float(x), "y": float(y), "z": 0})
            http_ok = body.get("code") == 0
            if not http_ok:
                http_msg = str(body.get("msg", body))
        except Exception as exc:
            http_msg = str(exc)

        return {
            "ok": True,
            "ws_published": True,
            "http_ok": http_ok,
            "message": f"已下发初始位姿 ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}°)"
            + (f" [{http_msg}]" if http_msg and not http_ok else ""),
        }

    # ------------------------------------------------------------------
    # Downstream Control Publishers (RosNavAdapter surface)
    # ------------------------------------------------------------------

    def _trigger_auto_mapping_bg(self) -> None:
        with self._lock:
            if self._record_and_map_started or self._auto_mapping_pending:
                return
            self._auto_mapping_pending = True
            target_name = self._pending_map_name or "explore_live"

        def _worker() -> None:
            started = False
            try:
                resp = self.slam_operate("start", "record_and_map", file_name=target_name, map_operate=False)
                started = resp.get("code") == 0
            except Exception as exc:
                logger.debug("Background auto-mapping start skipped: %s", exc)
            finally:
                with self._lock:
                    self._auto_mapping_pending = False
                    if started:
                        self._record_and_map_started = True
                        self._mapping_active = True

        try:
            self._bg_executor.submit(_worker)
        except RuntimeError:
            with self._lock:
                self._auto_mapping_pending = False

    def _make_cmd_vel_msg(self, vx: float, vy: float, wz: float) -> dict[str, Any]:
        return {
            "op": "publish",
            "topic": self.cmd_vel_topic,
            "msg": {
                "linear": {"x": float(vx), "y": float(vy), "z": 0.0},
                "angular": {"x": 0.0, "y": 0.0, "z": float(wz)},
            },
        }

    def _clear_pending_vel_locked(self) -> None:
        self._latest_vel = None
        self._vel_signal_pending = False

    def publish_cmd_vel(self, vx: float, vy: float, wz: float) -> None:
        """Publish geometry_msgs/Twist to /run_management/virtual_joy (latest-only with TTL).

        Never buffers stale non-zero velocity commands while WS is disconnected so reconnects
        cannot replay expired motion commands.
        """
        moving = abs(vx) > 1e-4 or abs(vy) > 1e-4 or abs(wz) > 1e-4
        with self._lock:
            if not self._ws_connected:
                self._clear_pending_vel_locked()
                self._need_zero_on_reconnect = True
                if not moving:
                    self._last_base_stop_status = (
                        False,
                        "failed",
                        f"Navis WebSocket ({self.ws_url}) 未连接，无法下发零速停机指令",
                    )
                return
            if moving:
                self._sent_motion_cmd = True
            else:
                self._last_base_stop_status = (
                    True,
                    "sent_unconfirmed",
                    "零速指令已通过 Navis WebSocket 发送（待底盘确认）",
                )
            should_start = (
                moving
                and self.auto_mapping_on_explore
                and self._robot_mode == "mapping"
                and not self._record_and_map_started
                and not self._auto_mapping_pending
            )
            ttl = self._cmd_vel_ttl_s if moving else max(5.0, self._cmd_vel_ttl_s)
            self._latest_vel = (float(vx), float(vy), float(wz), time.monotonic() + ttl)
            need_signal = not self._vel_signal_pending
            if need_signal:
                self._vel_signal_pending = True

        if should_start:
            self._trigger_auto_mapping_bg()
        if need_signal:
            self._enqueue_ws({"_kind": "vel_slot"})

    def publish_nav_goal(self, x: float, y: float, yaw: float) -> dict[str, Any]:
        """Dispatch single-point realtime navigation goal via HTTP POST /realtime_task.

        CRITICAL: Navis ``theta`` is in DEGREES whereas console ``yaw`` is in RADIANS.
        """
        theta_deg = round(math.degrees(float(yaw)), 3)
        payload = {
            "loopTime": 1,
            "mode": "point",
            "points": [
                {
                    "position": {"x": float(x), "y": float(y), "theta": theta_deg},
                    "isNew": False,
                    "cpx": 0,
                    "cpy": 0,
                }
            ],
        }
        body = self._http_request("POST", "/realtime_task", json_body=payload)
        if isinstance(body, dict) and body.get("code") != 0:
            raise RuntimeError(f"Navis /realtime_task rejected goal: {body.get('msg', body)}")
        with self._lock:
            self._robot_mode = "nav"
            self._nav_status = "navigating"
        return body if isinstance(body, dict) else {"code": 0}

    def cancel_nav(self) -> None:
        """Cancel active Navis task via /run_management/navi_task/cancel + zero virtual_joy."""
        with self._lock:
            connected = self._ws_connected
            if not connected:
                self._need_zero_on_reconnect = True
                self._last_nav_cancel_status = (
                    False,
                    "failed",
                    f"Navis WebSocket ({self.ws_url}) 未连接，无法发送导航取消指令",
                )
                self._last_base_stop_status = (
                    False,
                    "failed",
                    f"Navis WebSocket ({self.ws_url}) 未连接，无法下发零速停机指令",
                )
                self._nav_status = "canceled"
                self._nav_path = []
                return
            self._last_nav_cancel_status = (
                True,
                "sent_unconfirmed",
                "Navis 导航取消与零速指令已发送（待回执确认）",
            )
            self._nav_status = "canceled"
            self._nav_path = []

        self._enqueue_ws(
            {
                "op": "publish",
                "topic": "/run_management/navi_task/cancel",
                "msg": {"stamp": {"secs": 0, "nsecs": 0}, "id": ""},
            }
        )
        self.publish_cmd_vel(0.0, 0.0, 0.0)

    def get_last_base_stop_status(self) -> tuple[bool, str]:
        with self._lock:
            ok, _level, msg = self._last_base_stop_status
            return ok, msg

    def get_last_base_stop_detail(self) -> tuple[bool, str, str]:
        with self._lock:
            return self._last_base_stop_status

    def get_last_nav_cancel_status(self) -> tuple[bool, str]:
        with self._lock:
            ok, _level, msg = self._last_nav_cancel_status
            return ok, msg

    def get_last_nav_cancel_detail(self) -> tuple[bool, str, str]:
        with self._lock:
            return self._last_nav_cancel_status

    def publish_lift_target(self, height_m: float) -> None:
        """No-op: lift column control stays untouched per project rules."""
        return None

    def publish_arm_joints(
        self,
        side: str,
        joints_rad: list[float],
        gripper_width_m: float | None = None,
    ) -> None:
        """No-op: Navis base adapter does not drive dual arms."""
        return None

    # ------------------------------------------------------------------
    # Thread-Safe Getters (RosNavAdapter surface + Navis extensions)
    # ------------------------------------------------------------------

    def get_base_pose(self) -> Pose2D:
        with self._lock:
            return self._base_pose.model_copy()

    def get_base_odom_vel(self) -> tuple[float, float, float]:
        with self._lock:
            return self._odom_vel

    def get_base_status(self) -> dict[str, Any]:
        now = time.monotonic()
        with self._lock:
            fresh_status = self._last_base_status_mono > 0 and (now - self._last_base_status_mono) < 6.0
            fresh_odom = self._last_odom_mono > 0 and (now - self._last_odom_mono) < 6.0
            sensor_off = self._sensor_base_status.upper() == "OFF"
            online = (fresh_status or fresh_odom) and not (sensor_off and not fresh_status)
            return {
                "online": online,
                "control_mode": self._control_mode,
                "base_state": self._base_state,
                "fault_code": self._fault_code,
                "fault_sentence": self._fault_sentence,
                "battery_voltage_v": self._battery_voltage_v,
            }

    def get_nav_runtime_status(self) -> dict[str, Any]:
        with self._lock:
            return {
                "status": self._nav_status,
                "status_text": self._nav_status_text,
                "active_map_name": self._active_map_name,
                "localization_lost": self._localization_lost,
                "mapping_active": self._mapping_active or (self._robot_mode == "mapping" and self._map_source == "live"),
                "map_progress_pct": self._map_progress_pct,
                "progress": self._nav_progress,
                "map_source": self._map_source,
            }

    def get_lidar_state(self) -> tuple[list[float], list[list[float]]]:
        with self._lock:
            return list(self._lidar_sectors), [list(p) for p in self._scan_xy_map]

    def get_map_meta(self) -> OccupancyMapMeta:
        with self._lock:
            source = self._map_source
            ver = self._map_version
            remote_meta = self._remote_map_meta
        if source == "live":
            if self._live_mapper.render_if_dirty():
                with self._lock:
                    self._map_version += 1
                    ver = self._map_version
            return self._live_mapper.get_meta(ver)
        meta = remote_meta.model_copy()
        meta.version = ver
        return meta

    def get_map_png(self) -> bytes:
        with self._lock:
            source = self._map_source
            remote_png = self._remote_map_png
        if source == "live":
            if self._live_mapper.render_if_dirty():
                with self._lock:
                    self._map_version += 1
            return self._live_mapper.get_png()
        return remote_png

    def get_nav_path(self) -> list[list[float]]:
        with self._lock:
            return [list(p) for p in self._nav_path]

    def get_battery_pct(self) -> float:
        with self._lock:
            return self._battery_pct

    def get_lift_height_m(self) -> float | None:
        return None

    def get_arm_joint_state(self, side: str) -> tuple[list[float], float] | None:
        return None

    def get_camera_jpeg(self, camera_id: str, depth: bool = False) -> bytes:
        if camera_id not in CAMERA_IDS:
            camera_id = "scene"
        with self._lock:
            return self._cam_depth_jpeg[camera_id] if depth else self._cam_rgb_jpeg[camera_id]

    def query_depth(self, camera_id: str, u: float, v: float) -> DepthQueryResponse:
        if camera_id not in CAMERA_IDS:
            return DepthQueryResponse(camera_id=camera_id, u=u, v=v, valid=False)
        with self._lock:
            depth_m = self._cam_depth_m.get(camera_id)
            depth_copy = None if depth_m is None else depth_m.copy()
        if depth_copy is None:
            return DepthQueryResponse(camera_id=camera_id, u=u, v=v, valid=False)
        fov_h = float(self.cams_cfg.get(camera_id, {}).get("fov_h_deg", 72.0))
        return query_depth_from_array(camera_id, depth_copy, u, v, fov_h_deg=fov_h)

    def ingest_camera_rgb(self, camera_id: str, bgr: np.ndarray) -> None:
        if camera_id not in CAMERA_IDS:
            return
        ok, buf = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality])
        if ok:
            with self._lock:
                self._cam_rgb_jpeg[camera_id] = buf.tobytes()

    def ingest_camera_depth(self, camera_id: str, depth_m: np.ndarray) -> None:
        if camera_id not in CAMERA_IDS:
            return
        preview = render_depth_preview_jpeg(depth_m)
        with self._lock:
            self._cam_depth_m[camera_id] = depth_m.astype(np.float32, copy=True)
            if preview:
                self._cam_depth_jpeg[camera_id] = preview

    # ------------------------------------------------------------------
    # WebSocket Transport & Message Ingestion
    # ------------------------------------------------------------------

    def _enqueue_ws(self, msg: dict[str, Any]) -> None:
        loop = self._ws_loop
        q = self._ws_send_queue
        if loop is None or q is None or not loop.is_running():
            return

        def _put() -> None:
            if q.full():
                try:
                    q.get_nowait()
                except asyncio.QueueEmpty:
                    pass
            q.put_nowait(msg)

        try:
            loop.call_soon_threadsafe(_put)
        except Exception:
            pass

    def _cancel_ws_tasks_in_loop(self) -> None:
        loop = self._ws_loop
        if loop is None:
            return
        for task in asyncio.all_tasks(loop):
            task.cancel()

    def _run_ws_loop(self) -> None:
        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)
        self._ws_loop = loop
        self._ws_send_queue = asyncio.Queue(maxsize=128)
        try:
            loop.run_until_complete(self._ws_reconnect_loop())
        except asyncio.CancelledError:
            pass
        finally:
            try:
                pending = asyncio.all_tasks(loop)
                for task in pending:
                    task.cancel()
                if pending:
                    loop.run_until_complete(asyncio.gather(*pending, return_exceptions=True))
            except Exception:
                pass
            loop.close()
            self._ws_loop = None
            self._ws_send_queue = None

    async def _ws_reconnect_loop(self) -> None:
        backoff = 0.5
        while not self._stop_evt.is_set():
            client_id = f"lunarbot-{uuid.uuid4().hex[:10]}"
            try:
                async with websockets.connect(
                    self.ws_url,
                    open_timeout=4.0,
                    ping_interval=None,
                    max_size=16 * 1024 * 1024,
                ) as ws:
                    with self._lock:
                        self._ws_connected = True
                    backoff = 0.5
                    logger.info("Connected to Navis WS at %s (client_id=%s)", self.ws_url, client_id)

                    # Mandatory immediate ping + topic advertisements & subscriptions
                    await ws.send(
                        json.dumps(
                            {"op": "ping", "id": client_id, "timeStamp": str(int(time.time() * 1000))}
                        )
                    )
                    for topic, msg_type in (
                        (self.cmd_vel_topic, "geometry_msgs/Twist"),
                        ("/run_management/navi_task/cancel", "actionlib_msgs/GoalID"),
                        ("/initialpose", "geometry_msgs/PoseWithCovarianceStamped"),
                    ):
                        await ws.send(json.dumps({"op": "advertise", "topic": topic, "type": msg_type}))

                    for topic, msg_type in NAVIS_WS_SUBSCRIPTIONS:
                        sub: dict[str, Any] = {"op": "subscribe", "id": f"sub:{topic}", "topic": topic}
                        if msg_type:
                            sub["type"] = msg_type
                        if topic == "/points_raw":
                            sub["throttle_rate"] = 150
                            sub["queue_length"] = 1
                        await ws.send(json.dumps(sub))

                    ping_task = asyncio.create_task(self._ws_ping_loop(ws, client_id))
                    send_task = asyncio.create_task(self._ws_sender_loop(ws))
                    recv_task = asyncio.create_task(self._ws_receiver_loop(ws))

                    done, pending = await asyncio.wait(
                        {ping_task, send_task, recv_task},
                        return_when=asyncio.FIRST_COMPLETED,
                    )
                    for task in pending:
                        task.cancel()
                    await asyncio.gather(*pending, return_exceptions=True)
                    for task in done:
                        if not task.cancelled():
                            exc = task.exception()
                            if exc is not None:
                                raise exc
            except asyncio.CancelledError:
                break
            except Exception as exc:
                logger.warning("Navis WS disconnected (%s); retrying in %.1fs", exc, backoff)
            finally:
                with self._lock:
                    if self._sent_motion_cmd:
                        self._need_zero_on_reconnect = True
                    self._ws_connected = False
                    self._last_base_status_mono = 0.0
                    self._clear_pending_vel_locked()
                # Drain any stale queued velocity wakes so reconnect never replays pre-drop motion
                q = self._ws_send_queue
                if q is not None:
                    kept: list[dict[str, Any]] = []
                    while True:
                        try:
                            item = q.get_nowait()
                        except asyncio.QueueEmpty:
                            break
                        if item.get("_kind") != "vel_slot" and item.get("topic") != self.cmd_vel_topic:
                            kept.append(item)
                    for item in kept:
                        try:
                            q.put_nowait(item)
                        except asyncio.QueueFull:
                            break

            if self._stop_evt.is_set():
                break
            await asyncio.sleep(backoff)
            backoff = min(2.5, backoff * 1.5)

    async def _ws_ping_loop(self, ws: Any, client_id: str) -> None:
        interval = max(0.2, self.ping_interval_s)
        while not self._stop_evt.is_set():
            await asyncio.sleep(interval)
            if self._stop_evt.is_set():
                break
            await ws.send(
                json.dumps({"op": "ping", "id": client_id, "timeStamp": str(int(time.time() * 1000))})
            )

    async def _ws_sender_loop(self, ws: Any) -> None:
        assert self._ws_send_queue is not None
        with self._lock:
            send_zero = self._need_zero_on_reconnect
            self._need_zero_on_reconnect = False
            # Drop any pre-connect expired non-zero velocity slot
            if self._latest_vel is not None:
                vx, vy, wz, exp = self._latest_vel
                moving = abs(vx) > 1e-4 or abs(vy) > 1e-4 or abs(wz) > 1e-4
                if moving and time.monotonic() > exp:
                    self._clear_pending_vel_locked()
        if send_zero:
            await ws.send(json.dumps(self._make_cmd_vel_msg(0.0, 0.0, 0.0)))

        while not self._stop_evt.is_set():
            msg = await self._ws_send_queue.get()
            if msg.get("_kind") == "vel_slot":
                with self._lock:
                    slot = self._latest_vel
                    self._latest_vel = None
                    self._vel_signal_pending = False
                if slot is None:
                    continue
                vx, vy, wz, expires_mono = slot
                moving = abs(vx) > 1e-4 or abs(vy) > 1e-4 or abs(wz) > 1e-4
                if moving and time.monotonic() > expires_mono:
                    continue
                await ws.send(json.dumps(self._make_cmd_vel_msg(vx, vy, wz)))
                continue

            if msg.get("topic") == self.cmd_vel_topic:
                exp_opt = msg.get("_expires_mono")
                if exp_opt is not None and time.monotonic() > float(exp_opt):
                    continue
                clean_msg = {k: v for k, v in msg.items() if not str(k).startswith("_")}
                await ws.send(json.dumps(clean_msg))
                continue

            await ws.send(json.dumps(msg))

    async def _ws_receiver_loop(self, ws: Any) -> None:
        async for raw in ws:
            if self._stop_evt.is_set():
                break
            try:
                if isinstance(raw, (bytes, bytearray)):
                    try:
                        import cbor2  # type: ignore

                        parsed = cbor2.loads(raw)
                    except ImportError:
                        continue
                else:
                    parsed = json.loads(raw)
                if isinstance(parsed, dict):
                    self.ingest_ws_message(parsed)
            except Exception as exc:
                logger.debug("Ignored malformed Navis WS message: %s", exc)

    def ingest_ws_message(self, msg: dict[str, Any]) -> None:
        """Parse a single Navis rosbridge JSON/CBOR message and update cached state."""
        op = msg.get("op")
        if op == "pong":
            with self._lock:
                self._last_pong_mono = time.monotonic()
            return

        topic = str(msg.get("topic", ""))
        payload = msg.get("msg")
        if not topic or payload is None:
            return
        now = time.monotonic()

        if topic in ("/interface_management/robot_status", "/dash_board/robot_status") and isinstance(payload, dict):
            self._handle_robot_status(payload, now)
        elif topic in ("/interface_management/BMS_status", "/dash_board/BMS_status") and isinstance(payload, dict):
            self._handle_bms_status(payload, now)
        elif topic == "/sensor_status" and isinstance(payload, dict):
            with self._lock:
                self._sensor_base_status = str(payload.get("base_status", ""))
        elif topic == "/slam_status" and isinstance(payload, dict):
            self._handle_slam_status(payload)
        elif topic == "/current_pose" and isinstance(payload, dict):
            pose = _extract_pose2d(payload)
            if pose is not None:
                with self._lock:
                    self._base_pose = pose
                    self._last_current_pose_mono = now
        elif topic in ("/odom", "/odom_raw") and isinstance(payload, dict):
            self._handle_odom(topic, payload, now)
        elif topic == "/scan_info" and isinstance(payload, dict):
            self._handle_scan_info(payload, now)
        elif topic == "/scan" and isinstance(payload, dict):
            self._handle_scan(payload, now)
        elif topic == "/global_scan_point" and isinstance(payload, dict):
            self._handle_global_scan_point(payload, now)
        elif topic == "/points_raw" and isinstance(payload, dict):
            self._handle_points_raw(payload, now)
        elif topic == "/run_management/global_status" and isinstance(payload, dict):
            self._handle_global_status(payload)
        elif topic == "/run_management/task_progress":
            val = payload.get("data", 0.0) if isinstance(payload, dict) else payload
            with self._lock:
                self._nav_progress = max(0.0, min(1.0, _safe_float(val, 0.0)))
        elif topic == "/run_management/visual_path" and isinstance(payload, dict):
            self._handle_visual_path(payload)
        elif topic == "/localization_lost":
            val = payload.get("data", False) if isinstance(payload, dict) else payload
            with self._lock:
                self._localization_lost = bool(val)
        elif topic == "/map_progress":
            val = payload.get("data", 0) if isinstance(payload, dict) else payload
            with self._lock:
                self._map_progress_pct = max(0, min(100, int(_safe_float(val, 0.0))))

    def _handle_robot_status(self, payload: dict[str, Any], now: float) -> None:
        lv = _safe_float(payload.get("linear_velocity"), 0.0)
        av = _safe_float(payload.get("angular_velocity"), 0.0)
        cm_raw = int(_safe_float(payload.get("control_mode"), -1))
        base_state = int(_safe_float(payload.get("base_state"), 0))
        fault_code = int(_safe_float(payload.get("fault_code"), 0))
        fault_sentence = str(payload.get("fault_code_sentence", "") or "")
        cm_str = NAVIS_CONTROL_MODE_MAP.get(cm_raw, f"mode_{cm_raw}" if cm_raw >= 0 else "unknown")

        with self._lock:
            self._last_base_status_mono = now
            self._control_mode = cm_str
            self._base_state = base_state
            self._fault_code = fault_code
            self._fault_sentence = fault_sentence
            # Update velocity fallback if /odom hasn't delivered a newer 3-DoF twist
            if (now - self._last_odom_mono) > 0.5:
                self._odom_vel = (lv, 0.0, av)

    def _handle_bms_status(self, payload: dict[str, Any], now: float) -> None:
        soc = _safe_float(payload.get("SOC", payload.get("soc")), -1.0)
        volt = _safe_float(payload.get("batteryVoltage", payload.get("battery_voltage")), -1.0)
        if volt > 200.0:
            volt = volt / 1000.0
        with self._lock:
            self._last_base_status_mono = now
            if soc >= 0.0:
                self._battery_pct = round(max(0.0, min(100.0, soc)), 1)
            if volt > 0.0:
                self._battery_voltage_v = round(volt, 2)

    def _handle_slam_status(self, payload: dict[str, Any]) -> None:
        def _entry_state(key: str) -> tuple[bool, str]:
            entry = payload.get(key)
            if isinstance(entry, dict):
                return bool(entry.get("state", False)), str(entry.get("name", "") or "")
            return bool(entry), ""

        nav_on, nav_name = _entry_state("nav")
        rec_on, _ = _entry_state("record")
        m3d_on, _ = _entry_state("mapping_3d")
        m2d_on, _ = _entry_state("mapping_2d")

        with self._lock:
            self._mapping_active = rec_on or m3d_on or m2d_on
            if rec_on:
                self._record_and_map_started = True
            if nav_on and nav_name:
                self._active_map_name = nav_name

    def _handle_odom(self, topic: str, payload: dict[str, Any], now: float) -> None:
        pose = _extract_pose2d(payload)
        twist_wrap = payload.get("twist") or {}
        twist = twist_wrap.get("twist", twist_wrap) if isinstance(twist_wrap, dict) else {}
        lin = twist.get("linear") or {}
        ang = twist.get("angular") or {}
        vx = _safe_float(lin.get("x"), 0.0)
        vy = _safe_float(lin.get("y"), 0.0)
        wz = _safe_float(ang.get("z"), 0.0)

        with self._lock:
            self._odom_vel = (vx, vy, wz)
            self._last_odom_mono = now
            if pose is None:
                return
            # Prefer /current_pose when recent; prefer /odom over /odom_raw when recent
            if topic == "/odom":
                if (now - self._last_current_pose_mono) > 1.5:
                    self._base_pose = pose
            else:  # /odom_raw
                if (now - self._last_current_pose_mono) > 1.5 and self._robot_mode != "nav":
                    self._base_pose = pose
                elif (now - self._last_current_pose_mono) > 2.5:
                    self._base_pose = pose

    def _handle_scan_info(self, payload: dict[str, Any], now: float) -> None:
        odom_pose = _extract_pose2d(payload.get("odom_pose"))
        scan_pose = _extract_pose2d(payload.get("scan_pose"))
        if odom_pose is not None:
            with self._lock:
                self._base_pose = odom_pose
                self._last_current_pose_mono = now
                self._last_odom_mono = now

        scan_msg = payload.get("scan")
        if isinstance(scan_msg, dict):
            self._handle_scan(scan_msg, now, pose_override=scan_pose or odom_pose)

    def _handle_scan(
        self,
        payload: dict[str, Any],
        now: float,
        *,
        pose_override: Pose2D | None = None,
    ) -> None:
        raw_ranges = payload.get("ranges")
        if not isinstance(raw_ranges, list) or not raw_ranges:
            return
        ranges = _parse_scan_ranges(raw_ranges)
        angle_min = _safe_float(payload.get("angle_min"), -math.pi)
        angle_inc = _safe_float(payload.get("angle_increment"), 0.0)
        range_min = max(0.05, _safe_float(payload.get("range_min"), 0.15))
        range_max = _safe_float(payload.get("range_max"), 8.0)
        if range_max <= range_min:
            range_max = 8.0

        with self._lock:
            pose = pose_override.model_copy() if pose_override is not None else self._base_pose.model_copy()
            live_active = self._map_source == "live" and self._robot_mode == "mapping"

        sectors, pts = laserscan_to_sectors(
            ranges,
            angle_min=angle_min,
            angle_increment=angle_inc,
            robot_pose=pose,
            range_min=range_min,
            range_max=min(12.0, range_max),
            lidar_offset_xy=self.lidar_offset_xy,
            self_filter_box_xy=self.lidar_self_filter_box_xy,
        )
        with self._lock:
            self._lidar_sectors = sectors
            self._scan_xy_map = pts
            self._last_scan_mono = now

        if live_active:
            updated = self._live_mapper.update_laserscan(
                pose,
                ranges,
                angle_min=angle_min,
                angle_increment=angle_inc,
                range_min=range_min,
                range_max=min(10.0, range_max),
                now=now,
            )
            if updated:
                with self._lock:
                    self._map_version += 1

    def _handle_global_scan_point(self, payload: dict[str, Any], now: float) -> None:
        raw_pts = payload.get("points")
        if not isinstance(raw_pts, list) or not raw_pts:
            return
        with self._lock:
            pose = self._base_pose.model_copy()
            live_active = self._map_source == "live" and self._robot_mode == "mapping"
            have_fresh_scan = (now - self._last_scan_mono) < 0.8

        all_xy: list[list[float]] = []
        sector_mins = [6.0] * 8
        ca, sa = math.cos(-pose.yaw), math.sin(-pose.yaw)

        for pt in raw_pts:
            if not isinstance(pt, dict):
                continue
            mx = _safe_float(pt.get("x"), float("nan"))
            my = _safe_float(pt.get("y"), float("nan"))
            if not (math.isfinite(mx) and math.isfinite(my)):
                continue
            all_xy.append([round(mx, 3), round(my, 3)])
            if not have_fresh_scan:
                dx = mx - pose.x
                dy = my - pose.y
                dist = math.hypot(dx, dy)
                if 0.15 <= dist <= 6.0:
                    bx = dx * ca - dy * sa
                    by = dx * sa + dy * ca
                    sec = _angle_to_sector_idx(math.atan2(by, bx))
                    if dist < sector_mins[sec]:
                        sector_mins[sec] = dist

        if not all_xy:
            return
        stride = max(1, int(math.ceil(len(all_xy) / 72.0)))
        downsampled = all_xy[::stride][:72]
        with self._lock:
            self._scan_xy_map = downsampled
            if not have_fresh_scan:
                self._lidar_sectors = [round(v, 2) for v in sector_mins]

        if live_active:
            map_stride = max(1, int(math.ceil(len(all_xy) / 180.0)))
            if self._live_mapper.update_scan_points(pose, all_xy[::map_stride], now=now):
                with self._lock:
                    self._map_version += 1

    def _handle_points_raw(self, payload: dict[str, Any], now: float) -> None:
        fields = payload.get("fields") or []
        offsets: dict[str, int] = {}
        for f in fields:
            if isinstance(f, dict) and f.get("name") in ("x", "y", "z"):
                offsets[str(f["name"])] = int(f.get("offset", 0))
        if len(offsets) < 3:
            return

        raw_data = payload.get("data")
        if isinstance(raw_data, str):
            try:
                buf = base64.b64decode(raw_data)
            except Exception:
                return
        elif isinstance(raw_data, (bytes, bytearray)):
            buf = bytes(raw_data)
        elif isinstance(raw_data, list):
            buf = bytes(int(b) & 0xFF for b in raw_data)
        else:
            return

        point_step = int(payload.get("point_step", 0))
        width = int(payload.get("width", 0))
        height = max(1, int(payload.get("height", 1)))
        is_bigendian = bool(payload.get("is_bigendian", False))
        xyz = parse_pointcloud2_xyz(
            buf,
            point_step,
            offsets["x"],
            offsets["y"],
            offsets["z"],
            width * height,
            is_bigendian=is_bigendian,
        )
        if xyz.shape[0] == 0:
            return

        with self._lock:
            pose = self._base_pose.model_copy()
            live_active = self._map_source == "live" and self._robot_mode == "mapping"

        sectors, pts_dense = pointcloud_xyz_to_sectors(
            xyz,
            robot_pose=pose,
            z_min=self.cloud_z_min,
            z_max=self.cloud_z_max,
            range_min=0.18,
            range_max=8.0,
            num_bins=180 if live_active else 72,
            lidar_offset_xy=self.lidar_offset_xy,
            self_filter_box_xy=self.lidar_self_filter_box_xy,
        )
        stride = max(1, int(math.ceil(len(pts_dense) / 72.0))) if pts_dense else 1
        pts_overlay = pts_dense[::stride][:72]
        with self._lock:
            self._lidar_sectors = sectors
            self._scan_xy_map = pts_overlay
            self._last_scan_mono = now

        if live_active and pts_dense:
            if self._live_mapper.update_scan_points(pose, pts_dense, now=now):
                with self._lock:
                    self._map_version += 1

    def _handle_global_status(self, payload: dict[str, Any]) -> None:
        code = int(_safe_float(payload.get("status"), 0))
        mapped = NAVIS_GLOBAL_STATUS_MAP.get(code, "idle")
        map_name = str(payload.get("map_name", "") or "").strip()
        text = str(payload.get("text", "") or "").strip()
        with self._lock:
            self._nav_status = mapped
            self._nav_status_text = text
            if map_name:
                self._active_map_name = map_name
            if code == 6:  # LOST
                self._localization_lost = True
            elif mapped in ("navigating", "arrived"):
                self._localization_lost = False

    def _handle_visual_path(self, payload: dict[str, Any]) -> None:
        poses = payload.get("poses") or []
        if not isinstance(poses, list):
            return
        pts: list[list[float]] = []
        stride = max(1, len(poses) // 200) if len(poses) > 200 else 1
        for item in poses[::stride]:
            pose = _extract_pose2d(item)
            if pose is not None:
                pts.append([round(pose.x, 3), round(pose.y, 3)])
        with self._lock:
            self._nav_path = pts
