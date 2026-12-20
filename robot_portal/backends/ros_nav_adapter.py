"""Real-robot ROS 2 (Humble+) / ROS 1 (Noetic) navigation, LiDAR, map & RGB-D adapter.

All ROS client libraries (``rclpy``, ``rospy``, ``tf2_ros``, message packages) are imported lazily
inside ``connect()`` so Mac development environments remain 100% ROS-free and pure helper / backend
unit tests run without ROS installed.
"""

from __future__ import annotations

import logging
import math
import os
import re
import socket
import struct
import subprocess
import threading
import time
from pathlib import Path
from typing import Any, Callable, Sequence

import cv2
import numpy as np
import yaml

from shared.protocol import CAMERA_IDS, DepthQueryResponse, OccupancyMapMeta, Pose2D

logger = logging.getLogger("robot_portal.ros_adapter")

ROS2_DISTROS = {"foxy", "galactic", "humble", "iron", "jazzy", "rolling", "ros2"}
ROS1_DISTROS = {"melodic", "noetic", "ros1"}

# action_msgs/srv/CancelGoal response return_code constants
NAV2_CANCEL_ERROR_NONE = 0
NAV2_CANCEL_ERROR_REJECTED = 1
NAV2_CANCEL_ERROR_UNKNOWN_GOAL_ID = 2
NAV2_CANCEL_ERROR_GOAL_TERMINATED = 3


def _interpret_nav2_cancel_response(resp: Any, err: Any = None) -> tuple[bool, str]:
    """Interpret a ROS 2 ``action_msgs/srv/CancelGoal`` response or transport error.

    Only ``ERROR_NONE (0)`` and ``ERROR_GOAL_TERMINATED (3)`` positively confirm
    that navigation goals are cancelled/stopped. ``ERROR_REJECTED (1)``,
    ``ERROR_UNKNOWN_GOAL_ID (2)``, missing/unknown codes, timeouts, and exceptions
    return ``(False, message)``.
    """
    if err is not None:
        return False, f"Nav2 CancelGoal error: {err}"
    if resp is None:
        return False, "Nav2 CancelGoal returned empty response"
    code = getattr(resp, "return_code", None)
    if code is None:
        return False, "Nav2 CancelGoal response missing return_code"
    try:
        code_int = int(code)
    except (TypeError, ValueError):
        return False, f"Nav2 CancelGoal invalid return_code={code!r}"

    if code_int == NAV2_CANCEL_ERROR_NONE:
        goals = getattr(resp, "goals_canceling", None)
        count = len(goals) if goals is not None else 0
        return True, f"Nav2 CancelGoal accepted (goals_canceling={count})"
    if code_int == NAV2_CANCEL_ERROR_GOAL_TERMINATED:
        return True, "Nav2 CancelGoal: goal already terminated"
    if code_int == NAV2_CANCEL_ERROR_REJECTED:
        return False, "Nav2 CancelGoal rejected by action server (ERROR_REJECTED=1)"
    if code_int == NAV2_CANCEL_ERROR_UNKNOWN_GOAL_ID:
        return False, "Nav2 CancelGoal unknown goal id (ERROR_UNKNOWN_GOAL_ID=2)"
    return False, f"Nav2 CancelGoal unexpected return_code={code_int}"


def _quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _yaw_to_quat_zw(yaw: float) -> tuple[float, float]:
    half = 0.5 * yaw
    return math.sin(half), math.cos(half)


def occupancy_grid_to_png(data: Sequence[int] | np.ndarray, width: int, height: int) -> bytes:
    """Convert ROS nav_msgs/OccupancyGrid data to grayscale PNG matching MapCanvas convention.

    ROS convention: row-major starting at map bottom-left; values -1 (unknown), 0..100 (free..occ).
    Console convention: PNG top-left origin, 254=free, 205=unknown, 0=occupied.
    """
    if width <= 0 or height <= 0:
        return b""
    arr = np.asarray(data, dtype=np.int16)
    expected = width * height
    if arr.size < expected:
        padded = np.full(expected, -1, dtype=np.int16)
        padded[: arr.size] = arr.ravel()
        arr = padded
    grid = arr[:expected].reshape((height, width))

    gray = np.full((height, width), 205, dtype=np.uint8)
    known = grid >= 0
    free = known & (grid <= 25)
    occ = known & (grid >= 65)
    mid = known & ~free & ~occ
    gray[free] = 254
    gray[occ] = 0
    if np.any(mid):
        gray[mid] = np.clip(np.round(254.0 - grid[mid].astype(np.float32) * 2.54), 1, 253).astype(np.uint8)

    flipped = np.flipud(gray)
    ok, buf = cv2.imencode(".png", flipped)
    return buf.tobytes() if ok else b""


def _angle_to_sector_idx(rel_angle_rad: float) -> int:
    deg = math.degrees(rel_angle_rad) % 360.0
    return int(((deg + 22.5) % 360.0) // 45.0) % 8


def laserscan_to_sectors(
    ranges: Sequence[float] | np.ndarray,
    angle_min: float,
    angle_increment: float,
    robot_pose: Pose2D,
    range_min: float = 0.15,
    range_max: float = 6.0,
    max_points: int = 72,
    lidar_offset_xy: tuple[float, float] = (0.0, 0.0),
    self_filter_box_xy: tuple[float, float, float, float] | None = None,
) -> tuple[list[float], list[list[float]]]:
    """Bucket a 2D LaserScan into 8 body sectors (F, FL, L, BL, B, BR, R, FR) & map XY points."""
    r_arr = np.asarray(ranges, dtype=np.float32)
    sector_mins = [float(range_max)] * 8
    raw_pts: list[list[float]] = []

    if r_arr.size == 0 or abs(angle_increment) < 1e-9:
        return [round(v, 2) for v in sector_mins], raw_pts

    angles = angle_min + np.arange(r_arr.size, dtype=np.float64) * float(angle_increment)
    valid = np.isfinite(r_arr) & (r_arr >= range_min) & (r_arr <= range_max)
    valid_idx = np.flatnonzero(valid)

    ox, oy = float(lidar_offset_xy[0]), float(lidar_offset_xy[1])
    if self_filter_box_xy is not None and valid_idx.size > 0:
        x_min, x_max, y_min, y_max = self_filter_box_xy
        vr = r_arr[valid_idx].astype(np.float64)
        va = angles[valid_idx]
        bx_all = ox + vr * np.cos(va)
        by_all = oy + vr * np.sin(va)
        outside = ~((bx_all >= x_min) & (bx_all <= x_max) & (by_all >= y_min) & (by_all <= y_max))
        valid_idx = valid_idx[outside]

    ca_pose = math.cos(robot_pose.yaw)
    sa_pose = math.sin(robot_pose.yaw)

    for idx in valid_idx:
        dist = float(r_arr[idx])
        rel_ang = float(angles[idx])
        if self_filter_box_xy is not None:
            bx = ox + dist * math.cos(rel_ang)
            by = oy + dist * math.sin(rel_ang)
            sec = _angle_to_sector_idx(math.atan2(by, bx))
        else:
            sec = _angle_to_sector_idx(rel_ang)
        if dist < sector_mins[sec]:
            sector_mins[sec] = dist

    if valid_idx.size > 0:
        stride = max(1, int(math.ceil(valid_idx.size / max(1, max_points))))
        for idx in valid_idx[::stride][:max_points]:
            dist = float(r_arr[idx])
            rel_ang = float(angles[idx])
            bx = ox + dist * math.cos(rel_ang)
            by = oy + dist * math.sin(rel_ang)
            mx = robot_pose.x + bx * ca_pose - by * sa_pose
            my = robot_pose.y + bx * sa_pose + by * ca_pose
            raw_pts.append([round(mx, 3), round(my, 3)])

    return [round(v, 2) for v in sector_mins], raw_pts


def parse_pointcloud2_xyz(
    data: bytes | bytearray | memoryview,
    point_step: int,
    x_offset: int,
    y_offset: int,
    z_offset: int,
    n_points: int,
    is_bigendian: bool = False,
) -> np.ndarray:
    """Extract (N, 3) float32 XYZ points from a packed ROS PointCloud2 binary buffer."""
    if n_points <= 0 or point_step < 12 or not data:
        return np.zeros((0, 3), dtype=np.float32)

    avail = len(data) // point_step
    count = min(int(n_points), avail)
    if count <= 0:
        return np.zeros((0, 3), dtype=np.float32)

    endian = ">" if is_bigendian else "<"
    f4 = f"{endian}f4"
    dtype = np.dtype(
        {
            "names": ["x", "y", "z"],
            "formats": [f4, f4, f4],
            "offsets": [int(x_offset), int(y_offset), int(z_offset)],
            "itemsize": int(point_step),
        }
    )
    arr = np.frombuffer(data, dtype=dtype, count=count)
    return np.column_stack((arr["x"], arr["y"], arr["z"])).astype(np.float32, copy=False)


def pointcloud_xyz_to_sectors(
    points_xyz: np.ndarray,
    robot_pose: Pose2D,
    z_min: float = 0.10,
    z_max: float = 1.40,
    range_min: float = 0.18,
    range_max: float = 6.0,
    num_bins: int = 72,
    lidar_offset_xy: tuple[float, float] = (0.0, 0.0),
    self_filter_box_xy: tuple[float, float, float, float] | None = None,
) -> tuple[list[float], list[list[float]]]:
    """Filter 3D LiDAR points by robot height slice [z_min, z_max] into 8 sectors & scan XY."""
    sector_mins = [float(range_max)] * 8
    scan_pts: list[list[float]] = []

    pts = np.asarray(points_xyz, dtype=np.float32)
    if pts.ndim != 2 or pts.shape[0] == 0 or pts.shape[1] < 3:
        return [round(v, 2) for v in sector_mins], scan_pts

    finite_mask = np.all(np.isfinite(pts[:, :3]), axis=1)
    pts = pts[finite_mask]
    if pts.shape[0] == 0:
        return [round(v, 2) for v in sector_mins], scan_pts

    z_mask = (pts[:, 2] >= z_min) & (pts[:, 2] <= z_max)
    pts = pts[z_mask]
    if pts.shape[0] == 0:
        return [round(v, 2) for v in sector_mins], scan_pts

    r = np.hypot(pts[:, 0], pts[:, 1])
    r_mask = (r >= range_min) & (r <= range_max)
    pts = pts[r_mask]
    r = r[r_mask]
    if pts.shape[0] == 0:
        return [round(v, 2) for v in sector_mins], scan_pts

    ox, oy = float(lidar_offset_xy[0]), float(lidar_offset_xy[1])
    bx_pts = pts[:, 0] + ox
    by_pts = pts[:, 1] + oy
    if self_filter_box_xy is not None:
        x_min, x_max, y_min, y_max = self_filter_box_xy
        outside = ~((bx_pts >= x_min) & (bx_pts <= x_max) & (by_pts >= y_min) & (by_pts <= y_max))
        pts = pts[outside]
        r = r[outside]
        bx_pts = bx_pts[outside]
        by_pts = by_pts[outside]
        if pts.shape[0] == 0:
            return [round(v, 2) for v in sector_mins], scan_pts

    angles = np.arctan2(by_pts, bx_pts) if self_filter_box_xy is not None else np.arctan2(pts[:, 1], pts[:, 0])
    deg = np.mod(np.degrees(angles), 360.0)
    sec_indices = (np.floor(np.mod(deg + 22.5, 360.0) / 45.0).astype(np.int32)) % 8
    for sec in range(8):
        m = sec_indices == sec
        if np.any(m):
            sector_mins[sec] = float(np.min(r[m]))

    # Keep closest obstacle point per angular bin for clean MapCanvas overlay
    bins = max(8, int(num_bins))
    bin_indices = (np.floor(deg / (360.0 / bins)).astype(np.int32)) % bins
    order = np.argsort(r)
    seen_bins: dict[int, tuple[float, float]] = {}
    for idx in order:
        b = int(bin_indices[idx])
        if b not in seen_bins:
            seen_bins[b] = (float(bx_pts[idx]), float(by_pts[idx]))
        if len(seen_bins) >= bins:
            break

    ca, sa = math.cos(robot_pose.yaw), math.sin(robot_pose.yaw)
    for b in sorted(seen_bins):
        bx, by = seen_bins[b]
        mx = robot_pose.x + bx * ca - by * sa
        my = robot_pose.y + bx * sa + by * ca
        scan_pts.append([round(mx, 3), round(my, 3)])

    return [round(v, 2) for v in sector_mins], scan_pts


def decode_ros_image_to_bgr(
    data: bytes | bytearray | memoryview,
    width: int,
    height: int,
    encoding: str,
) -> np.ndarray:
    """Decode raw ROS sensor_msgs/Image RGB/BGR/Mono payload into an OpenCV BGR uint8 image."""
    if width <= 0 or height <= 0 or not data:
        raise ValueError(f"Invalid ROS image dimensions {width}x{height}")
    enc = encoding.lower()
    if enc == "bgr8":
        return np.frombuffer(data, dtype=np.uint8, count=width * height * 3).reshape((height, width, 3)).copy()
    if enc == "rgb8":
        rgb = np.frombuffer(data, dtype=np.uint8, count=width * height * 3).reshape((height, width, 3))
        return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    if enc == "bgra8":
        bgra = np.frombuffer(data, dtype=np.uint8, count=width * height * 4).reshape((height, width, 4))
        return cv2.cvtColor(bgra, cv2.COLOR_BGRA2BGR)
    if enc == "rgba8":
        rgba = np.frombuffer(data, dtype=np.uint8, count=width * height * 4).reshape((height, width, 4))
        return cv2.cvtColor(rgba, cv2.COLOR_RGBA2BGR)
    if enc in ("mono8", "8uc1"):
        gray = np.frombuffer(data, dtype=np.uint8, count=width * height).reshape((height, width))
        return cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
    raise ValueError(f"Unsupported ROS image encoding: {encoding!r}")


def decode_depth_image(
    data: bytes | bytearray | memoryview,
    width: int,
    height: int,
    encoding: str,
    is_bigendian: bool = False,
) -> np.ndarray:
    """Decode ROS 16UC1 (mm) or 32FC1 (m) depth buffer into float32 meters (invalid -> 0.0)."""
    if width <= 0 or height <= 0 or not data:
        raise ValueError(f"Invalid ROS depth image dimensions {width}x{height}")
    enc = encoding.lower()
    endian = ">" if is_bigendian else "<"
    count = width * height
    if enc in ("16uc1", "mono16"):
        raw = np.frombuffer(data, dtype=np.dtype(f"{endian}u2"), count=count).reshape((height, width))
        depth_m = raw.astype(np.float32) * 0.001
    elif enc == "32fc1":
        raw = np.frombuffer(data, dtype=np.dtype(f"{endian}f4"), count=count).reshape((height, width))
        depth_m = raw.astype(np.float32, copy=True)
    else:
        raise ValueError(f"Unsupported ROS depth encoding: {encoding!r}")

    invalid = ~np.isfinite(depth_m) | (depth_m <= 0.0)
    depth_m[invalid] = 0.0
    return depth_m


def render_depth_preview_jpeg(
    depth_m: np.ndarray,
    min_m: float = 0.10,
    max_m: float = 3.50,
    quality: int = 85,
) -> bytes:
    """Encode float32 meter depth array into standard Turbo false-color JPEG (red=near, blue=far)."""
    h, w = depth_m.shape[:2]
    valid = np.isfinite(depth_m) & (depth_m > 0.05) & (depth_m < 10.0)

    # Auto-stretch display range to scene depth (p2..p98, >=0.6m span) for crisp near/mid contrast
    near_m = float(min_m)
    far_m = float(max_m)
    if np.any(valid):
        vals = depth_m[valid]
        p2, p98 = np.percentile(vals, (2.0, 98.0))
        near_m = max(0.10, math.floor(float(p2) * 10.0) / 10.0)
        far_m = min(float(max_m), math.ceil(max(float(p98), near_m + 0.60) * 10.0) / 10.0)
        if far_m - near_m < 0.40:
            far_m = min(float(max_m), near_m + 0.60)

    span = max(0.2, far_m - near_m)
    # Standard RealSense / robotics convention: near = warm red (255), far = deep blue (0)
    norm = np.clip((np.where(valid, depth_m, far_m) - near_m) / span, 0.0, 1.0)
    u8 = np.round((1.0 - norm) * 255.0).astype(np.uint8)
    cmap_id = getattr(cv2, "COLORMAP_TURBO", cv2.COLORMAP_JET)
    frame = cv2.applyColorMap(u8, cmap_id)
    frame[~valid] = (24, 24, 28)

    # High-contrast top HUD banner + Turbo colorbar + large readable range label
    scale = max(0.75, min(1.25, h / 560.0))
    bar_h = max(38, int(round(46 * scale)))
    overlay = frame[:bar_h, :].copy()
    cv2.rectangle(overlay, (0, 0), (w, bar_h), (16, 18, 22), -1)
    cv2.addWeighted(overlay, 0.72, frame[:bar_h, :], 0.28, 0.0, frame[:bar_h, :])

    # Mini near(red)->far(blue) legend strip
    cb_w = max(90, min(180, int(w * 0.20)))
    cb_h = max(12, int(round(14 * scale)))
    cb_x = 14
    cb_y = (bar_h - cb_h) // 2
    grad = np.linspace(255, 0, cb_w, dtype=np.uint8)[None, :]
    grad_rgb = cv2.applyColorMap(np.repeat(grad, cb_h, axis=0), cmap_id)
    if cb_x + cb_w < w - 10 and cb_y + cb_h < bar_h:
        frame[cb_y : cb_y + cb_h, cb_x : cb_x + cb_w] = grad_rgb
        cv2.rectangle(frame, (cb_x, cb_y), (cb_x + cb_w, cb_y + cb_h), (235, 235, 235), 1)

    label = f"NEAR {near_m:.1f}m  ->  FAR {far_m:.1f}m"
    text_x = cb_x + cb_w + 14
    text_y = int(round(bar_h * 0.68))
    thickness = 2 if scale >= 0.85 else 1
    cv2.putText(
        frame,
        label,
        (text_x, text_y),
        cv2.FONT_HERSHEY_SIMPLEX,
        scale * 0.78,
        (0, 0, 0),
        thickness + 2,
        cv2.LINE_AA,
    )
    cv2.putText(
        frame,
        label,
        (text_x, text_y),
        cv2.FONT_HERSHEY_SIMPLEX,
        scale * 0.78,
        (255, 255, 255),
        thickness,
        cv2.LINE_AA,
    )

    ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    return buf.tobytes() if ok else b""


def query_depth_from_array(
    camera_id: str,
    depth_m: np.ndarray,
    u: float,
    v: float,
    fov_h_deg: float = 72.0,
) -> DepthQueryResponse:
    """Compute robust 3x3 median metric depth and pinhole camera-frame 3D point at normalized (u, v)."""
    if depth_m.ndim != 2 or depth_m.size == 0:
        return DepthQueryResponse(camera_id=camera_id, u=u, v=v, valid=False)

    h, w = depth_m.shape
    px = max(0, min(w - 1, int(round(u * (w - 1)))))
    py = max(0, min(h - 1, int(round(v * (h - 1)))))
    patch = depth_m[max(0, py - 1) : min(h, py + 2), max(0, px - 1) : min(w, px + 2)]
    valid_vals = patch[np.isfinite(patch) & (patch > 0.05) & (patch < 20.0)]
    if valid_vals.size == 0:
        return DepthQueryResponse(camera_id=camera_id, u=u, v=v, valid=False)

    d = float(np.median(valid_vals))
    fov_h = math.radians(max(10.0, min(160.0, float(fov_h_deg))))
    fx = (w / 2.0) / math.tan(fov_h / 2.0)
    fy = fx
    cx, cy = w / 2.0, h / 2.0
    x_cam = (px - cx) * d / fx
    y_cam = (py - cy) * d / fy
    return DepthQueryResponse(
        camera_id=camera_id,
        u=u,
        v=v,
        depth_m=round(d, 3),
        point_cam_xyz=[round(x_cam, 3), round(y_cam, 3), round(d, 3)],
        valid=True,
    )


def render_placeholder_jpeg(camera_id: str, message: str = "WAITING FOR CAMERA STREAM") -> bytes:
    """Render a quiet light placeholder frame until a camera topic produces pixels."""
    w, h = 640, 480
    frame = np.full((h, w, 3), (233, 240, 244), dtype=np.uint8)
    cv2.rectangle(frame, (24, 24), (w - 24, h - 24), (204, 214, 221), 1, cv2.LINE_AA)
    cv2.putText(frame, camera_id, (42, 64), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (72, 84, 96), 1, cv2.LINE_AA)
    cv2.putText(frame, message, (42, 98), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (120, 136, 150), 1, cv2.LINE_AA)
    ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
    return buf.tobytes() if ok else b""


def _empty_map_png(width: int = 200, height: int = 200) -> bytes:
    img = np.full((height, width), 205, dtype=np.uint8)
    ok, buf = cv2.imencode(".png", img)
    return buf.tobytes() if ok else b""


def _default_nav_cmd_runner(cmd: list[str]) -> tuple[int, str, str]:
    try:
        proc = subprocess.run(cmd, capture_output=True, text=True, timeout=15.0, check=False)
        return proc.returncode, proc.stdout, proc.stderr
    except FileNotFoundError as exc:
        return 127, "", str(exc)
    except Exception as exc:
        return 1, "", str(exc)


def _send_socketcan_enable_commanded_mode(iface: str) -> bool:
    """Send Ranger Mini 3.0 CAN 0x421 [0x01] (EnableCommandedMode) via raw SocketCAN."""
    af_can = getattr(socket, "AF_CAN", None)
    can_raw = getattr(socket, "CAN_RAW", None)
    if af_can is None or can_raw is None:
        return False
    sock = socket.socket(af_can, socket.SOCK_RAW, can_raw)
    try:
        sock.settimeout(0.2)
        sock.bind((iface,))
        # Linux struct can_frame: can_id (u32), can_dlc (u8), 3 pad bytes, 8 data bytes
        frame = struct.pack("=IB3x8s", 0x421, 1, b"\x01")
        sock.send(frame)
        return True
    except OSError as exc:
        logger.debug("SocketCAN 0x421 send on %s failed: %s", iface, exc)
        return False
    finally:
        sock.close()


def _read_linux_can_rx_packets(iface: str) -> int | None:
    """Return kernel rx_packets counter for SocketCAN iface on Linux, -1 if missing, None on non-Linux."""
    sys_net = Path("/sys/class/net")
    if not sys_net.is_dir():
        return None
    rx_path = sys_net / iface / "statistics" / "rx_packets"
    if not rx_path.is_file():
        return -1
    try:
        return int(rx_path.read_text(encoding="utf-8").strip())
    except (OSError, ValueError):
        return -1


def _sanitize_map_name(raw_name: str) -> str:
    name = str(raw_name or "").strip()
    if name.endswith(".yaml"):
        name = name[:-5]
    elif name.endswith(".pgm"):
        name = name[:-4]
    if not name or "/" in name or "\\" in name or ".." in name or name in (".", ".."):
        return ""
    # Allow ASCII alnum, underscore, dash, and CJK characters
    cleaned = re.sub(r"[^\w\-\u4e00-\u9fff]+", "_", name).strip("_")
    return cleaned[:64]


class RosNavAdapter:
    """Bridge AgileX Ranger Mini 3.0 + official ROS navigation/SLAM/sensors to RobotBackend.

    Hardware notes (verified against `ranger_ros2` source; see `docs/hardware/ranger-mini-3.md`):
    - On Ranger Mini 3.0 `ranger_ros2`, publishing `linear.y != 0` switches to `MOTION_MODE_PARALLEL`
      and ignores `angular.z`; during `mode_changing == true` the chassis ignores velocity commands.
    - If the onboard PC runs commercial AgileX Navis instead of open-source ROS, bridge `:9090` WS +
      `/apiUrl` HTTP per `docs/hardware/navis-api.md` (use `/run_management/virtual_joy` outside nav mode).
    """

    def __init__(
        self,
        config: dict[str, Any],
        cmd_runner: Callable[[list[str]], tuple[int, str, str]] | None = None,
        can_enable_fn: Callable[[str], bool] | None = None,
        can_rx_reader: Callable[[str], int | None] | None = None,
    ) -> None:
        self.config = config
        self.ros_distro = str(config.get("backend", {}).get("ros_distro", "humble")).lower()
        self.ros_cfg = config.get("ros", {})
        self.cams_cfg = config.get("cameras", {})
        self.arms_cfg = config.get("arms", {})

        self.is_ros2 = self.ros_distro not in ROS1_DISTROS
        self.map_frame = str(self.ros_cfg.get("map_frame", "map"))
        self.base_frame = str(self.ros_cfg.get("base_frame", "base_link"))
        self.lidar_type = str(self.ros_cfg.get("lidar_type", "scan")).lower()
        self.cloud_z_min = float(self.ros_cfg.get("cloud_z_min", 0.10))
        self.cloud_z_max = float(self.ros_cfg.get("cloud_z_max", 1.40))
        raw_off = self.ros_cfg.get("lidar_offset_xy_m")
        if isinstance(raw_off, (list, tuple)) and len(raw_off) >= 2:
            self.lidar_offset_xy: tuple[float, float] = (float(raw_off[0]), float(raw_off[1]))
        else:
            self.lidar_offset_xy = (0.0, 0.0)
        raw_fx = self.ros_cfg.get("lidar_self_filter_x_m")
        raw_fy = self.ros_cfg.get("lidar_self_filter_y_m")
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
        self.nav_cancel_timeout_s = max(0.05, float(self.ros_cfg.get("nav_cancel_timeout_s", 0.5)))
        self.subscribe_cameras: bool = bool(self.ros_cfg.get("subscribe_cameras", True))
        self.base_stale_timeout_s: float = max(0.5, float(self.ros_cfg.get("base_stale_timeout_s", 3.0)))
        self.base_can_iface: str = str(self.ros_cfg.get("base_can_iface", "can0"))
        self.auto_enable_can_mode: bool = bool(self.ros_cfg.get("auto_enable_can_mode", True))
        self.maps_dir: Path = Path(str(self.ros_cfg.get("maps_dir", str(Path.home() / "lunarbot_maps")))).expanduser()
        self.slam_service: str = str(self.ros_cfg.get("slam_service", "lunarbot-slam.service"))
        self.nav2_service: str = str(self.ros_cfg.get("nav2_service", "lunarbot-nav2.service"))
        self._cmd_runner: Callable[[list[str]], tuple[int, str, str]] = cmd_runner or _default_nav_cmd_runner
        self._can_enable_fn: Callable[[str], bool] = can_enable_fn or _send_socketcan_enable_commanded_mode
        self._can_rx_reader: Callable[[str], int | None] = can_rx_reader or _read_linux_can_rx_packets

        self._lock = threading.RLock()
        self._connected = False
        self._last_base_stop_status: tuple[bool, str, str] = (True, "confirmed", "底盘静止")
        self._last_nav_cancel_ok: bool = True
        self._last_nav_cancel_msg: str = ""
        self._nav_cancel_seq: int = 0
        self._has_tf_pose = False
        self._base_pose = Pose2D()
        self._odom_vel = (0.0, 0.0, 0.0)
        self._lidar_sectors = [6.0] * 8
        self._scan_xy_map: list[list[float]] = []
        self._map_meta = OccupancyMapMeta(width=200, height=200, resolution=0.05, origin_x=-5.0, origin_y=-5.0, version=0)
        self._map_png = _empty_map_png()
        self._nav_path: list[list[float]] = []
        self._battery_pct: float = 100.0
        self._lift_height_m: float | None = None
        self._last_base_rx_mono: float = 0.0
        self._last_map_rx_mono: float = 0.0
        self._active_map_name: str | None = None
        self._base_control_mode: str = "can"
        self._base_fault_code: int = 0
        self._base_voltage_v: float = 48.0
        self._has_system_state: bool = False
        self._last_can_enable_sent_mono: float = 0.0
        self._last_can_rx_count: int | None = None
        self._last_can_rx_advance_mono: float = 0.0
        self._can_rx_stalled: bool = False

        self._cam_rgb_jpeg: dict[str, bytes] = {
            cid: render_placeholder_jpeg(cid) for cid in CAMERA_IDS
        }
        self._cam_depth_m: dict[str, np.ndarray | None] = {cid: None for cid in CAMERA_IDS}
        self._cam_depth_jpeg: dict[str, bytes] = {
            cid: render_placeholder_jpeg(cid, "NO DEPTH FRAME YET") for cid in CAMERA_IDS
        }
        self._arm_joint_states: dict[str, tuple[list[float], float]] = {}

        # Runtime ROS transport hooks initialized by connect()
        self._stop_evt = threading.Event()
        self._spin_thread: threading.Thread | None = None
        self._cleanup_cb: Callable[[], None] | None = None
        self._tf_buffer: Any = None
        self._tf_listener: Any = None
        self._pub_cmd_vel: Callable[[float, float, float], None] | None = None
        self._pub_nav_goal: Callable[[float, float, float], None] | None = None
        self._pub_nav_cancel: Callable[[], None] | None = None
        self._pub_initial_pose: Callable[[float, float, float], None] | None = None
        self._pub_lift: Callable[[float], None] | None = None
        self._pub_arm_joints: dict[str, Callable[[list[float], float | None], None]] = {}

    def connect(self) -> None:
        """Start the configured ROS 2 (rclpy) or ROS 1 (rospy) node and subscriptions."""
        if self._connected:
            return
        if self.is_ros2:
            self._connect_ros2()
        else:
            self._connect_ros1()

    def close(self) -> None:
        """Send zero cmd_vel and cleanly stop the ROS node & background spinner thread."""
        try:
            self.publish_cmd_vel(0.0, 0.0, 0.0)
        except Exception:
            pass
        self._stop_evt.set()
        if self._cleanup_cb is not None:
            try:
                self._cleanup_cb()
            except Exception as exc:
                logger.warning("Error during ROS cleanup: %s", exc)
            self._cleanup_cb = None
        if self._spin_thread is not None and self._spin_thread.is_alive():
            self._spin_thread.join(timeout=1.5)
        self._spin_thread = None
        self._tf_listener = None
        self._tf_buffer = None
        with self._lock:
            self._connected = False

    def is_connected(self) -> bool:
        with self._lock:
            return self._connected

    # --- Thread-safe state ingestion helpers (used by both ROS callbacks and tests) ---

    def ingest_pose(self, x: float, y: float, yaw: float, from_tf: bool = True) -> None:
        with self._lock:
            if from_tf:
                self._has_tf_pose = True
            self._base_pose = Pose2D(x=round(float(x), 4), y=round(float(y), 4), yaw=round(float(yaw), 4))

    def ingest_odom(
        self,
        x: float,
        y: float,
        yaw: float,
        vx: float,
        vy: float,
        wz: float,
        fallback_pose: bool = True,
    ) -> None:
        with self._lock:
            self._last_base_rx_mono = time.monotonic()
            self._odom_vel = (float(vx), float(vy), float(wz))
            if fallback_pose and not self._has_tf_pose:
                self._base_pose = Pose2D(x=round(float(x), 4), y=round(float(y), 4), yaw=round(float(yaw), 4))

    def ingest_map(
        self,
        data: Sequence[int] | np.ndarray,
        width: int,
        height: int,
        resolution: float,
        origin_x: float,
        origin_y: float,
    ) -> None:
        png = occupancy_grid_to_png(data, width, height)
        if not png:
            return
        with self._lock:
            self._last_map_rx_mono = time.monotonic()
            self._map_meta = OccupancyMapMeta(
                width=int(width),
                height=int(height),
                resolution=float(resolution),
                origin_x=float(origin_x),
                origin_y=float(origin_y),
                version=self._map_meta.version + 1,
            )
            self._map_png = png

    def ingest_laserscan(
        self,
        ranges: Sequence[float] | np.ndarray,
        angle_min: float,
        angle_increment: float,
        range_min: float = 0.15,
        range_max: float = 6.0,
    ) -> None:
        with self._lock:
            pose = self._base_pose.model_copy()
        sectors, pts = laserscan_to_sectors(
            ranges,
            angle_min=angle_min,
            angle_increment=angle_increment,
            robot_pose=pose,
            range_min=max(0.05, float(range_min)),
            range_max=min(12.0, float(range_max)) if range_max > 0 else 6.0,
            lidar_offset_xy=self.lidar_offset_xy,
            self_filter_box_xy=self.lidar_self_filter_box_xy,
        )
        with self._lock:
            self._lidar_sectors = sectors
            self._scan_xy_map = pts

    def ingest_pointcloud_xyz(
        self,
        points_xyz: np.ndarray,
        range_min: float = 0.18,
        range_max: float = 6.0,
    ) -> None:
        with self._lock:
            pose = self._base_pose.model_copy()
        sectors, pts = pointcloud_xyz_to_sectors(
            points_xyz,
            robot_pose=pose,
            z_min=self.cloud_z_min,
            z_max=self.cloud_z_max,
            range_min=range_min,
            range_max=range_max,
            lidar_offset_xy=self.lidar_offset_xy,
            self_filter_box_xy=self.lidar_self_filter_box_xy,
        )
        with self._lock:
            self._lidar_sectors = sectors
            self._scan_xy_map = pts

    def ingest_nav_path(self, points_xy: list[list[float]]) -> None:
        with self._lock:
            self._nav_path = points_xy

    def ingest_battery(self, pct: float) -> None:
        with self._lock:
            self._last_base_rx_mono = time.monotonic()
            self._battery_pct = round(max(0.0, min(100.0, float(pct))), 1)

    def ingest_base_status(
        self,
        *,
        vehicle_state: int = 0,
        control_mode: int | str = 1,
        fault_code: int = 0,
        battery_voltage_v: float = 48.0,
    ) -> None:
        if isinstance(control_mode, str):
            mode_str = control_mode.strip().lower() or "can"
        else:
            mode_map = {0: "standby", 1: "can", 3: "rc"}
            mode_str = mode_map.get(int(control_mode), f"mode_{int(control_mode)}")
        voltage = float(battery_voltage_v)
        # Some ugv_sdk builds report decivolts (e.g. 551.0 for 55.1 V)
        if voltage > 100.0:
            voltage /= 10.0
        now = time.monotonic()
        should_send_can_enable = False
        with self._lock:
            self._last_base_rx_mono = now
            self._has_system_state = True
            self._base_control_mode = mode_str
            self._base_fault_code = int(fault_code) if int(fault_code) != 0 else (int(vehicle_state) if int(vehicle_state) != 0 else 0)
            self._base_voltage_v = round(voltage, 2)
            # Seamless RC -> Console handoff: Ranger drops to standby (0) when remote SWB flips
            # back to CAN (top), and ranger_base_node only sends 0x421 once at startup.
            # Never interfere while RC (3) is active or during any vehicle/fault condition.
            if (
                self.auto_enable_can_mode
                and mode_str == "standby"
                and int(vehicle_state) == 0
                and int(fault_code) == 0
                and (now - self._last_can_enable_sent_mono) >= 1.5
            ):
                self._last_can_enable_sent_mono = now
                should_send_can_enable = True

        if should_send_can_enable:
            if self._can_enable_fn(self.base_can_iface):
                logger.info("Re-sent CAN 0x421 EnableCommandedMode on %s after standby return", self.base_can_iface)

    def _check_can_rx_live_locked(self, now: float) -> bool:
        """Verify Linux SocketCAN rx_packets keeps advancing so stalled USB-CAN never appears online."""
        rx = self._can_rx_reader(self.base_can_iface)
        if rx is None:
            self._can_rx_stalled = False
            return True
        if rx < 0:
            self._can_rx_stalled = True
            return False
        if self._last_can_rx_count is None:
            self._last_can_rx_count = rx
            self._last_can_rx_advance_mono = now
            self._can_rx_stalled = False
            return True
        if rx != self._last_can_rx_count:
            self._last_can_rx_count = rx
            self._last_can_rx_advance_mono = now
            self._can_rx_stalled = False
            return True
        stalled = (now - self._last_can_rx_advance_mono) > self.base_stale_timeout_s
        self._can_rx_stalled = stalled
        return not stalled

    def get_base_status(self) -> dict[str, Any]:
        now = time.monotonic()
        with self._lock:
            ros_fresh = self._last_base_rx_mono > 0.0 and (now - self._last_base_rx_mono) <= self.base_stale_timeout_s
            can_live = self._check_can_rx_live_locked(now)
            online = ros_fresh and can_live
            return {
                "online": online,
                "control_mode": self._base_control_mode if online else "offline",
                "fault_code": self._base_fault_code,
                "battery_voltage_v": self._base_voltage_v,
            }

    def get_nav_runtime_status(self) -> dict[str, Any]:
        now = time.monotonic()
        bstat = self.get_base_status()
        with self._lock:
            map_fresh = self._last_map_rx_mono > 0.0 and (now - self._last_map_rx_mono) <= 10.0
            has_map = self._map_meta.version > 0
            base_online = bool(bstat["online"])
            mode = str(bstat["control_mode"])
            if not base_online and self._can_rx_stalled:
                text = f"底盘 CAN ({self.base_can_iface}) 无新帧，请检查底盘电源或 USB-CAN"
            elif base_online and mode == "rc":
                text = "底盘由遥控器接管中（SWB 拨回最上档自动交回控制台）"
            elif base_online and mode == "standby":
                text = "底盘待机中，正在自动切回 CAN 控制模式"
            elif map_fresh and base_online:
                text = "ROS 2 底盘与实时建图在线"
            elif has_map and base_online:
                text = "ROS 2 底盘与地图在线"
            elif base_online:
                text = "ROS 2 底盘在线（等待 /map）"
            else:
                text = "等待 ROS 2 底盘/雷达话题"
            return {
                "active_map_name": self._active_map_name,
                "localization_lost": False,
                "mapping_active": map_fresh,
                "map_progress_pct": 100 if (map_fresh or has_map) else 0,
                "status_text": text,
                "status": None,
            }

    # --- Onboard ROS 2 SLAM / Nav2 map management ---

    def reset_live_map(self) -> dict[str, Any]:
        """Reset Cartographer live 2D SLAM by restarting lunarbot-slam.service and clearing cached map."""
        self.publish_cmd_vel(0.0, 0.0, 0.0)
        rc, out, err = self._cmd_runner(["sudo", "-n", "/usr/bin/systemctl", "restart", self.slam_service])
        if rc != 0:
            detail = (err or out or f"exit={rc}").strip()
            logger.warning("Failed to restart %s for live map reset: %s", self.slam_service, detail)
            return {
                "ok": False,
                "message": f"重置实时建图失败（无法重启 {self.slam_service}）: {detail}",
            }
        with self._lock:
            ver = self._map_meta.version + 1
            self._map_meta = OccupancyMapMeta(
                width=200,
                height=200,
                resolution=0.05,
                origin_x=-5.0,
                origin_y=-5.0,
                version=ver,
            )
            self._map_png = _empty_map_png()
            self._last_map_rx_mono = 0.0
            self._active_map_name = None
            self._nav_path = []
        return {
            "ok": True,
            "map_version": ver,
            "message": "已重置 Cartographer 实时探索地图（约 2 秒后刷新）",
        }

    def list_remote_maps(self) -> list[dict[str, Any]]:
        """List saved ROS 2 OccupancyGrid maps (*.yaml) stored in maps_dir."""
        if not self.maps_dir.is_dir():
            return []
        entries: list[tuple[float, dict[str, Any]]] = []
        for ypath in self.maps_dir.glob("*.yaml"):
            if ypath.name == "default.yaml" and ypath.is_symlink():
                continue
            try:
                st = ypath.stat()
            except OSError:
                continue
            entries.append(
                (
                    st.st_mtime,
                    {
                        "id": ypath.stem,
                        "name": ypath.stem,
                        "map_time": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(st.st_mtime)),
                    },
                )
            )
        entries.sort(key=lambda pair: pair[0], reverse=True)
        return [item for _, item in entries]

    def finish_and_save_mapping(self, map_name: str) -> dict[str, Any]:
        """Save the current live ROS 2 /map OccupancyGrid to maps_dir/<name>.{pgm,yaml}."""
        safe = _sanitize_map_name(map_name)
        if not safe:
            return {"ok": False, "message": "地图名称无效，请使用字母、数字、下划线或中文"}

        self.publish_cmd_vel(0.0, 0.0, 0.0)
        with self._lock:
            meta = self._map_meta.model_copy()
            png_bytes = self._map_png

        if meta.version <= 0 or meta.width <= 0 or meta.height <= 0 or not png_bytes:
            return {"ok": False, "message": "尚未收到有效的实时建图数据，请等待 /map 更新后再保存"}

        gray = cv2.imdecode(np.frombuffer(png_bytes, dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
        if gray is None or gray.shape != (meta.height, meta.width):
            return {"ok": False, "message": "实时地图图像解码失败，无法保存"}

        self.maps_dir.mkdir(parents=True, exist_ok=True)
        pgm_path = self.maps_dir / f"{safe}.pgm"
        yaml_path = self.maps_dir / f"{safe}.yaml"
        pgm_header = f"P5\n{meta.width} {meta.height}\n255\n".encode("ascii")
        pgm_path.write_bytes(pgm_header + gray.tobytes())
        yaml_payload = {
            "image": pgm_path.name,
            "mode": "trinary",
            "resolution": round(float(meta.resolution), 6),
            "origin": [round(float(meta.origin_x), 4), round(float(meta.origin_y), 4), 0.0],
            "negate": 0,
            "occupied_thresh": 0.65,
            "free_thresh": 0.25,
        }
        yaml_path.write_text(yaml.safe_dump(yaml_payload, sort_keys=False), encoding="utf-8")

        return {
            "ok": True,
            "map_name": safe,
            "loaded_remote": False,
            "maps": self.list_remote_maps(),
            "message": f"已保存 ROS 2 地图「{safe}」至 {yaml_path}",
        }

    def select_map(self, map_name: str, start_nav: bool = False) -> dict[str, Any]:
        """Load a saved ROS 2 map from maps_dir and optionally switch to Nav2 autonomous navigation."""
        safe = _sanitize_map_name(map_name)
        if not safe:
            return {"ok": False, "message": f"地图名称无效: {map_name!r}"}

        yaml_path = self.maps_dir / f"{safe}.yaml"
        if not yaml_path.is_file():
            return {"ok": False, "message": f"未找到已保存的 ROS 2 地图「{safe}」"}

        try:
            meta_yaml = yaml.safe_load(yaml_path.read_text(encoding="utf-8")) or {}
            img_rel = str(meta_yaml.get("image", f"{safe}.pgm"))
            img_path = Path(img_rel) if Path(img_rel).is_absolute() else (yaml_path.parent / img_rel)
            gray = cv2.imread(str(img_path), cv2.IMREAD_GRAYSCALE)
            if gray is None or gray.size == 0:
                return {"ok": False, "message": f"无法读取地图图像文件: {img_path.name}"}
            ok, buf = cv2.imencode(".png", gray)
            if not ok:
                return {"ok": False, "message": f"地图图像 PNG 编码失败: {img_path.name}"}
            origin = meta_yaml.get("origin", [0.0, 0.0, 0.0])
            res = float(meta_yaml.get("resolution", 0.05))
            ox = float(origin[0]) if len(origin) >= 1 else 0.0
            oy = float(origin[1]) if len(origin) >= 2 else 0.0
        except Exception as exc:
            return {"ok": False, "message": f"解析地图「{safe}」失败: {exc}"}

        with self._lock:
            ver = self._map_meta.version + 1
            self._map_meta = OccupancyMapMeta(
                width=int(gray.shape[1]),
                height=int(gray.shape[0]),
                resolution=res,
                origin_x=ox,
                origin_y=oy,
                version=ver,
            )
            self._map_png = buf.tobytes()
            self._active_map_name = safe

        if start_nav:
            self.publish_cmd_vel(0.0, 0.0, 0.0)
            link_path = self.maps_dir / "default.yaml"
            tmp_link = self.maps_dir / f".default.yaml.tmp.{os.getpid()}"
            try:
                if tmp_link.exists() or tmp_link.is_symlink():
                    tmp_link.unlink()
                os.symlink(yaml_path.name, tmp_link)
                os.replace(tmp_link, link_path)
            except OSError as exc:
                return {"ok": False, "message": f"更新默认导航地图链接失败: {exc}"}

            rc, out, err = self._cmd_runner(["sudo", "-n", "/usr/bin/systemctl", "restart", self.nav2_service])
            if rc != 0:
                detail = (err or out or f"exit={rc}").strip()
                return {
                    "ok": False,
                    "map_name": safe,
                    "start_nav": False,
                    "message": f"地图「{safe}」已加载，但启动 {self.nav2_service} 失败: {detail}",
                }
            return {
                "ok": True,
                "map_name": safe,
                "start_nav": True,
                "message": f"已加载地图「{safe}」并切换至 Nav2 自主导航",
            }

        return {
            "ok": True,
            "map_name": safe,
            "start_nav": False,
            "message": f"已加载地图预览「{safe}」",
        }

    def ingest_lift_height(self, height_m: float) -> None:
        with self._lock:
            self._lift_height_m = round(float(height_m), 4)

    def ingest_camera_rgb(
        self,
        camera_id: str,
        image_or_bytes: np.ndarray | bytes,
        width: int = 0,
        height: int = 0,
        encoding: str = "bgr8",
    ) -> None:
        if camera_id not in CAMERA_IDS:
            return
        if isinstance(image_or_bytes, np.ndarray):
            bgr = image_or_bytes
        else:
            bgr = decode_ros_image_to_bgr(image_or_bytes, width, height, encoding)
        ok, buf = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality])
        if ok:
            with self._lock:
                self._cam_rgb_jpeg[camera_id] = buf.tobytes()

    def ingest_camera_depth(
        self,
        camera_id: str,
        depth_or_bytes: np.ndarray | bytes,
        width: int = 0,
        height: int = 0,
        encoding: str = "16UC1",
        is_bigendian: bool = False,
    ) -> None:
        if camera_id not in CAMERA_IDS:
            return
        if isinstance(depth_or_bytes, np.ndarray):
            depth_m = depth_or_bytes.astype(np.float32, copy=True)
        else:
            depth_m = decode_depth_image(depth_or_bytes, width, height, encoding, is_bigendian=is_bigendian)
        preview = render_depth_preview_jpeg(depth_m)
        with self._lock:
            self._cam_depth_m[camera_id] = depth_m
            if preview:
                self._cam_depth_jpeg[camera_id] = preview

    def ingest_arm_joint_state(
        self,
        side: str,
        joints_rad: list[float],
        gripper_width_m: float | None = None,
    ) -> None:
        if side not in ("left", "right") or len(joints_rad) < 6:
            return
        with self._lock:
            prev_g = self._arm_joint_states.get(side, ([0.0] * 6, 0.07))[1]
            gw = float(gripper_width_m) if gripper_width_m is not None else prev_g
            self._arm_joint_states[side] = ([float(v) for v in joints_rad[:6]], gw)

    # --- Thread-safe getters for RealRobotBackend ---

    def get_base_pose(self) -> Pose2D:
        with self._lock:
            return self._base_pose.model_copy()

    def get_base_odom_vel(self) -> tuple[float, float, float]:
        with self._lock:
            return self._odom_vel

    def get_lidar_state(self) -> tuple[list[float], list[list[float]]]:
        with self._lock:
            return list(self._lidar_sectors), [list(p) for p in self._scan_xy_map]

    def get_map_meta(self) -> OccupancyMapMeta:
        with self._lock:
            return self._map_meta.model_copy()

    def get_map_png(self) -> bytes:
        with self._lock:
            return self._map_png

    def get_nav_path(self) -> list[list[float]]:
        with self._lock:
            return [list(p) for p in self._nav_path]

    def get_battery_pct(self) -> float:
        with self._lock:
            return self._battery_pct

    def get_lift_height_m(self) -> float | None:
        with self._lock:
            return self._lift_height_m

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

    def get_arm_joint_state(self, side: str) -> tuple[list[float], float] | None:
        with self._lock:
            state = self._arm_joint_states.get(side)
            if state is None:
                return None
            return list(state[0]), state[1]

    def get_last_nav_cancel_status(self) -> tuple[bool, str]:
        """Return ``(ok, message)`` for the most recent navigation cancel operation."""
        with self._lock:
            return self._last_nav_cancel_ok, self._last_nav_cancel_msg

    def _record_nav_cancel_status(self, ok: bool, msg: str, *, seq: int | None = None) -> None:
        with self._lock:
            if seq is None:
                self._nav_cancel_seq += 1
            elif seq != self._nav_cancel_seq:
                return
            self._last_nav_cancel_ok = bool(ok)
            self._last_nav_cancel_msg = str(msg)

    def _call_nav2_cancel_client(
        self,
        client: Any,
        request: Any,
        *,
        service_name: str = "",
        timeout_s: float | None = None,
    ) -> tuple[bool, str]:
        """Call a ROS 2 Nav2 CancelGoal client asynchronously and await confirmation up to timeout."""
        wait_s = self.nav_cancel_timeout_s if timeout_s is None else max(0.01, float(timeout_s))
        with self._lock:
            self._nav_cancel_seq += 1
            seq = self._nav_cancel_seq

        try:
            ready = bool(client.service_is_ready())
        except Exception as exc:
            ok, msg = _interpret_nav2_cancel_response(None, exc)
            self._record_nav_cancel_status(ok, msg, seq=seq)
            logger.warning(
                "Nav2 CancelGoal readiness check failed (%s): %s",
                service_name or "cancel_goal",
                msg,
            )
            return ok, msg

        if not ready:
            msg = f"Nav2 CancelGoal service not ready ({service_name or 'cancel_goal'})"
            self._record_nav_cancel_status(False, msg, seq=seq)
            logger.warning("%s", msg)
            return False, msg

        try:
            fut = client.call_async(request)
        except Exception as exc:
            ok, msg = _interpret_nav2_cancel_response(None, exc)
            self._record_nav_cancel_status(ok, msg, seq=seq)
            logger.warning("Nav2 CancelGoal service call failed: %s", msg)
            return ok, msg

        done_evt = threading.Event()
        cb_lock = threading.Lock()
        handled = False
        outcome: list[tuple[bool, str]] = []

        def _on_done(f: Any) -> None:
            nonlocal handled
            with cb_lock:
                if handled:
                    return
                handled = True
            resp = None
            err: Any = None
            try:
                exc_fn = getattr(f, "exception", None)
                if callable(exc_fn):
                    err = exc_fn()
                if err is None:
                    resp = f.result()
            except Exception as exc:
                err = exc
            ok, msg = _interpret_nav2_cancel_response(resp, err)
            outcome.append((ok, msg))
            self._record_nav_cancel_status(ok, msg, seq=seq)
            if not ok:
                logger.warning("Nav2 CancelGoal confirmation failed: %s", msg)
            else:
                logger.debug("Nav2 CancelGoal confirmed: %s", msg)
            done_evt.set()

        add_cb = getattr(fut, "add_done_callback", None)
        if callable(add_cb):
            add_cb(_on_done)
        done_fn = getattr(fut, "done", None)
        if callable(done_fn) and done_fn():
            _on_done(fut)
        elif not callable(add_cb):
            _on_done(fut)

        # Avoid blocking the ROS 2 spinner thread that delivers the future result
        if self._spin_thread is not None and threading.current_thread() is self._spin_thread:
            if outcome:
                return outcome[0]
            msg = "Nav2 CancelGoal dispatched asynchronously from spin thread (pending)"
            self._record_nav_cancel_status(True, msg, seq=seq)
            return True, msg

        if not done_evt.wait(timeout=wait_s):
            with cb_lock:
                already_done = handled
            if not already_done:
                ok, msg = _interpret_nav2_cancel_response(None, f"timeout after {wait_s:.2f}s")
                self._record_nav_cancel_status(ok, msg, seq=seq)
                logger.warning("Nav2 CancelGoal timed out after %.2fs", wait_s)
                return ok, msg
            done_evt.wait(timeout=0.05)

        if outcome:
            return outcome[0]
        ok, msg = _interpret_nav2_cancel_response(None, "unknown future completion state")
        self._record_nav_cancel_status(ok, msg, seq=seq)
        return ok, msg

    # --- Downstream ROS publishers ---

    def publish_cmd_vel(self, vx: float, vy: float, wz: float) -> None:
        moving = abs(vx) > 1e-4 or abs(vy) > 1e-4 or abs(wz) > 1e-4
        if self._pub_cmd_vel is not None:
            self._pub_cmd_vel(float(vx), float(vy), float(wz))
            if not moving:
                with self._lock:
                    self._last_base_stop_status = (True, "sent_unconfirmed", "零速已发布到 ROS /cmd_vel")
        elif not moving:
            with self._lock:
                self._last_base_stop_status = (False, "failed", "ROS /cmd_vel 发布器未连接，无法下发零速")

    def get_last_base_stop_status(self) -> tuple[bool, str]:
        with self._lock:
            ok, _level, msg = self._last_base_stop_status
            return ok, msg

    def get_last_base_stop_detail(self) -> tuple[bool, str, str]:
        with self._lock:
            return self._last_base_stop_status

    def get_last_nav_cancel_detail(self) -> tuple[bool, str, str]:
        with self._lock:
            ok = self._last_nav_cancel_ok
            msg = self._last_nav_cancel_msg or ("导航取消已确认" if ok else "导航取消未确认")
            level = "confirmed" if ok else "failed"
            return ok, level, msg

    def publish_nav_goal(self, x: float, y: float, yaw: float) -> None:
        if self._pub_nav_goal is not None:
            self._pub_nav_goal(float(x), float(y), float(yaw))

    def set_initial_pose(self, x: float, y: float, yaw: float) -> dict[str, Any]:
        if self._pub_initial_pose is None:
            return {"ok": False, "message": "ROS /initialpose 发布器未连接"}
        self._pub_initial_pose(float(x), float(y), float(yaw))
        return {"ok": True, "message": f"已向 ROS /initialpose 发布初始位姿 ({x:.2f}, {y:.2f})"}

    def cancel_nav(self) -> None:
        self.publish_cmd_vel(0.0, 0.0, 0.0)
        if self._pub_nav_cancel is not None:
            self._pub_nav_cancel()
        else:
            self._record_nav_cancel_status(False, "ROS nav cancel transport not connected")
        self.publish_cmd_vel(0.0, 0.0, 0.0)

    def publish_lift_target(self, height_m: float) -> None:
        if self._pub_lift is not None:
            self._pub_lift(float(height_m))

    def publish_arm_joints(
        self,
        side: str,
        joints_rad: list[float],
        gripper_width_m: float | None = None,
    ) -> None:
        pub = self._pub_arm_joints.get(side)
        if pub is not None:
            pub([float(v) for v in joints_rad[:6]], gripper_width_m)

    # --- Topic configuration lookup ---

    def _camera_topics(self, camera_id: str) -> tuple[str, str]:
        cam = self.cams_cfg.get(camera_id, {})
        defaults = {
            "scene": ("/camera_f/color/image_raw", "/camera_f/aligned_depth_to_color/image_raw"),
            "left_wrist": ("/camera_l/color/image_raw", "/camera_l/aligned_depth_to_color/image_raw"),
            "right_wrist": ("/camera_r/color/image_raw", "/camera_r/aligned_depth_to_color/image_raw"),
        }[camera_id]
        rgb = str(cam.get("rgb_topic", self.ros_cfg.get(f"camera_{camera_id}_rgb_topic", defaults[0])))
        depth = str(cam.get("depth_topic", self.ros_cfg.get(f"camera_{camera_id}_depth_topic", defaults[1])))
        return rgb, depth

    def _on_pointcloud_fields(self, msg: Any) -> None:
        offsets: dict[str, int] = {}
        for f in msg.fields:
            if f.name in ("x", "y", "z"):
                offsets[f.name] = int(f.offset)
        if len(offsets) < 3:
            return
        n_pts = int(msg.width) * max(1, int(msg.height))
        xyz = parse_pointcloud2_xyz(
            msg.data,
            int(msg.point_step),
            offsets["x"],
            offsets["y"],
            offsets["z"],
            n_pts,
            bool(getattr(msg, "is_bigendian", False)),
        )
        self.ingest_pointcloud_xyz(xyz)

    # --- Lazy ROS 2 (rclpy) connection ---

    def _connect_ros2(self) -> None:
        try:
            import rclpy
            from actionlib_msgs.msg import GoalID
            from geometry_msgs.msg import PoseStamped, Twist
            from nav_msgs.msg import OccupancyGrid, Odometry, Path
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.node import Node
            from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
            from sensor_msgs.msg import BatteryState, Image, JointState, LaserScan, PointCloud2
            from std_msgs.msg import Float64
        except ImportError as exc:
            raise RuntimeError(
                f"ROS 2 Python dependencies unavailable for ros_distro={self.ros_distro!r}: {exc}. "
                "Please source /opt/ros/<distro>/setup.bash on the onboard Ubuntu computer."
            ) from exc

        pose_cov_cls: Any = None
        try:
            from geometry_msgs.msg import PoseWithCovarianceStamped as _PoseWithCovStamped

            pose_cov_cls = _PoseWithCovStamped
        except ImportError:
            pose_cov_cls = None

        tf2_cls: tuple[Any, Any] | None = None
        try:
            from tf2_ros import Buffer, TransformListener  # type: ignore

            tf2_cls = (Buffer, TransformListener)
        except ImportError:
            tf2_cls = None

        if not rclpy.ok():
            rclpy.init(args=None)

        node = Node("skydive_robot_portal")
        tf_buffer = tf2_cls[0]() if tf2_cls else None
        tf_listener = tf2_cls[1](tf_buffer, node) if tf2_cls and tf_buffer else None
        self._tf_buffer = tf_buffer
        self._tf_listener = tf_listener

        sensor_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        map_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )

        cmd_vel_pub = node.create_publisher(Twist, str(self.ros_cfg.get("cmd_vel_topic", "/cmd_vel")), 10)
        goal_topic = str(self.ros_cfg.get("nav_goal_topic", "/goal_pose"))
        nav_goal_pub = node.create_publisher(PoseStamped, goal_topic, 10)
        init_pose_topic = str(self.ros_cfg.get("initial_pose_topic", "/initialpose"))
        init_pose_pub = node.create_publisher(pose_cov_cls, init_pose_topic, 5) if pose_cov_cls is not None else None
        lift_pub = node.create_publisher(Float64, str(self.ros_cfg.get("lift_cmd_topic", "/lift/target_height_m")), 10)

        cancel_topic = str(self.ros_cfg.get("nav_cancel_topic", "")).strip()
        nav_cancel_pub = node.create_publisher(GoalID, cancel_topic, 5) if cancel_topic else None
        cancel_service_name = str(
            self.ros_cfg.get("nav_cancel_service", "/navigate_to_pose/_action/cancel_goal")
        ).strip()
        nav_cancel_client = None
        cancel_goal_cls = None
        if cancel_service_name:
            try:
                from action_msgs.srv import CancelGoal  # type: ignore

                cancel_goal_cls = CancelGoal
                nav_cancel_client = node.create_client(CancelGoal, cancel_service_name)
            except ImportError:
                nav_cancel_client = None

        def _pub_cmd(vx: float, vy: float, wz: float) -> None:
            msg = Twist()
            msg.linear.x = vx
            msg.linear.y = vy
            msg.angular.z = wz
            cmd_vel_pub.publish(msg)

        def _pub_goal(x: float, y: float, yaw: float) -> None:
            msg = PoseStamped()
            msg.header.frame_id = self.map_frame
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.pose.position.x = x
            msg.pose.position.y = y
            qz, qw = _yaw_to_quat_zw(yaw)
            msg.pose.orientation.z = qz
            msg.pose.orientation.w = qw
            nav_goal_pub.publish(msg)

        def _pub_cancel() -> None:
            topic_sent = False
            if nav_cancel_pub is not None:
                nav_cancel_pub.publish(GoalID())
                topic_sent = True

            if nav_cancel_client is not None and cancel_goal_cls is not None:
                self._call_nav2_cancel_client(
                    nav_cancel_client,
                    cancel_goal_cls.Request(),
                    service_name=cancel_service_name,
                )
                return

            if topic_sent:
                self._record_nav_cancel_status(True, f"Published cancel GoalID to {cancel_topic}")
                return

            msg = (
                f"ROS 2 nav cancel had no active cancel topic or ready CancelGoal service "
                f"({cancel_service_name or '<unconfigured>'}); published zero velocity only."
            )
            self._record_nav_cancel_status(False, msg)
            logger.warning("%s", msg)

        def _pub_init_pose(x: float, y: float, yaw: float) -> None:
            if init_pose_pub is None or pose_cov_cls is None:
                return
            msg = pose_cov_cls()
            msg.header.frame_id = self.map_frame
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.pose.pose.position.x = x
            msg.pose.pose.position.y = y
            qz, qw = _yaw_to_quat_zw(yaw)
            msg.pose.pose.orientation.z = qz
            msg.pose.pose.orientation.w = qw
            cov = [0.0] * 36
            cov[0] = 0.25
            cov[7] = 0.25
            cov[35] = 0.0685
            msg.pose.covariance = cov
            init_pose_pub.publish(msg)

        def _pub_lift(height_m: float) -> None:
            msg = Float64()
            msg.data = float(height_m)
            lift_pub.publish(msg)

        self._pub_cmd_vel = _pub_cmd
        self._pub_nav_goal = _pub_goal
        self._pub_nav_cancel = _pub_cancel
        self._pub_initial_pose = _pub_init_pose if init_pose_pub is not None else None
        self._pub_lift = _pub_lift

        def _on_odom(msg: Odometry) -> None:
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            t = msg.twist.twist
            self.ingest_odom(p.x, p.y, _quat_to_yaw(q.x, q.y, q.z, q.w), t.linear.x, t.linear.y, t.angular.z)

        node.create_subscription(Odometry, str(self.ros_cfg.get("odom_topic", "/odom")), _on_odom, sensor_qos)
        node.create_subscription(
            OccupancyGrid,
            str(self.ros_cfg.get("map_topic", "/map")),
            lambda m: self.ingest_map(
                m.data, m.info.width, m.info.height, m.info.resolution, m.info.origin.position.x, m.info.origin.position.y
            ),
            map_qos,
        )

        if self.lidar_type == "pointcloud2":
            node.create_subscription(
                PointCloud2,
                str(self.ros_cfg.get("pointcloud_topic", "/velodyne_points")),
                self._on_pointcloud_fields,
                sensor_qos,
            )
        else:
            node.create_subscription(
                LaserScan,
                str(self.ros_cfg.get("scan_topic", "/scan")),
                lambda m: self.ingest_laserscan(
                    m.ranges, m.angle_min, m.angle_increment, m.range_min or 0.15, m.range_max or 6.0
                ),
                sensor_qos,
            )

        node.create_subscription(
            Path,
            str(self.ros_cfg.get("nav_plan_topic", "/plan")),
            lambda m: self.ingest_nav_path([[round(ps.pose.position.x, 3), round(ps.pose.position.y, 3)] for ps in m.poses]),
            sensor_qos,
        )
        node.create_subscription(
            BatteryState,
            str(self.ros_cfg.get("battery_topic", "/battery_state")),
            lambda m: self.ingest_battery(m.percentage * 100.0 if 0.0 <= m.percentage <= 1.0 else m.percentage),
            sensor_qos,
        )
        try:
            from ranger_msgs.msg import SystemState as RangerSystemState  # type: ignore

            sys_state_topic = str(self.ros_cfg.get("system_state_topic", "/system_state"))
            node.create_subscription(
                RangerSystemState,
                sys_state_topic,
                lambda m: self.ingest_base_status(
                    vehicle_state=int(getattr(m, "vehicle_state", 0)),
                    control_mode=int(getattr(m, "control_mode", 1)),
                    fault_code=int(getattr(m, "error_code", 0)),
                    battery_voltage_v=float(getattr(m, "battery_voltage", 48.0)),
                ),
                sensor_qos,
            )
        except ImportError:
            pass
        node.create_subscription(
            Float64,
            str(self.ros_cfg.get("lift_state_topic", "/lift/height_m")),
            lambda m: self.ingest_lift_height(m.data),
            sensor_qos,
        )

        if self.subscribe_cameras:
            for cid in CAMERA_IDS:
                rgb_t, depth_t = self._camera_topics(cid)
                node.create_subscription(
                    Image,
                    rgb_t,
                    lambda m, cam_id=cid: self.ingest_camera_rgb(cam_id, bytes(m.data), m.width, m.height, m.encoding),
                    sensor_qos,
                )
                node.create_subscription(
                    Image,
                    depth_t,
                    lambda m, cam_id=cid: self.ingest_camera_depth(
                        cam_id, bytes(m.data), m.width, m.height, m.encoding, bool(m.is_bigendian)
                    ),
                    sensor_qos,
                )

        if str(self.arms_cfg.get("driver", "pyagxarm")).lower() == "piper_ros":
            for side in ("left", "right"):
                side_cfg = self.arms_cfg.get(side, {})
                state_t = str(side_cfg.get("ros_joint_states_topic", f"/piper_{side}/joint_states_single"))
                cmd_t = str(side_cfg.get("ros_joint_cmd_topic", f"/piper_{side}/joint_ctrl_single"))
                arm_pub = node.create_publisher(JointState, cmd_t, 10)

                def _pub_arm(q: list[float], gw: float | None, p=arm_pub) -> None:
                    js = JointState()
                    js.header.stamp = node.get_clock().now().to_msg()
                    js.name = [f"joint{i+1}" for i in range(6)] + (["gripper"] if gw is not None else [])
                    js.position = list(q) + ([float(gw)] if gw is not None else [])
                    p.publish(js)

                self._pub_arm_joints[side] = _pub_arm
                node.create_subscription(
                    JointState,
                    state_t,
                    lambda m, s=side: self.ingest_arm_joint_state(
                        s, list(m.position[:6]), m.position[6] if len(m.position) >= 7 else None
                    ),
                    sensor_qos,
                )

        if tf_buffer is not None:
            def _poll_tf() -> None:
                try:
                    tf = tf_buffer.lookup_transform(self.map_frame, self.base_frame, rclpy.time.Time())
                    t = tf.transform.translation
                    r = tf.transform.rotation
                    self.ingest_pose(t.x, t.y, _quat_to_yaw(r.x, r.y, r.z, r.w), from_tf=True)
                except Exception:
                    pass

            node.create_timer(0.05, _poll_tf)

        executor = SingleThreadedExecutor()
        executor.add_node(node)
        self._stop_evt.clear()

        def _spin() -> None:
            while not self._stop_evt.is_set() and rclpy.ok():
                executor.spin_once(timeout_sec=0.05)

        self._cleanup_cb = lambda: (executor.remove_node(node), node.destroy_node())
        self._spin_thread = threading.Thread(target=_spin, name="ros2-portal-spin", daemon=True)
        self._spin_thread.start()
        with self._lock:
            self._connected = True
        logger.info("Connected RosNavAdapter via ROS 2 (%s)", self.ros_distro)

    # --- Lazy ROS 1 (rospy) connection ---

    def _connect_ros1(self) -> None:
        try:
            import rospy
            from actionlib_msgs.msg import GoalID
            from geometry_msgs.msg import PoseStamped, Twist
            from nav_msgs.msg import OccupancyGrid, Odometry, Path
            from sensor_msgs.msg import BatteryState, Image, JointState, LaserScan, PointCloud2
            from std_msgs.msg import Float64
        except ImportError as exc:
            raise RuntimeError(
                f"ROS 1 Python dependencies unavailable for ros_distro={self.ros_distro!r}: {exc}. "
                "Please source /opt/ros/noetic/setup.bash on the onboard Ubuntu computer."
            ) from exc

        pose_cov_cls: Any = None
        try:
            from geometry_msgs.msg import PoseWithCovarianceStamped as _PoseWithCovStamped

            pose_cov_cls = _PoseWithCovStamped
        except ImportError:
            pose_cov_cls = None

        tf2_cls: tuple[Any, Any] | None = None
        try:
            import tf2_ros  # type: ignore

            tf2_cls = (tf2_ros.Buffer, tf2_ros.TransformListener)
        except ImportError:
            tf2_cls = None

        if not rospy.core.is_initialized():
            rospy.init_node("skydive_robot_portal", anonymous=False, disable_signals=True)

        tf_buffer = tf2_cls[0]() if tf2_cls else None
        tf_listener = tf2_cls[1](tf_buffer) if tf2_cls and tf_buffer else None
        self._tf_buffer = tf_buffer
        self._tf_listener = tf_listener

        cmd_vel_pub = rospy.Publisher(str(self.ros_cfg.get("cmd_vel_topic", "/cmd_vel")), Twist, queue_size=10)
        goal_topic = str(self.ros_cfg.get("nav_goal_topic", "/move_base_simple/goal"))
        nav_goal_pub = rospy.Publisher(goal_topic, PoseStamped, queue_size=5)
        init_pose_pub = (
            rospy.Publisher(str(self.ros_cfg.get("initial_pose_topic", "/initialpose")), pose_cov_cls, queue_size=5)
            if pose_cov_cls is not None
            else None
        )
        lift_pub = rospy.Publisher(str(self.ros_cfg.get("lift_cmd_topic", "/lift/target_height_m")), Float64, queue_size=5)
        cancel_topic = str(self.ros_cfg.get("nav_cancel_topic", "/move_base/cancel")).strip()
        nav_cancel_pub = rospy.Publisher(cancel_topic, GoalID, queue_size=2) if cancel_topic else None

        def _pub_cmd(vx: float, vy: float, wz: float) -> None:
            msg = Twist()
            msg.linear.x = vx
            msg.linear.y = vy
            msg.angular.z = wz
            cmd_vel_pub.publish(msg)

        def _pub_goal(x: float, y: float, yaw: float) -> None:
            msg = PoseStamped()
            msg.header.frame_id = self.map_frame
            msg.header.stamp = rospy.Time.now()
            msg.pose.position.x = x
            msg.pose.position.y = y
            qz, qw = _yaw_to_quat_zw(yaw)
            msg.pose.orientation.z = qz
            msg.pose.orientation.w = qw
            nav_goal_pub.publish(msg)

        def _pub_cancel() -> None:
            if nav_cancel_pub is not None:
                nav_cancel_pub.publish(GoalID())
                self._record_nav_cancel_status(True, f"Published cancel GoalID to {cancel_topic}")
            else:
                msg = "ROS 1 nav_cancel_topic is empty; published zero velocity only."
                self._record_nav_cancel_status(False, msg)
                logger.warning("%s", msg)

        def _pub_init_pose(x: float, y: float, yaw: float) -> None:
            if init_pose_pub is None or pose_cov_cls is None:
                return
            msg = pose_cov_cls()
            msg.header.frame_id = self.map_frame
            msg.header.stamp = rospy.Time.now()
            msg.pose.pose.position.x = x
            msg.pose.pose.position.y = y
            qz, qw = _yaw_to_quat_zw(yaw)
            msg.pose.pose.orientation.z = qz
            msg.pose.pose.orientation.w = qw
            cov = [0.0] * 36
            cov[0] = 0.25
            cov[7] = 0.25
            cov[35] = 0.0685
            msg.pose.covariance = cov
            init_pose_pub.publish(msg)

        def _pub_lift(height_m: float) -> None:
            lift_pub.publish(Float64(data=float(height_m)))

        self._pub_cmd_vel = _pub_cmd
        self._pub_nav_goal = _pub_goal
        self._pub_nav_cancel = _pub_cancel
        self._pub_initial_pose = _pub_init_pose if init_pose_pub is not None else None
        self._pub_lift = _pub_lift

        subs = []
        subs.append(
            rospy.Subscriber(
                str(self.ros_cfg.get("odom_topic", "/odom")),
                Odometry,
                lambda m: self.ingest_odom(
                    m.pose.pose.position.x,
                    m.pose.pose.position.y,
                    _quat_to_yaw(
                        m.pose.pose.orientation.x,
                        m.pose.pose.orientation.y,
                        m.pose.pose.orientation.z,
                        m.pose.pose.orientation.w,
                    ),
                    m.twist.twist.linear.x,
                    m.twist.twist.linear.y,
                    m.twist.twist.angular.z,
                ),
                queue_size=1,
            )
        )
        subs.append(
            rospy.Subscriber(
                str(self.ros_cfg.get("map_topic", "/map")),
                OccupancyGrid,
                lambda m: self.ingest_map(
                    m.data, m.info.width, m.info.height, m.info.resolution, m.info.origin.position.x, m.info.origin.position.y
                ),
                queue_size=1,
            )
        )
        if self.lidar_type == "pointcloud2":
            subs.append(
                rospy.Subscriber(
                    str(self.ros_cfg.get("pointcloud_topic", "/velodyne_points")),
                    PointCloud2,
                    self._on_pointcloud_fields,
                    queue_size=1,
                )
            )
        else:
            subs.append(
                rospy.Subscriber(
                    str(self.ros_cfg.get("scan_topic", "/scan")),
                    LaserScan,
                    lambda m: self.ingest_laserscan(
                        m.ranges, m.angle_min, m.angle_increment, m.range_min or 0.15, m.range_max or 6.0
                    ),
                    queue_size=1,
                )
            )
        subs.append(
            rospy.Subscriber(
                str(self.ros_cfg.get("nav_plan_topic", "/move_base/NavfnROS/plan")),
                Path,
                lambda m: self.ingest_nav_path([[round(ps.pose.position.x, 3), round(ps.pose.position.y, 3)] for ps in m.poses]),
                queue_size=1,
            )
        )
        subs.append(
            rospy.Subscriber(
                str(self.ros_cfg.get("battery_topic", "/battery_state")),
                BatteryState,
                lambda m: self.ingest_battery(m.percentage * 100.0 if 0.0 <= m.percentage <= 1.0 else m.percentage),
                queue_size=1,
            )
        )
        subs.append(
            rospy.Subscriber(
                str(self.ros_cfg.get("lift_state_topic", "/lift/height_m")),
                Float64,
                lambda m: self.ingest_lift_height(m.data),
                queue_size=1,
            )
        )

        if self.subscribe_cameras:
            for cid in CAMERA_IDS:
                rgb_t, depth_t = self._camera_topics(cid)
                subs.append(
                    rospy.Subscriber(
                        rgb_t,
                        Image,
                        lambda m, cam_id=cid: self.ingest_camera_rgb(cam_id, m.data, m.width, m.height, m.encoding),
                        queue_size=1,
                    )
                )
                subs.append(
                    rospy.Subscriber(
                        depth_t,
                        Image,
                        lambda m, cam_id=cid: self.ingest_camera_depth(
                            cam_id, m.data, m.width, m.height, m.encoding, bool(m.is_bigendian)
                        ),
                        queue_size=1,
                    )
                )

        if str(self.arms_cfg.get("driver", "pyagxarm")).lower() == "piper_ros":
            for side in ("left", "right"):
                side_cfg = self.arms_cfg.get(side, {})
                state_t = str(side_cfg.get("ros_joint_states_topic", f"/piper_{side}/joint_states_single"))
                cmd_t = str(side_cfg.get("ros_joint_cmd_topic", f"/piper_{side}/joint_ctrl_single"))
                arm_pub = rospy.Publisher(cmd_t, JointState, queue_size=5)

                def _pub_arm(q: list[float], gw: float | None, p=arm_pub) -> None:
                    js = JointState()
                    js.header.stamp = rospy.Time.now()
                    js.name = [f"joint{i+1}" for i in range(6)] + (["gripper"] if gw is not None else [])
                    js.position = list(q) + ([float(gw)] if gw is not None else [])
                    p.publish(js)

                self._pub_arm_joints[side] = _pub_arm
                subs.append(
                    rospy.Subscriber(
                        state_t,
                        JointState,
                        lambda m, s=side: self.ingest_arm_joint_state(
                            s, list(m.position[:6]), m.position[6] if len(m.position) >= 7 else None
                        ),
                        queue_size=1,
                    )
                )

        self._stop_evt.clear()

        def _tf_loop() -> None:
            while not self._stop_evt.is_set() and not rospy.is_shutdown():
                if tf_buffer is not None:
                    try:
                        tf = tf_buffer.lookup_transform(self.map_frame, self.base_frame, rospy.Time(0))
                        t = tf.transform.translation
                        r = tf.transform.rotation
                        self.ingest_pose(t.x, t.y, _quat_to_yaw(r.x, r.y, r.z, r.w), from_tf=True)
                    except Exception:
                        pass
                time.sleep(0.05)

        self._cleanup_cb = lambda: [sub.unregister() for sub in subs]
        self._spin_thread = threading.Thread(target=_tf_loop, name="ros1-tf-poll", daemon=True)
        self._spin_thread.start()
        with self._lock:
            self._connected = True
        logger.info("Connected RosNavAdapter via ROS 1 (%s)", self.ros_distro)
