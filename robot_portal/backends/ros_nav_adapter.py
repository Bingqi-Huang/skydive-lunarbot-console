"""Real-robot ROS 2 (Humble+) / ROS 1 (Noetic) navigation, LiDAR, map & RGB-D adapter.

All ROS client libraries (``rclpy``, ``rospy``, ``tf2_ros``, message packages) are imported lazily
inside ``connect()`` so Mac development environments remain 100% ROS-free and pure helper / backend
unit tests run without ROS installed.
"""

from __future__ import annotations

import logging
import math
import threading
import time
from typing import Any, Callable, Sequence

import cv2
import numpy as np

from shared.protocol import CAMERA_IDS, DepthQueryResponse, OccupancyMapMeta, Pose2D

logger = logging.getLogger("robot_portal.ros_adapter")

ROS2_DISTROS = {"foxy", "galactic", "humble", "iron", "jazzy", "rolling", "ros2"}
ROS1_DISTROS = {"melodic", "noetic", "ros1"}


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

    ca_pose = math.cos(robot_pose.yaw)
    sa_pose = math.sin(robot_pose.yaw)

    for idx in valid_idx:
        dist = float(r_arr[idx])
        rel_ang = float(angles[idx])
        sec = _angle_to_sector_idx(rel_ang)
        if dist < sector_mins[sec]:
            sector_mins[sec] = dist

    if valid_idx.size > 0:
        stride = max(1, int(math.ceil(valid_idx.size / max(1, max_points))))
        for idx in valid_idx[::stride][:max_points]:
            dist = float(r_arr[idx])
            rel_ang = float(angles[idx])
            bx = dist * math.cos(rel_ang)
            by = dist * math.sin(rel_ang)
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

    angles = np.arctan2(pts[:, 1], pts[:, 0])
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
            seen_bins[b] = (float(pts[idx, 0]), float(pts[idx, 1]))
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
    min_m: float = 0.1,
    max_m: float = 3.6,
    quality: int = 82,
) -> bytes:
    """Encode float32 meter depth array into the console's low-saturation warm grayscale JPEG."""
    valid = np.isfinite(depth_m) & (depth_m > 0.0)
    span = max(0.2, max_m - min_m)
    norm = np.clip((np.where(valid, depth_m, min_m) - min_m) / span, 0.0, 1.0)
    g = 60.0 + norm * 185.0
    frame = np.stack([g * 0.86, g * 0.94, g], axis=-1).clip(0, 255).astype(np.uint8)
    frame[~valid] = (54, 54, 54)
    cv2.putText(
        frame,
        f"depth   near {min_m:.1f} m  -  far {max_m:.1f} m",
        (16, 26),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.42,
        (30, 30, 30),
        1,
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


class RosNavAdapter:
    """Bridge AgileX Ranger Mini 3.0 + official ROS navigation/SLAM/sensors to RobotBackend.

    Hardware notes (verified against `ranger_ros2` source; see `docs/hardware/ranger-mini-3.md`):
    - On Ranger Mini 3.0 `ranger_ros2`, publishing `linear.y != 0` switches to `MOTION_MODE_PARALLEL`
      and ignores `angular.z`; during `mode_changing == true` the chassis ignores velocity commands.
    - If the onboard PC runs commercial AgileX Navis instead of open-source ROS, bridge `:9090` WS +
      `/apiUrl` HTTP per `docs/hardware/navis-api.md` (use `/run_management/virtual_joy` outside nav mode).
    """

    def __init__(self, config: dict[str, Any]) -> None:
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
        self.jpeg_quality = int(self.ros_cfg.get("jpeg_quality", 85))

        self._lock = threading.RLock()
        self._connected = False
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
        self._pub_cmd_vel: Callable[[float, float, float], None] | None = None
        self._pub_nav_goal: Callable[[float, float, float], None] | None = None
        self._pub_nav_cancel: Callable[[], None] | None = None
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
        )
        with self._lock:
            self._lidar_sectors = sectors
            self._scan_xy_map = pts

    def ingest_nav_path(self, points_xy: list[list[float]]) -> None:
        with self._lock:
            self._nav_path = points_xy

    def ingest_battery(self, pct: float) -> None:
        with self._lock:
            self._battery_pct = round(max(0.0, min(100.0, float(pct))), 1)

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

    # --- Downstream ROS publishers ---

    def publish_cmd_vel(self, vx: float, vy: float, wz: float) -> None:
        if self._pub_cmd_vel is not None:
            self._pub_cmd_vel(float(vx), float(vy), float(wz))

    def publish_nav_goal(self, x: float, y: float, yaw: float) -> None:
        if self._pub_nav_goal is not None:
            self._pub_nav_goal(float(x), float(y), float(yaw))

    def cancel_nav(self) -> None:
        if self._pub_nav_cancel is not None:
            self._pub_nav_cancel()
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
            "scene": ("/camera_scene/color/image_raw", "/camera_scene/depth/image_rect_raw"),
            "left_wrist": ("/camera_left/color/image_raw", "/camera_left/depth/image_rect_raw"),
            "right_wrist": ("/camera_right/color/image_raw", "/camera_right/depth/image_rect_raw"),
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
        _tf_listener = tf2_cls[1](tf_buffer, node) if tf2_cls and tf_buffer else None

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
        lift_pub = node.create_publisher(Float64, str(self.ros_cfg.get("lift_cmd_topic", "/lift/target_height_m")), 10)

        cancel_topic = str(self.ros_cfg.get("nav_cancel_topic", "")).strip()
        nav_cancel_pub = node.create_publisher(GoalID, cancel_topic, 5) if cancel_topic else None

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
            if nav_cancel_pub is not None:
                nav_cancel_pub.publish(GoalID())

        def _pub_lift(height_m: float) -> None:
            msg = Float64()
            msg.data = float(height_m)
            lift_pub.publish(msg)

        self._pub_cmd_vel = _pub_cmd
        self._pub_nav_goal = _pub_goal
        self._pub_nav_cancel = _pub_cancel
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
        node.create_subscription(
            Float64,
            str(self.ros_cfg.get("lift_state_topic", "/lift/height_m")),
            lambda m: self.ingest_lift_height(m.data),
            sensor_qos,
        )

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

        tf2_cls: tuple[Any, Any] | None = None
        try:
            import tf2_ros  # type: ignore

            tf2_cls = (tf2_ros.Buffer, tf2_ros.TransformListener)
        except ImportError:
            tf2_cls = None

        if not rospy.core.is_initialized():
            rospy.init_node("skydive_robot_portal", anonymous=False, disable_signals=True)

        tf_buffer = tf2_cls[0]() if tf2_cls else None
        _tf_listener = tf2_cls[1](tf_buffer) if tf2_cls and tf_buffer else None

        cmd_vel_pub = rospy.Publisher(str(self.ros_cfg.get("cmd_vel_topic", "/cmd_vel")), Twist, queue_size=10)
        goal_topic = str(self.ros_cfg.get("nav_goal_topic", "/move_base_simple/goal"))
        nav_goal_pub = rospy.Publisher(goal_topic, PoseStamped, queue_size=5)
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

        def _pub_lift(height_m: float) -> None:
            lift_pub.publish(Float64(data=float(height_m)))

        self._pub_cmd_vel = _pub_cmd
        self._pub_nav_goal = _pub_goal
        self._pub_nav_cancel = _pub_cancel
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
