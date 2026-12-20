"""Dedicated lightweight ROS 2 RealSense camera adapter (RGB + aligned metric depth + CameraInfo).

Designed to coexist safely in the same Python process as ``NavisAdapter`` (which talks to
the dedicated Navis host over HTTP/WS) and ``Ids850ProLiftAdapter`` (which also uses ``rclpy``):
- Subscribes to local ROS 2 RealSense D435i topics on lunarbot-mini-pc:
  - ``scene``:       ``/camera_f/color/image_raw``, ``/camera_f/aligned_depth_to_color/image_raw``
  - ``left_wrist``:  ``/camera_l/color/image_raw``, ``/camera_l/aligned_depth_to_color/image_raw``
  - ``right_wrist``: ``/camera_r/color/image_raw``, ``/camera_r/aligned_depth_to_color/image_raw``
- Performs **on-demand JPEG & depth-preview encoding** with per-frame sequence caching so
  unused lenses consume near-zero CPU and multiple MJPEG clients share the same encoded bytes.
- Never calls ``rclpy.shutdown()`` on close when sharing the global context with other adapters.
"""

from __future__ import annotations

import logging
import math
import threading
import time
from typing import Any

import cv2
import numpy as np

from robot_portal.backends.ros_nav_adapter import (
    decode_depth_image,
    decode_ros_image_to_bgr,
    query_depth_from_array,
    render_depth_preview_jpeg,
    render_placeholder_jpeg,
)
from shared.protocol import CAMERA_IDS, DepthQueryResponse

logger = logging.getLogger("robot_portal.camera_adapter")

DEFAULT_CAMERA_TOPICS: dict[str, dict[str, str]] = {
    "scene": {
        "rgb_topic": "/camera_f/color/image_raw",
        "depth_topic": "/camera_f/aligned_depth_to_color/image_raw",
        "info_topic": "/camera_f/color/camera_info",
    },
    "left_wrist": {
        "rgb_topic": "/camera_l/color/image_raw",
        "depth_topic": "/camera_l/aligned_depth_to_color/image_raw",
        "info_topic": "/camera_l/color/camera_info",
    },
    "right_wrist": {
        "rgb_topic": "/camera_r/color/image_raw",
        "depth_topic": "/camera_r/aligned_depth_to_color/image_raw",
        "info_topic": "/camera_r/color/camera_info",
    },
}


class RosCameraAdapter:
    """Thread-safe ROS 2 multi-camera subscriber with on-demand JPEG caching & calibrated depth queries."""

    def __init__(self, config: dict[str, Any]) -> None:
        self.config = config
        self.cams_cfg: dict[str, Any] = config.get("cameras", {})
        self.ros_cfg: dict[str, Any] = config.get("ros", {})
        self.jpeg_quality = int(self.ros_cfg.get("jpeg_quality", 85))
        self.stale_timeout_s = float(self.ros_cfg.get("camera_stale_timeout_s", 5.0))

        self._lock = threading.RLock()
        self._stop_evt = threading.Event()
        self._thread: threading.Thread | None = None
        self._connected = False

        # Latest raw frames + monotonic sequence counters (encoded to JPEG strictly on demand)
        self._rgb_raw: dict[str, np.ndarray | None] = {cid: None for cid in CAMERA_IDS}
        self._rgb_seq: dict[str, int] = {cid: 0 for cid in CAMERA_IDS}
        self._rgb_ts: dict[str, float] = {cid: 0.0 for cid in CAMERA_IDS}
        self._rgb_jpeg_cache: dict[str, tuple[int, bytes]] = {
            cid: (0, render_placeholder_jpeg(cid, "WAITING FOR ROS2 REALSENSE RGB")) for cid in CAMERA_IDS
        }
        self._stale_rgb_placeholder: dict[str, bytes] = {
            cid: render_placeholder_jpeg(cid, "STALE RGB STREAM") for cid in CAMERA_IDS
        }

        self._depth_m: dict[str, np.ndarray | None] = {cid: None for cid in CAMERA_IDS}
        self._depth_seq: dict[str, int] = {cid: 0 for cid in CAMERA_IDS}
        self._depth_ts: dict[str, float] = {cid: 0.0 for cid in CAMERA_IDS}
        self._depth_jpeg_cache: dict[str, tuple[int, bytes]] = {
            cid: (0, render_placeholder_jpeg(cid, "WAITING FOR ROS2 ALIGNED DEPTH")) for cid in CAMERA_IDS
        }
        self._stale_depth_placeholder: dict[str, bytes] = {
            cid: render_placeholder_jpeg(cid, "STALE DEPTH STREAM") for cid in CAMERA_IDS
        }

        # Optional calibrated intrinsics (fx, fy, cx, cy) from sensor_msgs/CameraInfo
        self._intrinsics: dict[str, tuple[float, float, float, float] | None] = {cid: None for cid in CAMERA_IDS}

    def topic_for(self, camera_id: str, kind: str) -> str:
        cam_cfg = self.cams_cfg.get(camera_id, {})
        defaults = DEFAULT_CAMERA_TOPICS.get(camera_id, DEFAULT_CAMERA_TOPICS["scene"])
        if kind == "info_topic":
            explicit = cam_cfg.get("info_topic")
            if explicit:
                return str(explicit)
            rgb_t = str(cam_cfg.get("rgb_topic", defaults["rgb_topic"]))
            if rgb_t.endswith("/image_raw"):
                return rgb_t[: -len("/image_raw")] + "/camera_info"
            return defaults["info_topic"]
        return str(cam_cfg.get(kind, defaults[kind]))

    def connect(self) -> None:
        """Start background rclpy spin thread subscribing to all configured cameras."""
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_evt.clear()
        self._thread = threading.Thread(target=self._run_ros2_loop, name="ros2-cameras", daemon=True)
        self._thread.start()

    def close(self) -> None:
        self._stop_evt.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=2.0)
        self._thread = None
        with self._lock:
            self._connected = False

    def is_connected(self) -> bool:
        with self._lock:
            return self._connected

    def has_live_frame(self, camera_id: str, depth: bool = False) -> bool:
        if camera_id not in CAMERA_IDS:
            return False
        with self._lock:
            now = time.monotonic()
            ts = self._depth_ts[camera_id] if depth else self._rgb_ts[camera_id]
            return ts > 0.0 and (now - ts) <= self.stale_timeout_s

    # ------------------------------------------------------------------
    # Pure-Python Ingestion Hooks (also used directly by ROS 2 callbacks & unit tests)
    # ------------------------------------------------------------------

    def ingest_rgb(self, camera_id: str, bgr: np.ndarray) -> None:
        if camera_id not in CAMERA_IDS or bgr is None or bgr.size == 0:
            return
        with self._lock:
            self._rgb_raw[camera_id] = bgr
            self._rgb_seq[camera_id] += 1
            self._rgb_ts[camera_id] = time.monotonic()

    def ingest_depth(self, camera_id: str, depth_m: np.ndarray) -> None:
        if camera_id not in CAMERA_IDS or depth_m is None or depth_m.size == 0:
            return
        with self._lock:
            self._depth_m[camera_id] = depth_m.astype(np.float32, copy=False)
            self._depth_seq[camera_id] += 1
            self._depth_ts[camera_id] = time.monotonic()

    def ingest_camera_info(self, camera_id: str, fx: float, fy: float, cx: float, cy: float) -> None:
        if camera_id not in CAMERA_IDS:
            return
        if fx > 1.0 and fy > 1.0:
            with self._lock:
                self._intrinsics[camera_id] = (float(fx), float(fy), float(cx), float(cy))

    # ------------------------------------------------------------------
    # On-Demand JPEG Encoding & Calibrated Metric Depth Query
    # ------------------------------------------------------------------

    def get_camera_jpeg(self, camera_id: str, depth: bool = False) -> bytes:
        if camera_id not in CAMERA_IDS:
            camera_id = "scene"

        if not depth:
            with self._lock:
                now = time.monotonic()
                ts = self._rgb_ts[camera_id]
                if ts <= 0.0:
                    return self._rgb_jpeg_cache[camera_id][1]
                if (now - ts) > self.stale_timeout_s:
                    return self._stale_rgb_placeholder[camera_id]
                seq = self._rgb_seq[camera_id]
                cached_seq, cached_bytes = self._rgb_jpeg_cache[camera_id]
                if seq == cached_seq or self._rgb_raw[camera_id] is None:
                    return cached_bytes
                raw = self._rgb_raw[camera_id]
            assert raw is not None
            ok, buf = cv2.imencode(".jpg", raw, [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality])
            jpg = buf.tobytes() if ok else cached_bytes
            with self._lock:
                self._rgb_jpeg_cache[camera_id] = (seq, jpg)
            return jpg

        with self._lock:
            now = time.monotonic()
            ts = self._depth_ts[camera_id]
            if ts <= 0.0:
                return self._depth_jpeg_cache[camera_id][1]
            if (now - ts) > self.stale_timeout_s:
                return self._stale_depth_placeholder[camera_id]
            seq = self._depth_seq[camera_id]
            cached_seq, cached_bytes = self._depth_jpeg_cache[camera_id]
            if seq == cached_seq or self._depth_m[camera_id] is None:
                return cached_bytes
            raw_d = self._depth_m[camera_id]
        assert raw_d is not None
        jpg = render_depth_preview_jpeg(raw_d) or cached_bytes
        with self._lock:
            self._depth_jpeg_cache[camera_id] = (seq, jpg)
        return jpg

    def query_depth(self, camera_id: str, u: float, v: float) -> DepthQueryResponse:
        if camera_id not in CAMERA_IDS:
            return DepthQueryResponse(camera_id=camera_id, u=u, v=v, valid=False)
        with self._lock:
            if not self.has_live_frame(camera_id, depth=True):
                return DepthQueryResponse(camera_id=camera_id, u=u, v=v, valid=False)
            depth_arr = self._depth_m.get(camera_id)
            depth_copy = None if depth_arr is None else depth_arr.copy()
            intr = self._intrinsics.get(camera_id)
        if depth_copy is None:
            return DepthQueryResponse(camera_id=camera_id, u=u, v=v, valid=False)

        if intr is not None:
            fx, fy, cx, cy = intr
            h, w = depth_copy.shape[:2]
            px = max(0, min(w - 1, int(round(u * (w - 1)))))
            py = max(0, min(h - 1, int(round(v * (h - 1)))))
            patch = depth_copy[max(0, py - 2) : min(h, py + 3), max(0, px - 2) : min(w, px + 3)]
            valid_vals = patch[np.isfinite(patch) & (patch > 0.05) & (patch < 10.0)]
            if valid_vals.size == 0:
                return DepthQueryResponse(camera_id=camera_id, u=u, v=v, valid=False)
            d = float(np.median(valid_vals))
            x_cam = (px - cx) * d / fx
            y_cam = (py - cy) * d / fy
            return DepthQueryResponse(
                camera_id=camera_id,
                u=round(u, 4),
                v=round(v, 4),
                depth_m=round(d, 3),
                point_cam_xyz=[round(x_cam, 3), round(y_cam, 3), round(d, 3)],
                valid=True,
            )

        fov_h = float(self.cams_cfg.get(camera_id, {}).get("fov_h_deg", 72.0))
        return query_depth_from_array(camera_id, depth_copy, u, v, fov_h_deg=fov_h)

    # ------------------------------------------------------------------
    # ROS 2 Humble / Jazzy Subscriber Thread
    # ------------------------------------------------------------------

    def _run_ros2_loop(self) -> None:
        try:
            import rclpy
            from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
            from rclpy.executors import MultiThreadedExecutor
            from rclpy.node import Node
            from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
            from sensor_msgs.msg import CameraInfo, Image
        except ImportError:
            logger.info("rclpy unavailable; RosCameraAdapter running in passive/placeholder mode")
            return

        if not rclpy.ok():
            try:
                rclpy.init(args=None)
            except Exception as exc:
                logger.warning("RosCameraAdapter failed to init rclpy: %s", exc)
                return

        sensor_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )

        def _bind_camera_on_node(n: Any, cid: str) -> tuple[Any, Any, Any]:
            rgb_topic = self.topic_for(cid, "rgb_topic")
            depth_topic = self.topic_for(cid, "depth_topic")
            info_topic = self.topic_for(cid, "info_topic")
            cb_group = MutuallyExclusiveCallbackGroup()

            def _on_rgb(msg: Image) -> None:
                if not msg.data:
                    return
                try:
                    bgr = decode_ros_image_to_bgr(memoryview(msg.data), msg.width, msg.height, msg.encoding)
                except Exception as exc:
                    logger.debug("Skipped RGB frame on %s: %s", rgb_topic, exc)
                    return
                self.ingest_rgb(cid, bgr)

            def _on_depth(msg: Image) -> None:
                if not msg.data:
                    return
                try:
                    depth = decode_depth_image(
                        memoryview(msg.data),
                        msg.width,
                        msg.height,
                        msg.encoding,
                        bool(getattr(msg, "is_bigendian", False)),
                    )
                except Exception as exc:
                    logger.debug("Skipped depth frame on %s: %s", depth_topic, exc)
                    return
                self.ingest_depth(cid, depth)

            def _on_info(msg: CameraInfo) -> None:
                k = getattr(msg, "k", None)
                if k is not None and len(k) >= 6:
                    self.ingest_camera_info(cid, float(k[0]), float(k[4]), float(k[2]), float(k[5]))

            sub_rgb = n.create_subscription(Image, rgb_topic, _on_rgb, sensor_qos, callback_group=cb_group)
            sub_depth = n.create_subscription(Image, depth_topic, _on_depth, sensor_qos, callback_group=cb_group)
            sub_info = n.create_subscription(CameraInfo, info_topic, _on_info, sensor_qos, callback_group=cb_group)
            logger.info("Subscribed camera '%s': rgb=%s depth=%s", cid, rgb_topic, depth_topic)
            return sub_rgb, sub_depth, sub_info

        def _create_node() -> tuple[Any, dict[str, tuple[Any, Any, Any]]]:
            n = Node("skydive_robot_portal_cameras")
            subs = {cid: _bind_camera_on_node(n, cid) for cid in CAMERA_IDS}
            return n, subs

        executor = MultiThreadedExecutor(num_threads=max(1, len(CAMERA_IDS)))
        node, subs_by_cam = _create_node()
        executor.add_node(node)
        last_refresh_mono = time.monotonic()
        resubscribe_interval_s = max(12.0, self.stale_timeout_s * 3.0)
        with self._lock:
            self._connected = True
        try:
            while not self._stop_evt.is_set() and rclpy.ok():
                executor.spin_once(timeout_sec=0.05)
                now = time.monotonic()
                if (now - last_refresh_mono) >= resubscribe_interval_s:
                    # Recover gracefully after lunarbot-cameras.service restarts or hot-replugs:
                    # - If all cameras are stale, recreate the ROS 2 node to refresh DDS discovery.
                    # - If only a subset is stale while its publisher is alive, rebind only that camera.
                    with self._lock:
                        live_map = {
                            c: (self._rgb_ts[c] > 0.0 and (now - self._rgb_ts[c]) <= self.stale_timeout_s)
                            for c in CAMERA_IDS
                        }
                    if not any(live_map.values()):
                        logger.warning(
                            "All ROS 2 camera streams stale for >= %.1fs; refreshing camera node",
                            resubscribe_interval_s,
                        )
                        try:
                            executor.remove_node(node)
                            node.destroy_node()
                        except Exception:
                            pass
                        node, subs_by_cam = _create_node()
                        executor.add_node(node)
                    else:
                        for cid in CAMERA_IDS:
                            if live_map[cid]:
                                continue
                            rgb_topic = self.topic_for(cid, "rgb_topic")
                            try:
                                pub_count = int(node.count_publishers(rgb_topic))
                            except Exception:
                                pub_count = 0
                            if pub_count > 0:
                                logger.warning(
                                    "Camera '%s' stale for >= %.1fs despite %d publisher(s) on %s; rebinding",
                                    cid,
                                    resubscribe_interval_s,
                                    pub_count,
                                    rgb_topic,
                                )
                                for old_sub in subs_by_cam.get(cid, ()):
                                    try:
                                        node.destroy_subscription(old_sub)
                                    except Exception:
                                        pass
                                subs_by_cam[cid] = _bind_camera_on_node(node, cid)
                    last_refresh_mono = now
        except Exception as exc:
            logger.warning("RosCameraAdapter spin loop exited: %s", exc)
        finally:
            with self._lock:
                self._connected = False
            try:
                executor.remove_node(node)
                node.destroy_node()
            except Exception:
                pass
            # Never call rclpy.shutdown() here because Ids850ProLiftAdapter/RosNavAdapter may share the context.
