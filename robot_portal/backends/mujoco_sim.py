"""Cross-platform, thread-safe MuJoCo 3D camera renderer (RGB + metric Depth) for MockRobotBackend.

Design guarantees:
- Gracefully optional: if ``mujoco`` is not installed (e.g. minimal onboard Linux PC),
  ``render_camera_pair`` returns ``None`` cleanly without crashing import or startup.
- Independent dual lift column support: drives ``left_lift_joint`` and ``right_lift_joint``
  separately from ``RobotVisualState.left_lift_m`` and ``RobotVisualState.right_lift_m``.
- Responsive mock streaming: skips redundant re-renders when state is unchanged, throttles
  per-camera live MJPEG refreshes to ~8-10 Hz (``min_stream_interval_s = 0.11`` s), and
  coalesces asynchronous background refreshes off the 20 Hz control loop lock so interactive
  controls never stall.
- Uses a single process-wide GL worker thread & cached Renderer per ``(scene, W, H)`` so
  multiple ``MockRobotBackend`` instances (pytest, hot-reload) never hang on duplicate GL contexts.
"""

from __future__ import annotations

import atexit
import importlib.util
import logging
import math
import queue
import threading
import time
from concurrent.futures import Future
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Sequence

import cv2
import numpy as np

from robot_portal.backends.mujoco_env import configure_mujoco_gl
from robot_portal.config import REPO_ROOT

logger = logging.getLogger("robot_portal.mujoco_sim")

DEFAULT_LAB_SCENE_PATH = REPO_ROOT / "assets" / "mjcf" / "lab_mock_scene.xml"

CAMERA_TO_MJCF_NAME: dict[str, str] = {
    "scene": "scene_camera_color",
    "left_wrist": "left_wrist_camera_color",
    "right_wrist": "right_wrist_camera_color",
}


def is_mujoco_available() -> bool:
    """Return True if the optional ``mujoco`` package can be imported."""
    return importlib.util.find_spec("mujoco") is not None


@dataclass(frozen=True)
class RobotVisualState:
    base_x: float
    base_y: float
    base_yaw: float
    wheel_steering_rad: tuple[float, float, float, float]
    wheel_spin_rad: tuple[float, float, float, float]
    left_lift_m: float
    right_lift_m: float
    left_q: tuple[float, float, float, float, float, float]
    right_q: tuple[float, float, float, float, float, float]
    left_gripper_m: float
    right_gripper_m: float
    estop_active: bool = False

    @property
    def lift_height_m(self) -> float:
        return round(0.5 * (self.left_lift_m + self.right_lift_m), 4)


class _SharedGLRuntime:
    """Process-wide singleton GL worker thread & cached MuJoCo model/renderer.

    Uses a dedicated daemon thread + queue + atexit hook so all OpenGL context
    creation, rendering, and ``Renderer.close()`` teardown happen strictly on the
    same thread (preventing macOS CGL / Linux EGL shutdown hangs).
    """

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._queue: queue.Queue[tuple[Callable[[], Any], Future[Any]] | None] = queue.Queue()
        self._thread: threading.Thread | None = None
        self._shutting_down = False
        self._entries: dict[tuple[str, int, int], dict[str, Any]] = {}
        atexit.register(self.shutdown)

    def _ensure_worker(self) -> None:
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return
            self._shutting_down = False
            self._thread = threading.Thread(
                target=self._worker_loop,
                name="mujoco_gl",
                daemon=True,
            )
            self._thread.start()

    def _worker_loop(self) -> None:
        while True:
            item = self._queue.get()
            if item is None:
                break
            fn, fut = item
            if fut.set_running_or_notify_cancel():
                try:
                    res = fn()
                except BaseException as exc:
                    fut.set_exception(exc)
                else:
                    fut.set_result(res)
        # Tear down all MuJoCo Renderers on the same GL thread that created them.
        for entry in list(self._entries.values()):
            renderer = entry.get("renderer")
            if renderer is not None:
                try:
                    renderer.close()
                except Exception:
                    pass
                entry["renderer"] = None
        self._entries.clear()

    def _submit(self, fn: Callable[[], Any]) -> Future[Any]:
        fut: Future[Any] = Future()
        with self._lock:
            if self._shutting_down:
                fut.set_exception(RuntimeError("MuJoCo GL runtime is shutting down"))
                return fut
        self._ensure_worker()
        self._queue.put((fn, fut))
        return fut

    def shutdown(self) -> None:
        with self._lock:
            if self._shutting_down:
                return
            self._shutting_down = True
            worker = self._thread
        if worker is not None and worker.is_alive():
            self._queue.put(None)
            worker.join(timeout=3.0)

    def _get_or_create(self, scene_path: Path, width: int, height: int) -> dict[str, Any]:
        key = (str(scene_path.resolve()), width, height)
        if key in self._entries:
            return self._entries[key]

        configure_mujoco_gl()
        import mujoco  # type: ignore

        model = mujoco.MjModel.from_xml_path(str(scene_path))
        data = mujoco.MjData(model)

        jnt_qpos: dict[str, int] = {}
        for jid in range(model.njnt):
            jname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, jid)
            if jname:
                jnt_qpos[jname] = int(model.jnt_qposadr[jid])

        renderer = None
        vis_opt = None
        gl_ok = False
        try:
            renderer = mujoco.Renderer(model, height=height, width=width)
            vis_opt = mujoco.MjvOption()
            vis_opt.geomgroup[:] = [1, 1, 1, 0, 0, 0]
            gl_ok = True
            logger.info("MuJoCo 3D renderer ready (%dx%d, scene=%s)", width, height, scene_path.name)
        except Exception as exc:
            logger.warning("OpenGL context unavailable (%s); using pure-CPU 3D kinematics fallback renderer", exc)

        entry = {
            "mj": mujoco,
            "model": model,
            "data": data,
            "renderer": renderer,
            "vis_opt": vis_opt,
            "gl_ok": gl_ok,
            "jnt_qpos": jnt_qpos,
            "width": width,
            "height": height,
        }
        self._entries[key] = entry
        return entry

    @staticmethod
    def _apply_state(entry: dict[str, Any], state: RobotVisualState) -> None:
        mj = entry["mj"]
        m = entry["model"]
        d = entry["data"]
        jnt_qpos = entry["jnt_qpos"]

        half_yaw = 0.5 * state.base_yaw
        d.qpos[0] = state.base_x
        d.qpos[1] = state.base_y
        d.qpos[2] = 0.0
        d.qpos[3] = math.cos(half_yaw)
        d.qpos[4] = 0.0
        d.qpos[5] = 0.0
        d.qpos[6] = math.sin(half_yaw)

        for corner, steer, spin in zip(
            ("fl", "fr", "rl", "rr"), state.wheel_steering_rad, state.wheel_spin_rad
        ):
            d.qpos[jnt_qpos[f"{corner}_steering_joint"]] = steer
            d.qpos[jnt_qpos[f"{corner}_wheel_joint"]] = spin

        lift_l = max(0.0, min(0.69, state.left_lift_m))
        lift_r = max(0.0, min(0.69, state.right_lift_m))
        for side, lift_h, q_arm, grip_w in (
            ("left", lift_l, state.left_q, state.left_gripper_m),
            ("right", lift_r, state.right_q, state.right_gripper_m),
        ):
            d.qpos[jnt_qpos[f"{side}_lift_joint"]] = lift_h
            for i in range(6):
                d.qpos[jnt_qpos[f"{side}_arm_joint{i + 1}"]] = q_arm[i]
            half_w = max(0.0, min(0.05, grip_w * 0.5))
            d.qpos[jnt_qpos[f"{side}_gripper_joint1"]] = half_w
            d.qpos[jnt_qpos[f"{side}_gripper_joint2"]] = -half_w

        mj.mj_forward(m, d)

    @staticmethod
    def _render_cpu_fallback(entry: dict[str, Any], cam_name: str) -> tuple[np.ndarray, np.ndarray]:
        """Pure-CPU 3D pinhole projection fallback driven by MuJoCo CPU mj_forward kinematics."""
        mj = entry["mj"]
        m = entry["model"]
        d = entry["data"]
        w, h = entry["width"], entry["height"]
        cid = mj.mj_name2id(m, mj.mjtObj.mjOBJ_CAMERA, cam_name)
        fovy_deg = float(m.cam_fovy[cid]) if cid >= 0 and m.cam_fovy[cid] > 1.0 else 58.0
        fy = (h * 0.5) / math.tan(math.radians(fovy_deg) * 0.5)
        fx = fy
        cx, cy = w * 0.5, h * 0.5
        cam_pos = d.cam_xpos[cid]
        R_wc = d.cam_xmat[cid].reshape(3, 3)  # columns = +X right, +Y up, -Z forward

        bgr = np.full((h, w, 3), (234, 240, 244), dtype=np.uint8)
        depth_m = np.full((h, w), 6.0, dtype=np.float32)

        def proj_pt(pt_w: np.ndarray) -> tuple[float, float, float] | None:
            v = R_wc.T @ (pt_w - cam_pos)
            z = float(-v[2])
            if z <= 0.04:
                return None
            u = cx + fx * float(v[0]) / z
            vp = cy - fy * float(v[1]) / z
            return u, vp, z

        # Draw ground plane horizon / rays
        for row in range(h // 2, h, 4):
            y_dir = -(row - cy) / fy
            ray_w = R_wc @ np.array([0.0, y_dir, -1.0])
            if ray_w[2] < -1e-4:
                t = -cam_pos[2] / ray_w[2]
                if 0.1 < t < 10.0:
                    bgr[row : min(h, row + 4), :] = (218, 226, 232)
                    depth_m[row : min(h, row + 4), :] = float(t)

        # Painter-sort primitive lab geoms (boxes & cylinders) + arm link joints
        draw_items: list[tuple[float, Any]] = []
        for gid in range(m.ngeom):
            gtype = int(m.geom_type[gid])
            if gtype not in (int(mj.mjtGeom.mjGEOM_BOX), int(mj.mjtGeom.mjGEOM_CYLINDER)):
                continue
            if m.geom_group[gid] >= 3:
                continue  # skip hidden collision geoms
            pos = d.geom_xpos[gid]
            v = R_wc.T @ (pos - cam_pos)
            z = float(-v[2])
            if z <= 0.05 or z > 9.0:
                continue
            sz = m.geom_size[gid]
            rgba = m.geom_rgba[gid]
            col_bgr = (int(rgba[2] * 255), int(rgba[1] * 255), int(rgba[0] * 255))
            rmat = d.geom_xmat[gid].reshape(3, 3)
            hx, hy, hz = (sz[0], sz[1], sz[2]) if gtype == int(mj.mjtGeom.mjGEOM_BOX) else (sz[0], sz[0], sz[1])
            corners = []
            for sx in (-hx, hx):
                for sy in (-hy, hy):
                    for sz_v in (-hz, hz):
                        p = proj_pt(pos + rmat @ np.array([sx, sy, sz_v]))
                        if p is not None:
                            corners.append(p)
            if len(corners) >= 3:
                pts2d = np.array([[int(round(c[0])), int(round(c[1]))] for c in corners], dtype=np.int32)
                hull = cv2.convexHull(pts2d)
                draw_items.append((z, ("poly", hull, col_bgr, z)))

        # Project independent lift carriages + articulated dual PiperX arm skeletons
        for side, col_bgr, carriage_bgr in (
            ("left", (75, 82, 92), (195, 202, 210)),
            ("right", (85, 92, 102), (182, 190, 200)),
        ):
            cbid = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, f"{side}_lift_carriage_link")
            if cbid >= 0:
                cpos = d.xpos[cbid]
                crmat = d.xmat[cbid].reshape(3, 3)
                sign_y = 1.0 if side == "left" else -1.0
                c_corners = []
                for sx in (0.0, 0.36):
                    for sy in (sign_y * 0.04, sign_y * 0.17):
                        for sz_v in (-0.06, 0.04):
                            cp = proj_pt(cpos + crmat @ np.array([sx, sy, sz_v]))
                            if cp is not None:
                                c_corners.append(cp)
                if len(c_corners) >= 3:
                    cpts2d = np.array([[int(round(c[0])), int(round(c[1]))] for c in c_corners], dtype=np.int32)
                    cz = float(np.mean([c[2] for c in c_corners]))
                    draw_items.append((cz, ("poly", cv2.convexHull(cpts2d), carriage_bgr, cz)))

            chain = [
                f"{side}_arm_base_link",
                f"{side}_arm_link2",
                f"{side}_arm_link3",
                f"{side}_arm_link4",
                f"{side}_gripper_base_link",
                f"{side}_ee_link",
            ]
            pts = []
            for bname in chain:
                bid = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, bname)
                if bid >= 0:
                    p = proj_pt(d.xpos[bid])
                    if p is not None:
                        pts.append(p)
            for p0, p1 in zip(pts, pts[1:]):
                zm = 0.5 * (p0[2] + p1[2])
                draw_items.append((zm, ("seg", (int(p0[0]), int(p0[1])), (int(p1[0]), int(p1[1])), col_bgr, zm)))

            # Project solid gripper housing box so wrist & lift changes are unmistakably visible in CPU fallback
            gbid = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, f"{side}_gripper_base_link")
            if gbid >= 0:
                gpos = d.xpos[gbid]
                grmat = d.xmat[gbid].reshape(3, 3)
                g_corners = []
                for sx in (-0.04, 0.04):
                    for sy in (-0.06, 0.06):
                        for sz_v in (0.0, 0.14):
                            gp = proj_pt(gpos + grmat @ np.array([sx, sy, sz_v]))
                            if gp is not None:
                                g_corners.append(gp)
                if len(g_corners) >= 3:
                    gpts2d = np.array([[int(round(c[0])), int(round(c[1]))] for c in g_corners], dtype=np.int32)
                    gz = float(np.mean([c[2] for c in g_corners]))
                    draw_items.append((gz, ("poly", cv2.convexHull(gpts2d), (45, 50, 58), gz)))

        draw_items.sort(key=lambda item: item[0], reverse=True)
        for _, payload in draw_items:
            kind = payload[0]
            if kind == "poly":
                _, hull, col_bgr, z = payload
                cv2.fillConvexPoly(bgr, hull, col_bgr, cv2.LINE_AA)
                cv2.polylines(bgr, [hull], True, (35, 35, 35), 1, cv2.LINE_AA)
                cv2.fillConvexPoly(depth_m, hull, float(z))
            else:
                _, p0, p1, col_bgr, z = payload
                thick = max(8, int(round(16.0 / max(0.4, z))))
                cv2.line(bgr, p0, p1, col_bgr, thick, cv2.LINE_AA)
                cv2.circle(bgr, p1, max(5, thick // 2), (90, 119, 200), -1, cv2.LINE_AA)
                cv2.line(depth_m, p0, p1, float(z), thick)

        return bgr, depth_m

    def submit_render(
        self,
        scene_path: Path,
        width: int,
        height: int,
        camera_id: str,
        state: RobotVisualState,
        *,
        include_depth: bool = True,
    ) -> Future[tuple[np.ndarray, np.ndarray | None]]:
        def _job() -> tuple[np.ndarray, np.ndarray | None]:
            entry = self._get_or_create(scene_path, width, height)
            cam_name = CAMERA_TO_MJCF_NAME.get(camera_id, "scene_camera_color")
            self._apply_state(entry, state)

            if not entry["gl_ok"] or entry["renderer"] is None:
                bgr_cpu, depth_cpu = self._render_cpu_fallback(entry, cam_name)
                return bgr_cpu, (depth_cpu if include_depth else None)

            renderer = entry["renderer"]
            data = entry["data"]
            opt = entry["vis_opt"]

            renderer.disable_depth_rendering()
            renderer.update_scene(data, camera=cam_name, scene_option=opt)
            rgb = renderer.render()
            bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)

            if not include_depth:
                return bgr, None

            renderer.enable_depth_rendering()
            renderer.update_scene(data, camera=cam_name, scene_option=opt)
            depth_m = np.asarray(renderer.render(), dtype=np.float32)
            renderer.disable_depth_rendering()

            depth_m = np.where(np.isfinite(depth_m) & (depth_m > 0.01), np.minimum(depth_m, 10.0), 10.0).astype(
                np.float32
            )
            return bgr, depth_m

        return self._submit(_job)

    def render(
        self,
        scene_path: Path,
        width: int,
        height: int,
        camera_id: str,
        state: RobotVisualState,
        *,
        include_depth: bool = True,
    ) -> tuple[np.ndarray, np.ndarray | None]:
        return self.submit_render(
            scene_path, width, height, camera_id, state, include_depth=include_depth
        ).result(timeout=15.0)


_SHARED_RUNTIME = _SharedGLRuntime()


class MuJoCoCameraRenderer:
    """Thread-safe facade over the shared cross-platform MuJoCo 3D camera renderer."""

    def __init__(
        self,
        scene_path: Path | str | None = None,
        width: int = 640,
        height: int = 480,
        min_stream_interval_s: float = 0.11,
    ) -> None:
        self._scene_path = Path(scene_path) if scene_path else DEFAULT_LAB_SCENE_PATH
        self._width = int(width)
        self._height = int(height)
        self._min_stream_interval_s = max(0.02, float(min_stream_interval_s))
        self._cache_lock = threading.Lock()
        # Per-camera cache: (timestamp, state, bgr, optional depth_m)
        self._cache: dict[str, tuple[float, RobotVisualState, np.ndarray, np.ndarray | None]] = {}
        self._inflight: dict[str, Future[tuple[np.ndarray, np.ndarray | None]]] = {}
        self._available = is_mujoco_available()
        self._warned_unavailable = False
        self._closed = False

    @property
    def available(self) -> bool:
        return self._available and not self._closed and self._scene_path.exists()

    def _schedule_async_refresh(self, camera_id: str, state: RobotVisualState, *, include_depth: bool) -> None:
        """Kick off a single non-blocking background render if none is in flight for camera_id."""
        with self._cache_lock:
            existing = self._inflight.get(camera_id)
            if existing is not None and not existing.done():
                return
            fut = _SHARED_RUNTIME.submit_render(
                self._scene_path,
                self._width,
                self._height,
                camera_id,
                state,
                include_depth=include_depth,
            )
            self._inflight[camera_id] = fut

        def _on_done(done_fut: Future[tuple[np.ndarray, np.ndarray | None]]) -> None:
            try:
                bgr, depth_m = done_fut.result()
            except Exception as exc:
                logger.warning("Async MuJoCo render failed for %s: %s", camera_id, exc)
                bgr, depth_m = None, None
            with self._cache_lock:
                if self._inflight.get(camera_id) is done_fut:
                    self._inflight.pop(camera_id, None)
                if not self._closed and bgr is not None:
                    self._cache[camera_id] = (time.monotonic(), state, bgr, depth_m)

        fut.add_done_callback(_on_done)

    def render_rgb(
        self,
        camera_id: str,
        state: RobotVisualState,
        *,
        allow_stale: bool = False,
    ) -> np.ndarray | None:
        """Render RGB BGR image only (skips depth rendering pass when depth is not requested)."""
        if self._closed or not self._scene_path.exists():
            return None
        if not self._available:
            if not self._warned_unavailable:
                self._warned_unavailable = True
                logger.info("Optional package 'mujoco' is not installed; falling back to synthetic cameras")
            return None

        now = time.monotonic()
        with self._cache_lock:
            cached = self._cache.get(camera_id)
            if cached is not None:
                ts, prev_state, prev_bgr, _ = cached
                if prev_state == state:
                    return prev_bgr
                if allow_stale:
                    need_refresh = (now - ts) >= self._min_stream_interval_s
                    cached_bgr = prev_bgr
                else:
                    need_refresh = False
                    cached_bgr = None
            else:
                need_refresh = False
                cached_bgr = None

        if allow_stale and cached_bgr is not None:
            if need_refresh:
                self._schedule_async_refresh(camera_id, state, include_depth=False)
            return cached_bgr

        try:
            bgr, _ = _SHARED_RUNTIME.render(
                self._scene_path, self._width, self._height, camera_id, state, include_depth=False
            )
        except ImportError:
            self._available = False
            if not self._warned_unavailable:
                self._warned_unavailable = True
                logger.info("Optional package 'mujoco' unavailable; falling back to synthetic cameras")
            return None
        except Exception as exc:
            logger.warning("MuJoCo RGB render failed for %s: %s", camera_id, exc)
            return None

        with self._cache_lock:
            if not self._closed:
                # Preserve existing depth if state matched (unlikely here), otherwise store None until depth requested
                self._cache[camera_id] = (time.monotonic(), state, bgr, None)
        return bgr

    def render_camera_pair(
        self,
        camera_id: str,
        state: RobotVisualState,
        *,
        allow_stale: bool = False,
    ) -> tuple[np.ndarray, np.ndarray] | None:
        if self._closed or not self._scene_path.exists():
            return None
        if not self._available:
            if not self._warned_unavailable:
                self._warned_unavailable = True
                logger.info("Optional package 'mujoco' is not installed; falling back to synthetic cameras")
            return None

        now = time.monotonic()
        with self._cache_lock:
            cached = self._cache.get(camera_id)
            if cached is not None and cached[3] is not None:
                ts, prev_state, prev_bgr, prev_depth = cached
                if prev_state == state:
                    return prev_bgr, prev_depth
                if allow_stale:
                    need_refresh = (now - ts) >= self._min_stream_interval_s
                    cached_pair: tuple[np.ndarray, np.ndarray] | None = (prev_bgr, prev_depth)
                else:
                    need_refresh = False
                    cached_pair = None
            else:
                need_refresh = False
                cached_pair = None

        if allow_stale and cached_pair is not None:
            if need_refresh:
                self._schedule_async_refresh(camera_id, state, include_depth=True)
            return cached_pair

        try:
            bgr, depth_m = _SHARED_RUNTIME.render(
                self._scene_path, self._width, self._height, camera_id, state, include_depth=True
            )
        except ImportError:
            self._available = False
            if not self._warned_unavailable:
                self._warned_unavailable = True
                logger.info("Optional package 'mujoco' unavailable; falling back to synthetic cameras")
            return None
        except Exception as exc:
            logger.warning("MuJoCo render failed for %s: %s", camera_id, exc)
            return None

        assert depth_m is not None
        with self._cache_lock:
            if not self._closed:
                self._cache[camera_id] = (time.monotonic(), state, bgr, depth_m)
        return bgr, depth_m

    def close(self) -> None:
        # Shared process-wide GL context stays alive for subsequent backends/tests.
        self._closed = True
        with self._cache_lock:
            self._cache.clear()
            self._inflight.clear()


# Backward-compatible alias
MuJoCoMockRenderer = MuJoCoCameraRenderer


def build_visual_state(
    base_x: float,
    base_y: float,
    base_yaw: float,
    wheel_steering_rad: Sequence[float],
    wheel_spin_rad: Sequence[float],
    left_q: Sequence[float],
    right_q: Sequence[float],
    left_gripper_m: float,
    right_gripper_m: float,
    *,
    left_lift_m: float | None = None,
    right_lift_m: float | None = None,
    lift_height_m: float = 0.0,
    estop_active: bool = False,
) -> RobotVisualState:
    ll = float(lift_height_m if left_lift_m is None else left_lift_m)
    lr = float(lift_height_m if right_lift_m is None else right_lift_m)
    return RobotVisualState(
        base_x=round(float(base_x), 4),
        base_y=round(float(base_y), 4),
        base_yaw=round(float(base_yaw), 4),
        wheel_steering_rad=tuple(round(float(v), 4) for v in wheel_steering_rad[:4]),  # type: ignore[arg-type]
        wheel_spin_rad=tuple(round(float(v), 4) for v in wheel_spin_rad[:4]),  # type: ignore[arg-type]
        left_lift_m=round(ll, 4),
        right_lift_m=round(lr, 4),
        left_q=tuple(round(float(v), 4) for v in left_q[:6]),  # type: ignore[arg-type]
        right_q=tuple(round(float(v), 4) for v in right_q[:6]),  # type: ignore[arg-type]
        left_gripper_m=round(float(left_gripper_m), 4),
        right_gripper_m=round(float(right_gripper_m), 4),
        estop_active=bool(estop_active),
    )
