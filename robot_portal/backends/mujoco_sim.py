"""Cross-platform, thread-safe MuJoCo 3D camera renderer (RGB + metric Depth) for MockRobotBackend.

Design guarantees:
- Works on macOS (native CGL, zero discrete GPU required) and Linux (CPU Mesa llvmpipe EGL,
  OSMesa, or hardware EGL; zero GPU required).
- Uses a single process-wide GL worker thread & cached Renderer per (scene, W, H) so multiple
  MockRobotBackend instances (e.g. pytest, hot-reload) never hang on duplicate EGL contexts.
- If OpenGL is unavailable altogether (minimal headless container without Mesa/OSMesa),
  automatically falls back to a pure-CPU 3D pinhole projection renderer driven by MuJoCo's
  CPU ``mj_forward`` kinematics + true metric depth.
"""

from __future__ import annotations

import logging
import math
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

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


@dataclass(frozen=True)
class RobotVisualState:
    base_x: float
    base_y: float
    base_yaw: float
    wheel_steering_rad: tuple[float, float, float, float]
    wheel_spin_rad: tuple[float, float, float, float]
    lift_height_m: float
    left_q: tuple[float, float, float, float, float, float]
    right_q: tuple[float, float, float, float, float, float]
    left_gripper_m: float
    right_gripper_m: float
    estop_active: bool = False


class _SharedGLRuntime:
    """Process-wide singleton GL worker thread & cached MuJoCo model/renderer."""

    def __init__(self) -> None:
        self._executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix="mujoco_gl")
        self._entries: dict[tuple[str, int, int], dict[str, Any]] = {}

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

        lift_h = max(0.0, min(0.69, state.lift_height_m))
        for side, q_arm, grip_w in (
            ("left", state.left_q, state.left_gripper_m),
            ("right", state.right_q, state.right_gripper_m),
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
        fx = fy = 615.0
        cx, cy = w * 0.5, h * 0.5

        cid = mj.mj_name2id(m, mj.mjtObj.mjOBJ_CAMERA, cam_name)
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

        # Project articulated dual PiperX arm skeletons
        for side, col_bgr in (("left", (75, 82, 92)), ("right", (85, 92, 102))):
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

        draw_items.sort(key=lambda item: item[0], reverse=True)
        for _, payload in draw_items:
            kind = payload[0]
            if kind == "poly":
                _, hull, col_bgr, z = payload
                cv2.fillConvexPoly(bgr, hull, col_bgr, cv2.LINE_AA)
                cv2.polylines(bgr, [hull], True, (60, 60, 60), 1, cv2.LINE_AA)
                cv2.fillConvexPoly(depth_m, hull, float(z))
            else:
                _, p0, p1, col_bgr, z = payload
                cv2.line(bgr, p0, p1, col_bgr, 6, cv2.LINE_AA)
                cv2.circle(bgr, p1, 5, (90, 119, 200), -1, cv2.LINE_AA)
                cv2.line(depth_m, p0, p1, float(z), 6)

        return bgr, depth_m

    def render(self, scene_path: Path, width: int, height: int, camera_id: str, state: RobotVisualState) -> tuple[np.ndarray, np.ndarray]:
        def _job() -> tuple[np.ndarray, np.ndarray]:
            entry = self._get_or_create(scene_path, width, height)
            cam_name = CAMERA_TO_MJCF_NAME.get(camera_id, "scene_camera_color")
            self._apply_state(entry, state)

            if not entry["gl_ok"] or entry["renderer"] is None:
                return self._render_cpu_fallback(entry, cam_name)

            renderer = entry["renderer"]
            data = entry["data"]
            opt = entry["vis_opt"]

            renderer.disable_depth_rendering()
            renderer.update_scene(data, camera=cam_name, scene_option=opt)
            rgb = renderer.render()
            bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)

            renderer.enable_depth_rendering()
            renderer.update_scene(data, camera=cam_name, scene_option=opt)
            depth_m = np.asarray(renderer.render(), dtype=np.float32)
            renderer.disable_depth_rendering()

            depth_m = np.where(np.isfinite(depth_m) & (depth_m > 0.01), np.minimum(depth_m, 10.0), 10.0).astype(
                np.float32
            )
            return bgr, depth_m

        return self._executor.submit(_job).result(timeout=15.0)


_SHARED_RUNTIME = _SharedGLRuntime()


class MuJoCoMockRenderer:
    """Thread-safe facade over the shared cross-platform MuJoCo 3D renderer."""

    def __init__(
        self,
        scene_path: Path | str | None = None,
        width: int = 640,
        height: int = 480,
        cache_ttl_s: float = 0.025,
    ) -> None:
        self._scene_path = Path(scene_path) if scene_path else DEFAULT_LAB_SCENE_PATH
        self._width = int(width)
        self._height = int(height)
        self._cache_ttl_s = float(cache_ttl_s)
        self._cache_lock = threading.Lock()
        self._cache: dict[str, tuple[float, RobotVisualState, np.ndarray, np.ndarray]] = {}
        self._closed = False

    def render_camera_pair(
        self,
        camera_id: str,
        state: RobotVisualState,
    ) -> tuple[np.ndarray, np.ndarray] | None:
        if self._closed or not self._scene_path.exists():
            return None
        now = time.monotonic()
        with self._cache_lock:
            cached = self._cache.get(camera_id)
            if cached is not None:
                ts, prev_state, prev_bgr, prev_depth = cached
                if prev_state == state or (now - ts) < self._cache_ttl_s:
                    return prev_bgr.copy(), prev_depth.copy()

        try:
            bgr, depth_m = _SHARED_RUNTIME.render(self._scene_path, self._width, self._height, camera_id, state)
        except Exception as exc:
            logger.warning("MuJoCo render failed for %s: %s", camera_id, exc)
            return None

        with self._cache_lock:
            self._cache[camera_id] = (time.monotonic(), state, bgr, depth_m)
        return bgr.copy(), depth_m.copy()

    def close(self) -> None:
        # Shared process-wide GL context stays alive for subsequent backends/tests.
        self._closed = True
        with self._cache_lock:
            self._cache.clear()


def build_visual_state(
    base_x: float,
    base_y: float,
    base_yaw: float,
    wheel_steering_rad: Sequence[float],
    wheel_spin_rad: Sequence[float],
    lift_height_m: float,
    left_q: Sequence[float],
    right_q: Sequence[float],
    left_gripper_m: float,
    right_gripper_m: float,
    estop_active: bool = False,
) -> RobotVisualState:
    return RobotVisualState(
        base_x=round(float(base_x), 4),
        base_y=round(float(base_y), 4),
        base_yaw=round(float(base_yaw), 4),
        wheel_steering_rad=tuple(round(float(v), 4) for v in wheel_steering_rad[:4]),  # type: ignore[arg-type]
        wheel_spin_rad=tuple(round(float(v), 4) for v in wheel_spin_rad[:4]),  # type: ignore[arg-type]
        lift_height_m=round(float(lift_height_m), 4),
        left_q=tuple(round(float(v), 4) for v in left_q[:6]),  # type: ignore[arg-type]
        right_q=tuple(round(float(v), 4) for v in right_q[:6]),  # type: ignore[arg-type]
        left_gripper_m=round(float(left_gripper_m), 4),
        right_gripper_m=round(float(right_gripper_m), 4),
        estop_active=bool(estop_active),
    )
