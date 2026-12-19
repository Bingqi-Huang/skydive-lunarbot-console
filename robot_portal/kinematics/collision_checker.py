"""Whole-robot 3D self-collision checker backed by CPU MuJoCo (no GPU/OpenGL needed).

Loads the CAD-exact ``assets/mjcf/lunarbot_full.xml`` model and runs ``mj_kinematics`` +
``mj_collision`` (~0.2 ms/check) so both MockRobotBackend and RealRobotBackend reject any
arm motion that collides with the chassis, torso, lift columns, LiDAR, chest camera/pillar,
wrist cameras, or the opposite arm/gripper.
"""

from __future__ import annotations

import logging
import threading
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterable, Sequence

import numpy as np

from robot_portal.config import REPO_ROOT

logger = logging.getLogger("robot_portal.collision")

DEFAULT_MJCF_PATH = REPO_ROOT / "assets" / "mjcf" / "lunarbot_full.xml"

# Human-readable labels for operator UI warnings
_PART_LABELS: dict[str, str] = {
    "chassis_box_col": "底盘车体",
    "torso_box_col": "机身外壳",
    "nav_tower_col": "前导航支架",
    "lift_tower_col": "升降柱立架",
    "camera_pillar_col": "胸口相机立柱",
    "helios_lidar_col": "激光雷达",
    "orbbec_nav_col": "导航相机",
    "scene_camera_col": "胸口相机",
    "left_carriage_pad_col": "左升降托板",
    "left_carriage_slide_col": "左升降滑块",
    "right_carriage_pad_col": "右升降托板",
    "right_carriage_slide_col": "右升降滑块",
    "left_wrist_camera_col": "左腕相机",
    "right_wrist_camera_col": "右腕相机",
}


def _pretty_geom(geom_name: str, body_name: str) -> str:
    if geom_name in _PART_LABELS:
        return _PART_LABELS[geom_name]
    if body_name.startswith("left_arm_"):
        return "左臂" + body_name.removeprefix("left_arm_")
    if body_name.startswith("right_arm_"):
        return "右臂" + body_name.removeprefix("right_arm_")
    if body_name.startswith("left_gripper"):
        return "左夹爪"
    if body_name.startswith("right_gripper"):
        return "右夹爪"
    if body_name.endswith("_wheel_link") or body_name.endswith("_steering_link"):
        return "底盘轮组"
    return body_name or geom_name


def _build_adjacent_exclusion_pairs() -> set[tuple[str, str]]:
    """Body pairs physically adjacent across short wrist/mount links that never represent real self-collisions."""
    raw_pairs: list[tuple[str, str]] = []
    for side in ("left", "right"):
        ab = f"{side}_arm_base_link"
        l1 = f"{side}_arm_link1"
        l2 = f"{side}_arm_link2"
        l3 = f"{side}_arm_link3"
        l4 = f"{side}_arm_link4"
        l5 = f"{side}_arm_link5"
        l6 = f"{side}_arm_link6"
        fl = f"{side}_arm_flange_link"
        gb = f"{side}_gripper_base_link"
        f1 = f"{side}_gripper_link1"
        f2 = f"{side}_gripper_link2"
        wc = f"{side}_wrist_camera_front_center_link"
        lc = f"{side}_lift_carriage_link"

        # Same-arm adjacent chain & compact wrist housing exclusions
        raw_pairs.extend(
            [
                (lc, ab), (lc, l1), (lc, l2),
                (ab, l1), (ab, l2),
                (l1, l2), (l1, l3),
                (l2, l3),
                (l3, l4),
                (l4, l5), (l4, l6), (l4, fl), (l4, gb), (l4, wc),
                (l5, l6), (l5, fl), (l5, gb), (l5, f1), (l5, f2), (l5, wc),
                (l6, fl), (l6, gb), (l6, f1), (l6, f2), (l6, wc),
                (fl, gb), (fl, f1), (fl, f2), (fl, wc),
                (gb, f1), (gb, f2), (gb, wc),
                (f1, f2), (f1, wc), (f2, wc),
            ]
        )
    # Fixed chassis-to-chassis & wheel-to-steering neighbor pairs
    for c in ("fl", "fr", "rl", "rr"):
        raw_pairs.append(("base_link", f"{c}_steering_link"))
        raw_pairs.append(("base_link", f"{c}_wheel_link"))
        raw_pairs.append((f"{c}_steering_link", f"{c}_wheel_link"))
    raw_pairs.extend(
        [
            ("base_link", "lidar_link"),
            ("base_link", "nav_camera_link"),
            ("base_link", "scene_camera_front_center_link"),
            ("base_link", "left_lift_carriage_link"),
            ("base_link", "right_lift_carriage_link"),
            ("base_link", "left_arm_base_link"),
            ("base_link", "right_arm_base_link"),
            ("left_lift_carriage_link", "right_lift_carriage_link"),
        ]
    )
    return {tuple(sorted(p)) for p in raw_pairs}


_EXCLUDED_BODY_PAIRS = _build_adjacent_exclusion_pairs()


@dataclass
class CollisionCheckResult:
    in_collision: bool = False
    colliding_pairs: list[str] = field(default_factory=list)
    colliding_links: list[str] = field(default_factory=list)
    min_distance_m: float = 1.0
    summary: str = ""


class WholeBodyCollisionChecker:
    """Thread-safe CPU MuJoCo self-collision checker for the full LunarBot assembly."""

    def __init__(
        self,
        mjcf_path: Path | str | None = None,
        safety_margin_m: float = 0.004,
        floor_clearance_m: float = 0.025,
    ) -> None:
        self._mjcf_path = Path(mjcf_path) if mjcf_path else DEFAULT_MJCF_PATH
        self._safety_margin_m = float(safety_margin_m)
        self._floor_clearance_m = float(floor_clearance_m)
        self._lock = threading.Lock()
        self._available = False
        self._mj = None
        self._model = None
        self._data = None
        self._jnt_qpos: dict[str, int] = {}
        self._arm_check_body_ids: list[tuple[int, str]] = []
        self._init_mujoco()

    def _init_mujoco(self) -> None:
        if not self._mjcf_path.exists():
            logger.warning("MJCF not found at %s; whole-body collision checker disabled", self._mjcf_path)
            return
        try:
            from robot_portal.backends.mujoco_env import configure_mujoco_gl

            configure_mujoco_gl()
            import mujoco  # type: ignore

            model = mujoco.MjModel.from_xml_path(str(self._mjcf_path))
            # Broad-phase detection margin so contacts within safety_margin_m are always emitted
            model.geom_margin[:] = max(self._safety_margin_m, 0.006)
            data = mujoco.MjData(model)

            jnt_qpos: dict[str, int] = {}
            for jid in range(model.njnt):
                jname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, jid)
                if jname:
                    jnt_qpos[jname] = int(model.jnt_qposadr[jid])

            arm_body_ids: list[tuple[int, str]] = []
            for side in ("left", "right"):
                for suffix in (
                    "arm_link3",
                    "arm_link4",
                    "arm_link5",
                    "arm_link6",
                    "gripper_base_link",
                    "gripper_link1",
                    "gripper_link2",
                    "ee_link",
                    "wrist_camera_front_center_link",
                ):
                    bname = f"{side}_{suffix}"
                    bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, bname)
                    if bid >= 0:
                        arm_body_ids.append((int(bid), bname))

            self._mj = mujoco
            self._model = model
            self._data = data
            self._jnt_qpos = jnt_qpos
            self._arm_check_body_ids = arm_body_ids
            self._available = True
        except Exception as exc:
            logger.warning("Failed to initialize MuJoCo collision checker: %s", exc)
            self._available = False

    @property
    def available(self) -> bool:
        return self._available

    def check_configuration(
        self,
        left_q: Sequence[float],
        right_q: Sequence[float],
        lift_height_m: float,
        left_gripper_m: float = 0.07,
        right_gripper_m: float = 0.07,
        steering_rad: Sequence[float] | None = None,
    ) -> CollisionCheckResult:
        """Evaluate exact whole-robot 3D self-collision & floor clearance for one joint vector."""
        if not self._available or self._mj is None or self._model is None or self._data is None:
            return CollisionCheckResult()

        mj = self._mj
        m = self._model
        d = self._data

        with self._lock:
            mj.mj_resetData(m, d)
            # Place base_footprint at world origin z = 0
            d.qpos[0:7] = [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]

            lift_clamped = float(max(0.0, min(0.69, lift_height_m)))
            for side, q_arm, grip_w in (
                ("left", left_q, left_gripper_m),
                ("right", right_q, right_gripper_m),
            ):
                d.qpos[self._jnt_qpos[f"{side}_lift_joint"]] = lift_clamped
                for idx in range(6):
                    d.qpos[self._jnt_qpos[f"{side}_arm_joint{idx + 1}"]] = float(q_arm[idx])
                half_w = max(0.0, min(0.05, float(grip_w) * 0.5))
                d.qpos[self._jnt_qpos[f"{side}_gripper_joint1"]] = half_w
                d.qpos[self._jnt_qpos[f"{side}_gripper_joint2"]] = -half_w

            if steering_rad is not None:
                for corner, ang in zip(("fl", "fr", "rl", "rr"), steering_rad):
                    d.qpos[self._jnt_qpos[f"{corner}_steering_joint"]] = float(ang)

            mj.mj_kinematics(m, d)
            mj.mj_collision(m, d)

            colliding_pairs: list[str] = []
            colliding_links: set[str] = set()
            seen_pair_keys: set[tuple[str, str]] = set()
            min_dist = 1.0

            for k in range(d.ncon):
                c = d.contact[k]
                dist = float(c.dist)
                if dist >= self._safety_margin_m:
                    continue
                b1_id = int(m.geom_bodyid[c.geom1])
                b2_id = int(m.geom_bodyid[c.geom2])
                if b1_id == b2_id:
                    continue
                b1 = mj.mj_id2name(m, mj.mjtObj.mjOBJ_BODY, b1_id) or f"body_{b1_id}"
                b2 = mj.mj_id2name(m, mj.mjtObj.mjOBJ_BODY, b2_id) or f"body_{b2_id}"
                body_pair = tuple(sorted((b1, b2)))
                if body_pair in _EXCLUDED_BODY_PAIRS:
                    continue

                g1 = mj.mj_id2name(m, mj.mjtObj.mjOBJ_GEOM, c.geom1) or b1
                g2 = mj.mj_id2name(m, mj.mjtObj.mjOBJ_GEOM, c.geom2) or b2
                min_dist = min(min_dist, dist)

                label1 = _pretty_geom(g1, b1)
                label2 = _pretty_geom(g2, b2)
                key = tuple(sorted((label1, label2)))
                if key not in seen_pair_keys:
                    seen_pair_keys.add(key)
                    colliding_pairs.append(f"{label1} ↔ {label2}")
                colliding_links.add(b1)
                colliding_links.add(b2)

            # Floor clearance guard in base_footprint frame (z = 0 is ground)
            for bid, bname in self._arm_check_body_ids:
                z_val = float(d.xpos[bid][2])
                if z_val < self._floor_clearance_m:
                    min_dist = min(min_dist, z_val - self._floor_clearance_m)
                    label = _pretty_geom(bname, bname)
                    tag = f"{label} ↔ 地面"
                    if tag not in colliding_pairs:
                        colliding_pairs.append(tag)
                    colliding_links.add(bname)

            if colliding_pairs:
                return CollisionCheckResult(
                    in_collision=True,
                    colliding_pairs=colliding_pairs[:6],
                    colliding_links=sorted(colliding_links),
                    min_distance_m=round(min_dist, 4),
                    summary="、".join(colliding_pairs[:3]),
                )
            return CollisionCheckResult(in_collision=False, min_distance_m=round(min_dist, 4))

    def check_motion(
        self,
        side: str,
        q_start: Sequence[float],
        q_end: Sequence[float],
        other_q: Sequence[float],
        lift_height_m: float,
        left_gripper_m: float = 0.07,
        right_gripper_m: float = 0.07,
        steps: int = 5,
        steering_rad: Sequence[float] | None = None,
    ) -> CollisionCheckResult:
        """Swept joint-space collision check along linear interpolation from q_start to q_end."""
        if not self._available:
            return CollisionCheckResult()
        q0 = np.asarray(q_start, dtype=float)
        q1 = np.asarray(q_end, dtype=float)
        n_steps = max(1, int(steps))
        alphas: Iterable[float] = [float(i) / n_steps for i in range(1, n_steps + 1)]
        for a in alphas:
            qa = (1.0 - a) * q0 + a * q1
            if side == "left":
                res = self.check_configuration(qa, other_q, lift_height_m, left_gripper_m, right_gripper_m, steering_rad)
            else:
                res = self.check_configuration(other_q, qa, lift_height_m, left_gripper_m, right_gripper_m, steering_rad)
            if res.in_collision:
                return res
        return CollisionCheckResult(in_collision=False)
