"""CAD-exact whole-robot geometric self-collision guard for Dual PiPER-X + Lift + Ranger base.

Pure NumPy/SciPy implementation (< 0.3 ms per configuration check, zero MuJoCo runtime dependency)
shared identically by ``RealRobotBackend`` and ``MockRobotBackend``.

All static body primitives, dynamic lift carriage pads, and arm mount offsets match
``assets/mjcf/lunarbot_full.xml`` and ``assets/calibration/piperx_site.yaml`` in ``base_link`` frame
(where ``base_link`` is ``+0.327 m`` above ground ``base_footprint``).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Optional, Sequence

import numpy as np

from robot_portal.kinematics.piperx_ik import PiperXKinematics

# CAD-exact robot constants in base_link frame (from assets/mjcf/lunarbot_full.xml)
BASE_LINK_HEIGHT_ABOVE_GROUND_M = 0.327
DEFAULT_GROUND_CLEARANCE_M = 0.03

DEFAULT_MOUNT_LEFT_BASE_LINK = np.array([0.4155, 0.201, 0.111998], dtype=float)
DEFAULT_MOUNT_RIGHT_BASE_LINK = np.array([0.4155, -0.201, 0.111998], dtype=float)

# Static robot body AABBs in base_link: (name, center[3], half_extents[3])
STATIC_BODY_BOXES: tuple[tuple[str, np.ndarray, np.ndarray], ...] = (
    ("chassis_box", np.array([0.0, 0.0, -0.072], dtype=float), np.array([0.36, 0.25, 0.0825], dtype=float)),
    ("torso_box", np.array([-0.162, 0.0, 0.325], dtype=float), np.array([0.2275, 0.25, 0.314], dtype=float)),
    ("nav_tower", np.array([0.298, 0.0, 0.181], dtype=float), np.array([0.0625, 0.075, 0.17], dtype=float)),
    ("lift_tower", np.array([0.025, 0.0, 0.461], dtype=float), np.array([0.0775, 0.16, 0.45], dtype=float)),
    ("camera_pillar", np.array([0.232, 0.0, 0.386], dtype=float), np.array([0.015, 0.0225, 0.3225], dtype=float)),
    ("scene_camera", np.array([0.301, -0.0005, 0.5655], dtype=float), np.array([0.02, 0.05, 0.02], dtype=float)),
)

# Static vertical Z-axis cylinder for Helios LiDAR in base_link
HELIOS_LIDAR_NAME = "helios_lidar"
HELIOS_LIDAR_CENTER = np.array([0.2985, 0.0, 0.4008], dtype=float)
HELIOS_LIDAR_RADIUS = 0.05
HELIOS_LIDAR_HALF_HEIGHT = 0.05

# Dynamic lift carriage pads at q_lift=0 in base_link
LEFT_CARRIAGE_PAD_CENTER_0 = np.array([0.24475, 0.201, 0.107998], dtype=float)
RIGHT_CARRIAGE_PAD_CENTER_0 = np.array([0.24475, -0.201, 0.107998], dtype=float)
CARRIAGE_PAD_HALF = np.array([0.18, 0.05, 0.006], dtype=float)

# Arm capsule names checked against body & opposite arm (order matches vectorized arrays)
_ARM_ACTIVE_CAPSULE_NAMES: tuple[str, ...] = (
    "link2",
    "link3",
    "link4",
    "link5",
    "gripper_base",
    "finger_1",
    "finger_2",
    "wrist_camera",
)

# Same-arm non-adjacent self-collision pairs: (index in _ARM_ACTIVE_CAPSULE_NAMES, target)
# Checked against arm_base (idx -1) or link2 (idx 0)
_SAME_ARM_VS_BASE_INDICES: tuple[int, ...] = (2, 3, 4, 5, 6, 7)  # link4, link5, gripper_base, finger_1, finger_2, wrist_camera
_SAME_ARM_VS_LINK2_INDICES: tuple[int, ...] = (4, 5, 6, 7)       # gripper_base, finger_1, finger_2, wrist_camera

_PART_CN_LABELS: dict[str, str] = {
    "chassis_box": "底盘",
    "torso_box": "机身躯干",
    "nav_tower": "前部导航塔",
    "lift_tower": "中央升降立柱",
    "camera_pillar": "中央相机立柱",
    "scene_camera": "中央场景相机",
    "helios_lidar": "Helios 激光雷达",
    "left_carriage_pad": "左升降托板",
    "right_carriage_pad": "右升降托板",
    "ground": "地面",
    "arm_base": "臂座",
    "link2": "大臂(L2)",
    "link3": "小臂(L3)",
    "link4": "腕俯仰(L4)",
    "link5": "腕偏航(L5)",
    "gripper_base": "夹爪座",
    "finger_1": "左指",
    "finger_2": "右指",
    "wrist_camera": "腕部相机",
}


def _human_part(tag: str) -> str:
    if "." in tag:
        side, part = tag.split(".", 1)
        side_cn = "左臂" if side == "left" else ("右臂" if side == "right" else side)
        return f"{side_cn}{_PART_CN_LABELS.get(part, part)}"
    return _PART_CN_LABELS.get(tag, tag)


def _segment_aabb_distance_exact(p0: np.ndarray, p1: np.ndarray, bmin: np.ndarray, bmax: np.ndarray) -> float:
    """Exact minimum Euclidean distance between 3D line segment [p0, p1] and AABB [bmin, bmax]."""
    p0x, p0y, p0z = float(p0[0]), float(p0[1]), float(p0[2])
    dx, dy, dz = float(p1[0]) - p0x, float(p1[1]) - p0y, float(p1[2]) - p0z
    bx0, by0, bz0 = float(bmin[0]), float(bmin[1]), float(bmin[2])
    bx1, by1, bz1 = float(bmax[0]), float(bmax[1]), float(bmax[2])

    ts = [0.0, 1.0]
    if abs(dx) > 1e-12:
        t = (bx0 - p0x) / dx
        if 0.0 < t < 1.0:
            ts.append(t)
        t = (bx1 - p0x) / dx
        if 0.0 < t < 1.0:
            ts.append(t)
    if abs(dy) > 1e-12:
        t = (by0 - p0y) / dy
        if 0.0 < t < 1.0:
            ts.append(t)
        t = (by1 - p0y) / dy
        if 0.0 < t < 1.0:
            ts.append(t)
    if abs(dz) > 1e-12:
        t = (bz0 - p0z) / dz
        if 0.0 < t < 1.0:
            ts.append(t)
        t = (bz1 - p0z) / dz
        if 0.0 < t < 1.0:
            ts.append(t)
    ts.sort()

    best_sq = float("inf")
    for idx in range(len(ts) - 1):
        t0 = ts[idx]
        t1 = ts[idx + 1]
        if t1 - t0 < 1e-12:
            continue
        tm = 0.5 * (t0 + t1)
        mx, my, mz = p0x + tm * dx, p0y + tm * dy, p0z + tm * dz
        a_coef = 0.0
        b_coef = 0.0
        if mx < bx0:
            a_coef += dx * dx
            b_coef += 2.0 * (p0x - bx0) * dx
        elif mx > bx1:
            a_coef += dx * dx
            b_coef += 2.0 * (p0x - bx1) * dx
        if my < by0:
            a_coef += dy * dy
            b_coef += 2.0 * (p0y - by0) * dy
        elif my > by1:
            a_coef += dy * dy
            b_coef += 2.0 * (p0y - by1) * dy
        if mz < bz0:
            a_coef += dz * dz
            b_coef += 2.0 * (p0z - bz0) * dz
        elif mz > bz1:
            a_coef += dz * dz
            b_coef += 2.0 * (p0z - bz1) * dz

        t_star = max(t0, min(t1, -b_coef / (2.0 * a_coef))) if a_coef > 1e-12 else t0
        for tc in (t0, t_star, t1):
            px = p0x + tc * dx
            py = p0y + tc * dy
            pz = p0z + tc * dz
            ex = bx0 - px if px < bx0 else (px - bx1 if px > bx1 else 0.0)
            ey = by0 - py if py < by0 else (py - by1 if py > by1 else 0.0)
            ez = bz0 - pz if pz < bz0 else (pz - bz1 if pz > bz1 else 0.0)
            sq = ex * ex + ey * ey + ez * ez
            if sq < best_sq:
                best_sq = sq
                if best_sq <= 1e-14:
                    return 0.0
    return math.sqrt(max(0.0, best_sq))


def _segment_zcylinder_distance(
    p0: np.ndarray,
    p1: np.ndarray,
    center: np.ndarray,
    radius: float,
    half_height: float,
) -> float:
    """Minimum Euclidean distance between 3D segment [p0, p1] and vertical Z-axis cylinder."""
    d = p1 - p0
    cx, cy, cz = float(center[0]), float(center[1]), float(center[2])

    def dist_sq(t: float) -> float:
        x = float(p0[0] + t * d[0]) - cx
        y = float(p0[1] + t * d[1]) - cy
        z = float(p0[2] + t * d[2]) - cz
        dr = max(0.0, math.hypot(x, y) - radius)
        dz = max(0.0, abs(z) - half_height)
        return dr * dr + dz * dz

    a, b = 0.0, 1.0
    invphi = 0.6180339887498949
    c = b - invphi * (b - a)
    e = a + invphi * (b - a)
    fc, fe = dist_sq(c), dist_sq(e)
    for _ in range(20):
        if fc < fe:
            b, e, fe = e, c, fc
            c = b - invphi * (b - a)
            fc = dist_sq(c)
        else:
            a, c, fc = c, e, fe
            e = a + invphi * (b - a)
            fe = dist_sq(e)
    return math.sqrt(min(dist_sq(0.0), dist_sq(1.0), dist_sq(0.5 * (a + b))))


def _batch_segment_segment_distance(
    p0: np.ndarray,
    p1: np.ndarray,
    q0: np.ndarray,
    q1: np.ndarray,
) -> np.ndarray:
    """Vectorized exact segment-to-segment distance matrix ``(N, M)``."""
    u = p1[:, None, :] - p0[:, None, :]
    v = q1[None, :, :] - q0[None, :, :]
    w = p0[:, None, :] - q0[None, :, :]

    a = np.sum(u * u, axis=-1)
    b = np.sum(u * v, axis=-1)
    c = np.sum(v * v, axis=-1)
    d = np.sum(u * w, axis=-1)
    e = np.sum(v * w, axis=-1)
    denom = a * c - b * b
    eps = 1e-12

    s_den = np.where(denom < eps, 1.0, denom)
    t_den = np.where(denom < eps, c, denom)
    s_num = np.where(denom < eps, 0.0, b * e - c * d)
    t_num = np.where(denom < eps, e, a * e - b * d)

    mask_s0 = (denom >= eps) & (s_num < 0.0)
    s_num = np.where(mask_s0, 0.0, s_num)
    t_num = np.where(mask_s0, e, t_num)
    t_den = np.where(mask_s0, c, t_den)

    mask_s1 = (denom >= eps) & (s_num > s_den)
    s_num = np.where(mask_s1, s_den, s_num)
    t_num = np.where(mask_s1, e + b, t_num)
    t_den = np.where(mask_s1, c, t_den)

    mask_t0 = t_num < 0.0
    t_num = np.where(mask_t0, 0.0, t_num)
    s_num = np.where(
        mask_t0 & (-d < 0.0),
        0.0,
        np.where(mask_t0 & (-d > a), s_den, np.where(mask_t0, -d, s_num)),
    )
    s_den = np.where(mask_t0 & (-d >= 0.0) & (-d <= a), a, s_den)

    mask_t1 = t_num > t_den
    t_num = np.where(mask_t1, t_den, t_num)
    ndb = -d + b
    s_num = np.where(
        mask_t1 & (ndb < 0.0),
        0.0,
        np.where(mask_t1 & (ndb > a), s_den, np.where(mask_t1, ndb, s_num)),
    )
    s_den = np.where(mask_t1 & (ndb >= 0.0) & (ndb <= a), a, s_den)

    sc = np.where(np.abs(s_num) < eps, 0.0, s_num / np.where(np.abs(s_den) < eps, 1.0, s_den))
    tc = np.where(np.abs(t_num) < eps, 0.0, t_num / np.where(np.abs(t_den) < eps, 1.0, t_den))
    diff = w + sc[..., None] * u - tc[..., None] * v
    return np.linalg.norm(diff, axis=-1)


@dataclass
class CollisionCheckResult:
    colliding: bool
    min_clearance_m: float
    worst_pair: tuple[str, str] = ("", "")
    dual_arm_tcp_gap_m: float = 0.0
    dual_arm_link_clearance_m: float = 0.0
    reason: str = ""
    failed_waypoint_idx: Optional[int] = None
    violations: list[str] = field(default_factory=list)


class WholeRobotCollisionChecker:
    """Fast CAD-exact self-collision & dual-arm clearance checker in ``base_link`` frame."""

    def __init__(
        self,
        config: dict[str, Any],
        kin: Optional[PiperXKinematics] = None,
    ) -> None:
        self.kin = kin or PiperXKinematics.from_config(config)
        arms_cfg = config.get("arms", {})
        safety_cfg = config.get("safety", {})

        self.mount_left = np.asarray(
            arms_cfg.get("mount_left_in_base_link", DEFAULT_MOUNT_LEFT_BASE_LINK),
            dtype=float,
        )
        self.mount_right = np.asarray(
            arms_cfg.get("mount_right_in_base_link", DEFAULT_MOUNT_RIGHT_BASE_LINK),
            dtype=float,
        )
        self.base_link_height_m = float(
            arms_cfg.get("base_link_height_m", BASE_LINK_HEIGHT_ABOVE_GROUND_M)
        )
        self.ground_clearance_m = float(
            safety_cfg.get("ground_clearance_m", DEFAULT_GROUND_CLEARANCE_M)
        )
        # Minimum surface-to-surface margin between left arm links and right arm links
        self.dual_arm_min_gap_m = float(safety_cfg.get("dual_arm_min_gap_m", 0.06))
        # Extra safety cushion for arm-vs-robot-body and same-arm self-collision
        self.body_margin_m = float(safety_cfg.get("body_collision_margin_m", 0.006))
        self.self_margin_m = float(safety_cfg.get("self_collision_margin_m", 0.008))

        self._static_names = [b[0] for b in STATIC_BODY_BOXES]
        self._static_bmin = np.array([b[1] - b[2] for b in STATIC_BODY_BOXES], dtype=float)
        self._static_bmax = np.array([b[1] + b[2] for b in STATIC_BODY_BOXES], dtype=float)

    def _arm_mount_pos(self, side: str, lift_m: float) -> np.ndarray:
        base = self.mount_left if side == "left" else self.mount_right
        return np.array([base[0], base[1], base[2] + float(lift_m)], dtype=float)

    def _build_arm_capsules(
        self,
        q: Sequence[float] | np.ndarray,
        mount: np.ndarray,
        gripper_width_m: float,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, tuple[np.ndarray, np.ndarray, float], np.ndarray]:
        """Return ``(P0[8,3], P1[8,3], R[8], base_capsule, tcp_base_link[3])`` in ``base_link``."""
        tr = self.kin.link_transforms(q)

        def tf(frame: str, local_xyz: Sequence[float]) -> np.ndarray:
            T = tr[frame]
            return mount + T[:3, 3] + T[:3, :3] @ np.asarray(local_xyz, dtype=float)

        hw = 0.5 * max(0.0, min(0.10, float(gripper_width_m)))
        fy = hw + 0.010

        p0 = np.empty((8, 3), dtype=float)
        p1 = np.empty((8, 3), dtype=float)
        rad = np.array([0.036, 0.035, 0.030, 0.028, 0.032, 0.015, 0.015, 0.018], dtype=float)

        # 0: link2 (upper arm)
        p0[0] = tf("link2", (0.02, 0.0, 0.0))
        p1[0] = tf("link2", (0.285, 0.0, 0.0))
        # 1: link3 (forearm)
        p0[1] = tf("link3", (0.0, 0.0, 0.0))
        p1[1] = tf("link3", (0.2736, 0.0, 0.0))
        # 2: link4 (wrist pitch; CAD bounds x∈[-0.024,0.108], y∈[-0.081,0.030], z∈[-0.035,0.031])
        p0[2] = tf("link4", (0.0, 0.0, 0.0))
        p1[2] = tf("link4", (0.07466, -0.025, 0.0))
        # 3: link5 (wrist yaw; CAD bounds x∈[-0.029,0.029], y∈[-0.034,0.029], z∈[-0.036,0.029])
        p0[3] = tf("link5", (0.0, -0.008, 0.0))
        p1[3] = tf("link5", (0.0, 0.008, 0.0))
        # 4: gripper_base (wide housing crossbar along Y)
        p0[4] = tf("gripper_base", (0.0, -0.055, 0.032))
        p1[4] = tf("gripper_base", (0.0, 0.055, 0.032))
        # 5, 6: parallel gripper fingers (slide along ±Y in gripper_base)
        p0[5] = tf("gripper_base", (0.0, -fy, 0.068))
        p1[5] = tf("gripper_base", (0.0, -fy, 0.135))
        p0[6] = tf("gripper_base", (0.0, fy, 0.068))
        p1[6] = tf("gripper_base", (0.0, fy, 0.135))
        # 7: wrist D435i camera bar
        p0[7] = tf("wrist_camera", (-0.012525, -0.032, 0.0))
        p1[7] = tf("wrist_camera", (-0.012525, 0.032, 0.0))

        # base_link + J1/J2 turret spans z∈[0.000, 0.123], flange/housing radius ~0.042 m
        # Verified: fold_real retains +1.5 cm clearance while curled wrist (J4>=0.90) is blocked before contact
        base_cap = (
            mount + np.array([0.0, 0.0, 0.020], dtype=float),
            mount + np.array([0.0, 0.0, 0.085], dtype=float),
            0.042,
        )
        tcp_base = mount + tr["ee_tcp"][:3, 3]
        return p0, p1, rad, base_cap, tcp_base

    def compute_dual_arm_tcp_gap(
        self,
        q_left: Sequence[float] | np.ndarray,
        q_right: Sequence[float] | np.ndarray,
        lift_left_m: float = 0.0,
        lift_right_m: float = 0.0,
    ) -> float:
        """True 3D Euclidean distance between left and right fingertip TCPs in ``base_link`` frame."""
        p_l, _ = self.kin.fk(q_left)
        p_r, _ = self.kin.fk(q_right)
        p_l_base = self._arm_mount_pos("left", lift_left_m) + p_l
        p_r_base = self._arm_mount_pos("right", lift_right_m) + p_r
        return float(np.linalg.norm(p_l_base - p_r_base))

    def _check_arm_vs_boxes_and_env(
        self,
        side: str,
        p0: np.ndarray,
        p1: np.ndarray,
        rad: np.ndarray,
        all_bmin: np.ndarray,
        all_bmax: np.ndarray,
        all_names: list[str],
        own_carriage_idx: int,
    ) -> tuple[float, tuple[str, str], list[str]]:
        """Check 8 arm capsules against static boxes, both lift carriages, Helios LiDAR, and ground."""
        mid = 0.5 * (p0 + p1)
        half_len = 0.5 * np.linalg.norm(p1 - p0, axis=1)
        clamped = np.minimum(np.maximum(mid[:, None, :], all_bmin[None, :, :]), all_bmax[None, :, :])
        mid_dist = np.linalg.norm(mid[:, None, :] - clamped, axis=-1)
        # Exact guaranteed lower & upper bounds via triangle inequality
        lb = mid_dist - half_len[:, None] - rad[:, None]
        ub = mid_dist + half_len[:, None] - rad[:, None]
        # Mask out link2 vs own carriage before taking global upper bound
        ub[0, own_carriage_idx] = float("inf")
        cull_bound = max(self.body_margin_m + 0.02, float(np.min(ub)))

        min_cl = float("inf")
        worst_pair = ("", "")
        violations: list[str] = []

        n_caps, n_boxes = lb.shape
        for i in range(n_caps):
            cap_tag = f"{side}.{_ARM_ACTIVE_CAPSULE_NAMES[i]}"
            for j in range(n_boxes):
                # Own carriage is excluded for link2 (mounted directly above carriage)
                if j == own_carriage_idx and i == 0:
                    continue
                if float(lb[i, j]) > cull_bound:
                    continue
                d_exact = _segment_aabb_distance_exact(p0[i], p1[i], all_bmin[j], all_bmax[j]) - float(rad[i])
                if d_exact < min_cl:
                    min_cl = d_exact
                    worst_pair = (cap_tag, all_names[j])
                    cull_bound = max(self.body_margin_m + 0.02, min_cl)
                if d_exact < self.body_margin_m:
                    violations.append(
                        f"{_human_part(cap_tag)}与{_human_part(all_names[j])}间距过近({d_exact * 100:.1f}cm)"
                    )

            # Helios LiDAR vertical cylinder (with sphere lower-bound cull)
            dx_l = float(mid[i, 0] - HELIOS_LIDAR_CENTER[0])
            dy_l = float(mid[i, 1] - HELIOS_LIDAR_CENTER[1])
            dz_l = float(mid[i, 2] - HELIOS_LIDAR_CENTER[2])
            dr_l = max(0.0, math.hypot(dx_l, dy_l) - HELIOS_LIDAR_RADIUS)
            dh_l = max(0.0, abs(dz_l) - HELIOS_LIDAR_HALF_HEIGHT)
            lb_lidar = math.hypot(dr_l, dh_l) - float(half_len[i]) - float(rad[i])
            if lb_lidar <= cull_bound:
                d_lidar = (
                    _segment_zcylinder_distance(
                        p0[i], p1[i], HELIOS_LIDAR_CENTER, HELIOS_LIDAR_RADIUS, HELIOS_LIDAR_HALF_HEIGHT
                    )
                    - float(rad[i])
                )
                if d_lidar < min_cl:
                    min_cl = d_lidar
                    worst_pair = (cap_tag, HELIOS_LIDAR_NAME)
                    cull_bound = max(self.body_margin_m + 0.02, min_cl)
                if d_lidar < self.body_margin_m:
                    violations.append(
                        f"{_human_part(cap_tag)}与{_human_part(HELIOS_LIDAR_NAME)}间距过近({d_lidar * 100:.1f}cm)"
                    )

            # Ground clearance: z_base_footprint = z_base_link + base_link_height_m >= ground_clearance_m
            min_z_base_footprint = min(float(p0[i, 2]), float(p1[i, 2])) - float(rad[i]) + self.base_link_height_m
            d_ground = min_z_base_footprint - self.ground_clearance_m
            if d_ground < min_cl:
                min_cl = d_ground
                worst_pair = (cap_tag, "ground")
            if d_ground < 0.0:
                violations.append(
                    f"{_human_part(cap_tag)}距地面过低({min_z_base_footprint * 100:.1f}cm < {self.ground_clearance_m * 100:.1f}cm)"
                )

        return min_cl, worst_pair, violations

    def _check_same_arm_self(
        self,
        side: str,
        p0: np.ndarray,
        p1: np.ndarray,
        rad: np.ndarray,
        base_cap: tuple[np.ndarray, np.ndarray, float],
    ) -> tuple[float, tuple[str, str], list[str]]:
        """Check same-arm non-adjacent self-collision (gripper/wrist camera/L4/L5 vs arm_base and link2)."""
        min_cl = float("inf")
        worst_pair = ("", "")
        violations: list[str] = []

        # Active capsules vs arm_base_link1
        idx_b = list(_SAME_ARM_VS_BASE_INDICES)
        b0 = base_cap[0][None, :]
        b1 = base_cap[1][None, :]
        d_vs_base = _batch_segment_segment_distance(p0[idx_b], p1[idx_b], b0, b1)[:, 0] - (rad[idx_b] + base_cap[2])
        for k, ci in enumerate(idx_b):
            cl = float(d_vs_base[k])
            pair = (f"{side}.{_ARM_ACTIVE_CAPSULE_NAMES[ci]}", f"{side}.arm_base")
            if cl < min_cl:
                min_cl = cl
                worst_pair = pair
            if cl < self.self_margin_m:
                violations.append(f"{_human_part(pair[0])}与{_human_part(pair[1])}自碰风险({cl * 100:.1f}cm)")

        # Gripper / wrist camera vs link2
        idx_l2 = list(_SAME_ARM_VS_LINK2_INDICES)
        d_vs_l2 = (
            _batch_segment_segment_distance(p0[idx_l2], p1[idx_l2], p0[0:1], p1[0:1])[:, 0]
            - (rad[idx_l2] + float(rad[0]))
        )
        for k, ci in enumerate(idx_l2):
            cl = float(d_vs_l2[k])
            pair = (f"{side}.{_ARM_ACTIVE_CAPSULE_NAMES[ci]}", f"{side}.link2")
            if cl < min_cl:
                min_cl = cl
                worst_pair = pair
            if cl < self.self_margin_m:
                violations.append(f"{_human_part(pair[0])}与{_human_part(pair[1])}自碰风险({cl * 100:.1f}cm)")

        return min_cl, worst_pair, violations

    def check_configuration(
        self,
        q_left: Sequence[float] | np.ndarray,
        q_right: Sequence[float] | np.ndarray,
        lift_left_m: float = 0.0,
        lift_right_m: float = 0.0,
        gripper_left_m: float = 0.05,
        gripper_right_m: float = 0.05,
        active_side: Optional[str] = None,
    ) -> CollisionCheckResult:
        """Check whole-robot self-collision and dual-arm separation at a single dual-arm configuration."""
        ml = self._arm_mount_pos("left", lift_left_m)
        mr = self._arm_mount_pos("right", lift_right_m)
        lp0, lp1, lrad, lbase, ltcp = self._build_arm_capsules(q_left, ml, gripper_left_m)
        rp0, rp1, rrad, rbase, rtcp = self._build_arm_capsules(q_right, mr, gripper_right_m)
        tcp_gap = float(np.linalg.norm(ltcp - rtcp))

        # Assemble 6 static boxes + 2 dynamic carriage pads
        left_pad_c = LEFT_CARRIAGE_PAD_CENTER_0 + np.array([0.0, 0.0, float(lift_left_m)], dtype=float)
        right_pad_c = RIGHT_CARRIAGE_PAD_CENTER_0 + np.array([0.0, 0.0, float(lift_right_m)], dtype=float)
        all_names = self._static_names + ["left_carriage_pad", "right_carriage_pad"]
        all_bmin = np.vstack([self._static_bmin, left_pad_c - CARRIAGE_PAD_HALF, right_pad_c - CARRIAGE_PAD_HALF])
        all_bmax = np.vstack([self._static_bmax, left_pad_c + CARRIAGE_PAD_HALF, right_pad_c + CARRIAGE_PAD_HALF])
        left_pad_idx = len(self._static_names)
        right_pad_idx = left_pad_idx + 1

        min_cl = float("inf")
        worst_pair = ("", "")
        violations: list[str] = []

        sides_to_check = ("left", "right") if active_side not in ("left", "right") else (active_side,)
        for side in sides_to_check:
            p0, p1, rad, bcap, own_idx = (
                (lp0, lp1, lrad, lbase, left_pad_idx)
                if side == "left"
                else (rp0, rp1, rrad, rbase, right_pad_idx)
            )
            cl_env, pair_env, viol_env = self._check_arm_vs_boxes_and_env(
                side, p0, p1, rad, all_bmin, all_bmax, all_names, own_idx
            )
            if cl_env < min_cl:
                min_cl, worst_pair = cl_env, pair_env
            violations.extend(viol_env)

            cl_self, pair_self, viol_self = self._check_same_arm_self(side, p0, p1, rad, bcap)
            if cl_self < min_cl:
                min_cl, worst_pair = cl_self, pair_self
            violations.extend(viol_self)

        # Left arm (links 2..6, gripper, wrist camera) vs Right arm (links 2..6, gripper, wrist camera)
        dist_lr = _batch_segment_segment_distance(lp0, lp1, rp0, rp1) - (lrad[:, None] + rrad[None, :])
        flat_min = int(np.argmin(dist_lr))
        li, ri = divmod(flat_min, dist_lr.shape[1])
        lr_min_cl = float(dist_lr[li, ri])
        lr_pair = (f"left.{_ARM_ACTIVE_CAPSULE_NAMES[li]}", f"right.{_ARM_ACTIVE_CAPSULE_NAMES[ri]}")
        # Compare dual-arm margin breach in normalized violation space, while keeping true min physical clearance
        if lr_min_cl < min_cl:
            min_cl = lr_min_cl
            worst_pair = lr_pair
        if lr_min_cl < self.dual_arm_min_gap_m:
            # Prefer reporting the offending dual-arm pair if it caused collision
            if not violations:
                worst_pair = lr_pair
            violations.append(
                f"{_human_part(lr_pair[0])}与{_human_part(lr_pair[1])}间距过近"
                f"({lr_min_cl * 100:.1f}cm < {self.dual_arm_min_gap_m * 100:.1f}cm)"
            )

        colliding = len(violations) > 0
        reason = "；".join(dict.fromkeys(violations[:3])) if colliding else ""
        return CollisionCheckResult(
            colliding=colliding,
            min_clearance_m=round(min_cl, 4),
            worst_pair=worst_pair,
            dual_arm_tcp_gap_m=round(tcp_gap, 4),
            dual_arm_link_clearance_m=round(lr_min_cl, 4),
            reason=reason,
            violations=violations,
        )

    def check_trajectory(
        self,
        side: str,
        q_traj: Sequence[Sequence[float] | np.ndarray],
        q_other: Sequence[float] | np.ndarray,
        lift_left_m: float = 0.0,
        lift_right_m: float = 0.0,
        gripper_left_m: float = 0.05,
        gripper_right_m: float = 0.05,
        q_start: Sequence[float] | np.ndarray | None = None,
    ) -> CollisionCheckResult:
        """Validate every waypoint of a single-arm trajectory before accepting execution.

        Escape-safe: if the starting pose ``q_start`` is already slightly inside a soft
        clearance margin (e.g. physical fold encoder sag), allows escaping trajectories
        whose clearance never worsens and whose final target clears the violation.
        """
        start_res: Optional[CollisionCheckResult] = None
        if q_start is not None:
            ql0, qr0 = (q_start, q_other) if side == "left" else (q_other, q_start)
            start_res = self.check_configuration(
                ql0,
                qr0,
                lift_left_m=lift_left_m,
                lift_right_m=lift_right_m,
                gripper_left_m=gripper_left_m,
                gripper_right_m=gripper_right_m,
                active_side=side,
            )
        escape_floor = min(-0.005, self.body_margin_m - 0.015)
        escaping = bool(start_res is not None and start_res.colliding and start_res.min_clearance_m > escape_floor)
        prev_cl = start_res.min_clearance_m if start_res is not None else float("inf")

        worst_res: Optional[CollisionCheckResult] = None
        n_pts = len(q_traj)
        for idx, q_wp in enumerate(q_traj):
            ql, qr = (q_wp, q_other) if side == "left" else (q_other, q_wp)
            res = self.check_configuration(
                ql,
                qr,
                lift_left_m=lift_left_m,
                lift_right_m=lift_right_m,
                gripper_left_m=gripper_left_m,
                gripper_right_m=gripper_right_m,
                active_side=side,
            )
            if res.colliding:
                is_last = idx == n_pts - 1
                improving_escape = (
                    escaping
                    and res.min_clearance_m >= prev_cl - 1e-3
                    and res.min_clearance_m >= (start_res.min_clearance_m - 1e-3 if start_res is not None else 0.0)
                    and (not is_last or res.min_clearance_m >= (start_res.min_clearance_m + 0.005 if start_res is not None else 0.0))
                )
                if not improving_escape:
                    res.failed_waypoint_idx = idx
                    return res
            else:
                escaping = False
            prev_cl = res.min_clearance_m
            if worst_res is None or res.min_clearance_m < worst_res.min_clearance_m:
                worst_res = res
        if worst_res is not None and worst_res.colliding:
            # All waypoints escaped cleanly (improving clearance); report non-colliding result
            return CollisionCheckResult(
                colliding=False,
                min_clearance_m=worst_res.min_clearance_m,
                worst_pair=worst_res.worst_pair,
                dual_arm_tcp_gap_m=worst_res.dual_arm_tcp_gap_m,
                dual_arm_link_clearance_m=worst_res.dual_arm_link_clearance_m,
            )
        return worst_res or CollisionCheckResult(colliding=False, min_clearance_m=1.0)

    def check_dual_trajectory(
        self,
        q_traj_left: Sequence[Sequence[float] | np.ndarray],
        q_traj_right: Sequence[Sequence[float] | np.ndarray],
        lift_left_m: float = 0.0,
        lift_right_m: float = 0.0,
        gripper_left_m: float = 0.05,
        gripper_right_m: float = 0.05,
        q_start_left: Sequence[float] | np.ndarray | None = None,
        q_start_right: Sequence[float] | np.ndarray | None = None,
    ) -> CollisionCheckResult:
        """Validate synchronized dual-arm trajectories step by step (escape-safe from soft margins)."""
        n = max(len(q_traj_left), len(q_traj_right))
        if n == 0:
            return CollisionCheckResult(colliding=False, min_clearance_m=1.0)
        start_res: Optional[CollisionCheckResult] = None
        if q_start_left is not None and q_start_right is not None:
            start_res = self.check_configuration(
                q_start_left,
                q_start_right,
                lift_left_m=lift_left_m,
                lift_right_m=lift_right_m,
                gripper_left_m=gripper_left_m,
                gripper_right_m=gripper_right_m,
                active_side=None,
            )
        escape_floor = min(-0.005, self.body_margin_m - 0.015)
        escaping = bool(start_res is not None and start_res.colliding and start_res.min_clearance_m > escape_floor)
        prev_cl = start_res.min_clearance_m if start_res is not None else float("inf")

        worst_res: Optional[CollisionCheckResult] = None
        for idx in range(n):
            ql = q_traj_left[min(idx, len(q_traj_left) - 1)]
            qr = q_traj_right[min(idx, len(q_traj_right) - 1)]
            res = self.check_configuration(
                ql,
                qr,
                lift_left_m=lift_left_m,
                lift_right_m=lift_right_m,
                gripper_left_m=gripper_left_m,
                gripper_right_m=gripper_right_m,
                active_side=None,
            )
            if res.colliding:
                is_last = idx == n - 1
                improving_escape = (
                    escaping
                    and res.min_clearance_m >= prev_cl - 1e-3
                    and res.min_clearance_m >= (start_res.min_clearance_m - 1e-3 if start_res is not None else 0.0)
                    and (not is_last or res.min_clearance_m >= (start_res.min_clearance_m + 0.005 if start_res is not None else 0.0))
                )
                if not improving_escape:
                    res.failed_waypoint_idx = idx
                    return res
            else:
                escaping = False
            prev_cl = res.min_clearance_m
            if worst_res is None or res.min_clearance_m < worst_res.min_clearance_m:
                worst_res = res
        if worst_res is not None and worst_res.colliding:
            return CollisionCheckResult(
                colliding=False,
                min_clearance_m=worst_res.min_clearance_m,
                worst_pair=worst_res.worst_pair,
                dual_arm_tcp_gap_m=worst_res.dual_arm_tcp_gap_m,
                dual_arm_link_clearance_m=worst_res.dual_arm_link_clearance_m,
            )
        return worst_res or CollisionCheckResult(colliding=False, min_clearance_m=1.0)

    def check_lift_trajectory(
        self,
        q_left: Sequence[float] | np.ndarray,
        q_right: Sequence[float] | np.ndarray,
        lift_left_start: float,
        lift_left_end: float,
        lift_right_start: float,
        lift_right_end: float,
        gripper_left_m: float = 0.05,
        gripper_right_m: float = 0.05,
        step_m: float = 0.02,
    ) -> CollisionCheckResult:
        """Validate whole-robot clearance along the entire dual-column lift travel path.

        Also checks the intermediate cross-combinations when columns move asynchronously
        (e.g. one column finishes before the other) to guard against transient arm crossings.
        Never deadlocks on a pre-existing static soft-margin warning (e.g. a folded arm resting
        near its own vertical mast) unless the lift sweep physically penetrates, worsens
        clearance, or creates a new collision pair.
        """
        dl = abs(float(lift_left_end) - float(lift_left_start))
        dr = abs(float(lift_right_end) - float(lift_right_start))
        max_disp = max(dl, dr)
        n_steps = max(2, int(math.ceil(max_disp / max(0.005, float(step_m)))) + 1)

        samples: list[tuple[float, float]] = []
        for idx in range(n_steps):
            alpha = idx / (n_steps - 1)
            ll = float(lift_left_start) + alpha * (float(lift_left_end) - float(lift_left_start))
            lr = float(lift_right_start) + alpha * (float(lift_right_end) - float(lift_right_start))
            samples.append((ll, lr))
        # Guard against asynchronous column completion speeds when both columns move
        if dl > 1e-4 and dr > 1e-4:
            samples.append((float(lift_left_end), float(lift_right_start)))
            samples.append((float(lift_left_start), float(lift_right_end)))

        start_res = self.check_configuration(
            q_left,
            q_right,
            lift_left_m=samples[0][0],
            lift_right_m=samples[0][1],
            gripper_left_m=gripper_left_m,
            gripper_right_m=gripper_right_m,
            active_side=None,
        )
        start_soft_margin = bool(start_res.colliding and start_res.min_clearance_m >= 0.0)
        start_pair_keys = {v.split("(", 1)[0] for v in start_res.violations}

        worst_res: Optional[CollisionCheckResult] = None
        for idx, (ll, lr) in enumerate(samples):
            res = (
                start_res
                if idx == 0
                else self.check_configuration(
                    q_left,
                    q_right,
                    lift_left_m=ll,
                    lift_right_m=lr,
                    gripper_left_m=gripper_left_m,
                    gripper_right_m=gripper_right_m,
                    active_side=None,
                )
            )
            if res.colliding:
                if start_soft_margin:
                    cur_pair_keys = {v.split("(", 1)[0] for v in res.violations}
                    new_pairs = cur_pair_keys - start_pair_keys
                    worsened = res.min_clearance_m < start_res.min_clearance_m - 1e-3
                    penetrating = res.min_clearance_m < 0.0
                    if new_pairs or worsened or penetrating:
                        res.failed_waypoint_idx = idx
                        return res
                else:
                    res.failed_waypoint_idx = idx
                    return res
            if worst_res is None or res.min_clearance_m < worst_res.min_clearance_m:
                worst_res = res
        if worst_res is not None and worst_res.colliding:
            # Pre-existing unchanged soft-margin warning only; lift path itself is safe
            return CollisionCheckResult(
                colliding=False,
                min_clearance_m=worst_res.min_clearance_m,
                worst_pair=worst_res.worst_pair,
                dual_arm_tcp_gap_m=worst_res.dual_arm_tcp_gap_m,
                dual_arm_link_clearance_m=worst_res.dual_arm_link_clearance_m,
            )
        return worst_res or CollisionCheckResult(colliding=False, min_clearance_m=1.0)
