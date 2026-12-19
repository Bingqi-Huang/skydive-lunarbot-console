"""6-DoF MDH forward kinematics & bounded-orientation damped-least-squares IK for PiperX.

Design notes (adapted from Show-Harness's hardware findings on AgileX arms):
- Firmware MOVE P plans an independent point-to-point profile per command, making streamed
  Cartesian increments jerky. Streaming smooth joint targets (MOVE J) via local DLS IK avoids
  stutter and respects joint limits continuously.
- Strict 6-DoF pose holding saturates wrist pitch (J5) rapidly when lifting. ``ik_bounded``
  attempts exact 6-DoF solve first, and if unreachable falls back to a position-exact solve
  with orientation deviation clamped to ``ori_flex_rad``.

NOTE: Default MDH parameters and joint limits below match the official AgileX
Piper-X manual (V1.1.0), ``pyAgxArm`` (``ROBOT_MDH_PRESET["piper_x"]``), and
``agx_arm_urdf/piper_x/urdf/piper_x_description.urdf`` (verified FK agreement
within 0.26 mm; J6 conservatively clamped to ±165° per manual vs ±170° in URDF/SDK).
Unlike standard Piper (Yaw-Pitch-Pitch-Roll-Pitch-Roll), Piper-X uses a
Yaw(J1)-Pitch(J2)-Pitch(J3)-Pitch(J4)-Yaw(J5)-Roll(J6) kinematic chain.
Override via ``arms.mdh`` / ``arms.joint_limits`` in config if recalibrated.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Optional

import numpy as np
from scipy.spatial.transform import Rotation as R

DOF = 6

# Official Piper-X Modified DH parameters (meters / radians, Craig convention).
# FK matches agx_arm_urdf/piper_x/urdf/piper_x_description.urdf to 0.26 mm.
PIPERX_MDH = {
    "a": np.array([0.0, 0.0, 0.28503, 0.27364, 0.07466, 0.0], dtype=float),
    "alpha": np.array([0.0, math.pi / 2, 0.0, 0.0, -math.pi / 2, math.pi / 2], dtype=float),
    "theta_offset": np.array(
        [
            math.pi,
            math.radians(7.78),
            math.radians(162.61),
            math.radians(4.62),
            math.pi / 2,
            0.0,
        ],
        dtype=float,
    ),
    "d": np.array([0.123, 0.0, 0.0, 0.0, 0.0, 0.03526], dtype=float),
}

# Official Piper-X joint limits (rad): J1-J5 per pyAgxArm/URDF, J6 conservative ±165° per manual.
# Verify actual firmware limits on hardware via CAN 0x472/0x473 or get_joint_angle_vel_limits().
PIPERX_JOINT_LIMITS = np.array(
    [
        [-2.617994, 2.617994],  # J1: ±150°
        [0.0, 3.141593],        # J2: 0° ~ 180°
        [-2.967060, 0.0],       # J3: -170° ~ 0°
        [-1.553344, 1.553344],  # J4: ±89°
        [-1.553344, 1.553344],  # J5: ±89°
        [-2.879793, 2.879793],  # J6: ±165° (URDF/SDK allows ±170°)
    ],
    dtype=float,
)

# Flange -> AgxGripper fingertip reference offset (0.0045 + 0.138 m) from xacro.
# Kept separate so fk() matches get_flange_pose() unless TCP offset is explicitly enabled.
PIPERX_DEFAULT_TCP_OFFSET_M = 0.1425

# Backward-compatible aliases
PIPERX_MDH_PLACEHOLDER = PIPERX_MDH
PIPERX_JOINT_LIMITS_PLACEHOLDER = PIPERX_JOINT_LIMITS


def _mdh_transform(a: float, alpha: float, d: float, theta: float) -> np.ndarray:
    ca, sa = math.cos(alpha), math.sin(alpha)
    ct, st = math.cos(theta), math.sin(theta)
    return np.array(
        [
            [ct, -st, 0.0, a],
            [st * ca, ct * ca, -sa, -sa * d],
            [st * sa, ct * sa, ca, ca * d],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=float,
    )


@dataclass
class IKResult:
    converged: bool
    joints_rad: np.ndarray
    pos_err_m: float
    ori_err_rad: float
    relaxed: bool = False
    reject_reason: str = ""


@dataclass
class DiffIKResult:
    joints_rad: np.ndarray
    dq_rad_s: np.ndarray
    pos_achieved: np.ndarray
    rot_achieved: np.ndarray
    singularity_damped: bool = False
    limit_clamped: bool = False
    rejected: bool = False
    reject_reason: str = ""
    tracking_ratio: float = 1.0


class PiperXKinematics:
    """Pure NumPy/SciPy FK + DLS IK + bounded-orientation IK for a 6-DoF PiperX arm."""

    def __init__(
        self,
        mdh: Optional[dict[str, np.ndarray]] = None,
        joint_limits: Optional[np.ndarray] = None,
        margin_rad: float = math.radians(0.5),
    ) -> None:
        params = mdh or PIPERX_MDH
        self._a = np.asarray(params["a"], dtype=float)
        self._alpha = np.asarray(params["alpha"], dtype=float)
        self._theta_offset = np.asarray(params["theta_offset"], dtype=float)
        self._d = np.asarray(params["d"], dtype=float)

        limits = np.asarray(
            joint_limits if joint_limits is not None else PIPERX_JOINT_LIMITS,
            dtype=float,
        )
        self._q_min = limits[:, 0] + margin_rad
        self._q_max = limits[:, 1] - margin_rad

    @classmethod
    def from_config(cls, config: dict[str, Any]) -> PiperXKinematics:
        """Build PiperXKinematics from optional `arms.mdh` / `arms.joint_limits` config."""
        arms_cfg = config.get("arms", {})
        mdh_cfg = arms_cfg.get("mdh")
        mdh = None
        if isinstance(mdh_cfg, dict) and all(k in mdh_cfg for k in ("a", "alpha", "theta_offset", "d")):
            mdh = {
                "a": np.asarray(mdh_cfg["a"], dtype=float),
                "alpha": np.asarray(mdh_cfg["alpha"], dtype=float),
                "theta_offset": np.asarray(mdh_cfg["theta_offset"], dtype=float),
                "d": np.asarray(mdh_cfg["d"], dtype=float),
            }
        limits_cfg = arms_cfg.get("joint_limits")
        joint_limits = np.asarray(limits_cfg, dtype=float) if limits_cfg is not None else None
        return cls(mdh=mdh, joint_limits=joint_limits)

    def clamp_joints(self, q: np.ndarray) -> np.ndarray:
        return np.clip(np.asarray(q, dtype=float), self._q_min, self._q_max)

    def fk(self, q: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Return (pos_xyz[3], rot_mat[3,3]) in arm base frame."""
        q_arr = np.asarray(q, dtype=float)
        T = np.eye(4, dtype=float)
        for i in range(DOF):
            T = T @ _mdh_transform(
                self._a[i],
                self._alpha[i],
                self._d[i],
                float(q_arr[i]) + float(self._theta_offset[i]),
            )
        return T[:3, 3].copy(), T[:3, :3].copy()

    def _jacobian(self, q: np.ndarray, eps: float = 1e-4) -> np.ndarray:
        pos0, rot0 = self.fk(q)
        J = np.zeros((6, DOF), dtype=float)
        for i in range(DOF):
            qp = q.copy()
            qp[i] += eps
            pos_p, rot_p = self.fk(qp)
            J[:3, i] = (pos_p - pos0) / eps
            d_rot = R.from_matrix(rot_p @ rot0.T).as_rotvec()
            J[3:, i] = d_rot / eps
        return J

    def solve_ik(
        self,
        target_pos: np.ndarray,
        target_rot: np.ndarray,
        q_seed: np.ndarray,
        ori_weight: float = 1.0,
        max_iter: int = 40,
        damping: float = 0.03,
        pos_tol_m: float = 1e-3,
        ori_tol_rad: float = 1e-2,
    ) -> IKResult:
        """Damped-least-squares IK with optional orientation weighting."""
        q = self.clamp_joints(q_seed)
        t_pos = np.asarray(target_pos, dtype=float)
        t_rot = np.asarray(target_rot, dtype=float)
        w = np.array([1.0, 1.0, 1.0, ori_weight, ori_weight, ori_weight], dtype=float)

        pos_err_norm = float("inf")
        ori_err_norm = float("inf")
        for _ in range(max_iter):
            cur_pos, cur_rot = self.fk(q)
            e_pos = t_pos - cur_pos
            e_ori = R.from_matrix(t_rot @ cur_rot.T).as_rotvec()
            pos_err_norm = float(np.linalg.norm(e_pos))
            ori_err_norm = float(np.linalg.norm(e_ori))
            if pos_err_norm <= pos_tol_m and (ori_weight == 0.0 or ori_err_norm <= ori_tol_rad):
                return IKResult(True, q, pos_err_norm, ori_err_norm, relaxed=False)

            err = np.concatenate([e_pos, e_ori]) * w
            J = self._jacobian(q) * w[:, None]
            lhs = J @ J.T + (damping**2) * np.eye(6)
            dq = J.T @ np.linalg.solve(lhs, err)
            step_norm = float(np.linalg.norm(dq))
            if step_norm > 0.25:
                dq *= 0.25 / step_norm
            q = self.clamp_joints(q + dq)

        cur_pos, cur_rot = self.fk(q)
        pos_err_norm = float(np.linalg.norm(t_pos - cur_pos))
        ori_err_norm = float(np.linalg.norm(R.from_matrix(t_rot @ cur_rot.T).as_rotvec()))
        finite = bool(np.all(np.isfinite(q)))
        pos_ok = pos_err_norm <= pos_tol_m * 2.5
        ori_ok = ori_weight == 0.0 or ori_err_norm <= ori_tol_rad * 2.5
        converged = finite and pos_ok and ori_ok
        reason = ""
        if not finite:
            reason = "IK 数值发散（非有限值）"
        elif not pos_ok:
            reason = f"目标超出可达范围（位置误差 {pos_err_norm * 1000:.1f} mm）"
        elif not ori_ok:
            reason = f"目标姿态不可达（姿态误差 {math.degrees(ori_err_norm):.1f}°）"
        return IKResult(converged, q, pos_err_norm, ori_err_norm, relaxed=False, reject_reason=reason)

    def ik_bounded(
        self,
        target_pos: np.ndarray,
        target_rot: np.ndarray,
        q_seed: np.ndarray,
        ori_flex_rad: float = math.radians(15.0),
    ) -> IKResult:
        """Try strict 6-DoF IK; if unreachable, relax orientation within ``ori_flex_rad``."""
        strict = self.solve_ik(target_pos, target_rot, q_seed, ori_weight=1.0)
        if strict.converged:
            return strict
        if ori_flex_rad <= 0.0:
            return strict

        # Position-primary solve to discover natural reachable orientation
        pos_only = self.solve_ik(target_pos, target_rot, q_seed, ori_weight=0.05)
        if not pos_only.converged or pos_only.pos_err_m > 0.0025:
            return IKResult(
                False,
                self.clamp_joints(q_seed),
                min(strict.pos_err_m, pos_only.pos_err_m),
                strict.ori_err_rad,
                relaxed=False,
                reject_reason=pos_only.reject_reason or strict.reject_reason or "目标位置不可达",
            )

        _, natural_rot = self.fk(pos_only.joints_rad)
        diff_vec = R.from_matrix(natural_rot @ target_rot.T).as_rotvec()
        diff_ang = float(np.linalg.norm(diff_vec))
        if diff_ang <= ori_flex_rad:
            return IKResult(
                True,
                pos_only.joints_rad,
                pos_only.pos_err_m,
                diff_ang,
                relaxed=True,
            )

        # Clamp orientation deviation to ori_flex_rad and re-solve
        clamped_rot = R.from_rotvec(diff_vec * (ori_flex_rad / diff_ang)).as_matrix() @ target_rot
        bounded = self.solve_ik(target_pos, clamped_rot, pos_only.joints_rad, ori_weight=0.8)
        bounded.relaxed = True
        if bounded.converged:
            _, ach_rot = self.fk(bounded.joints_rad)
            total_ori_err = float(np.linalg.norm(R.from_matrix(ach_rot @ target_rot.T).as_rotvec()))
            if total_ori_err > ori_flex_rad + 0.03:
                return IKResult(
                    False,
                    self.clamp_joints(q_seed),
                    bounded.pos_err_m,
                    total_ori_err,
                    relaxed=True,
                    reject_reason=f"姿态偏差 {math.degrees(total_ori_err):.1f}° 超过允许松弛范围 ({math.degrees(ori_flex_rad):.0f}°)",
                )
            bounded.ori_err_rad = total_ori_err
            return bounded
        return IKResult(
            False,
            self.clamp_joints(q_seed),
            bounded.pos_err_m,
            bounded.ori_err_rad,
            relaxed=True,
            reject_reason=bounded.reject_reason or "有界姿态 IK 未收敛",
        )

    def step_differential_ik(
        self,
        q_cur: np.ndarray,
        twist_base: np.ndarray,
        dt: float,
        damping: float = 0.025,
        singularity_thresh: float = 0.05,
        max_joint_vel: float = 1.8,
    ) -> DiffIKResult:
        """Resolved-rate differential kinematics: map base-frame twist to smooth joint increments."""
        q = self.clamp_joints(q_cur)
        twist = np.asarray(twist_base, dtype=float)
        pos0, rot0 = self.fk(q)
        J = self._jacobian(q)
        s_min = float(np.linalg.svd(J, compute_uv=False)[-1])

        singularity_damped = False
        lam = damping
        if s_min < singularity_thresh:
            lam = math.sqrt(damping**2 + (singularity_thresh - s_min) * 0.4)
            singularity_damped = True

        dq = J.T @ np.linalg.solve(J @ J.T + (lam**2) * np.eye(6), twist)
        if not np.all(np.isfinite(dq)):
            return DiffIKResult(
                joints_rad=q,
                dq_rad_s=np.zeros(DOF, dtype=float),
                pos_achieved=pos0,
                rot_achieved=rot0,
                singularity_damped=True,
                limit_clamped=False,
                rejected=True,
                reject_reason="微分 IK 数值发散，已拒绝该步运动",
                tracking_ratio=0.0,
            )

        max_dq = float(np.max(np.abs(dq)))
        if max_dq > max_joint_vel:
            dq = dq * (max_joint_vel / max_dq)

        q_raw = q + dq * dt
        q_next = self.clamp_joints(q_raw)
        limit_clamped = bool(np.any(np.abs(q_next - q_raw) > 1e-6))
        pos_achieved, rot_achieved = self.fk(q_next)

        # Validate that the achieved Cartesian step actually tracks the commanded twist.
        cmd_lin = twist[:3] * dt
        cmd_rot = twist[3:] * dt
        cmd_lin_norm = float(np.linalg.norm(cmd_lin))
        cmd_rot_norm = float(np.linalg.norm(cmd_rot))
        ach_lin = pos_achieved - pos0
        ach_rot = R.from_matrix(rot_achieved @ rot0.T).as_rotvec()

        tracking_ratio = 1.0
        rejected = False
        reject_reason = ""

        if cmd_lin_norm > 1e-5:
            proj = float(np.dot(ach_lin, cmd_lin)) / (cmd_lin_norm**2)
            tracking_ratio = proj
            if proj < 0.12 and (limit_clamped or s_min < 0.015):
                rejected = True
                reject_reason = (
                    "触发关节限位，无法沿该方向继续移动"
                    if limit_clamped
                    else "处于奇异位形，IK 无法沿期望方向跟踪"
                )
        elif cmd_rot_norm > 1e-5:
            proj = float(np.dot(ach_rot, cmd_rot)) / (cmd_rot_norm**2)
            tracking_ratio = proj
            if proj < 0.12 and (limit_clamped or s_min < 0.015):
                rejected = True
                reject_reason = (
                    "触发腕部关节限位，无法继续旋转"
                    if limit_clamped
                    else "处于奇异位形，IK 姿态跟踪失败"
                )

        if rejected:
            return DiffIKResult(
                joints_rad=q,
                dq_rad_s=np.zeros(DOF, dtype=float),
                pos_achieved=pos0,
                rot_achieved=rot0,
                singularity_damped=singularity_damped,
                limit_clamped=limit_clamped,
                rejected=True,
                reject_reason=reject_reason,
                tracking_ratio=round(tracking_ratio, 3),
            )

        return DiffIKResult(
            joints_rad=q_next,
            dq_rad_s=dq,
            pos_achieved=pos_achieved,
            rot_achieved=rot_achieved,
            singularity_damped=singularity_damped,
            limit_clamped=limit_clamped,
            rejected=False,
            reject_reason="",
            tracking_ratio=round(tracking_ratio, 3),
        )
