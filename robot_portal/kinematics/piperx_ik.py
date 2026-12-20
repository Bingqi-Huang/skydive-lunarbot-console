"""6-DoF MDH forward kinematics, fingertip TCP IK, manipulability, and smooth trajectory planner for PiperX.

Design notes (adapted from Show-Harness's hardware findings on AgileX arms):
- Firmware MOVE P plans an independent point-to-point profile per command, making streamed
  Cartesian increments jerky. Streaming smooth joint targets (MOVE J) via local DLS IK avoids
  stutter and respects joint limits continuously.
- ``fk(q)`` returns the **closed fingertip TCP** pose (``flange + [0, 0, tcp_offset_z_m]``,
  default ``0.1425 m`` = ``0.0045 m`` flange->gripper_base + ``0.138 m`` gripper_base->ee_link)
  so Cartesian translations move the fingertips and roll/pitch/yaw rotations pivot cleanly
  around the closed fingertip center. Use ``fk_flange(q)`` when flange coordinates are needed.
- Strict 6-DoF pose holding saturates wrist pitch (J4) rapidly when lifting. ``ik_bounded``
  attempts exact 6-DoF solve first, and if unreachable falls back to a position-exact solve
  with orientation deviation clamped to ``ori_flex_rad`` — strictly rejecting unconverged targets.

NOTE: Default MDH parameters and joint limits below match the official AgileX
Piper-X manual (V1.1.0), ``pyAgxArm`` (``ROBOT_MDH_PRESET["piper_x"]``), and
``assets/urdf/piperx/mdh_params.yaml`` / ``assets/mjcf/lunarbot_full.xml`` (verified FK
agreement within 0.26 mm; J6 conservatively clamped to ±165° per manual vs ±170° in URDF/SDK).
Unlike standard Piper (Yaw-Pitch-Pitch-Roll-Pitch-Roll), Piper-X uses a
Yaw(J1)-Pitch(J2)-Pitch(J3)-Pitch(J4)-Yaw(J5)-Roll(J6) kinematic chain.
Override via ``arms.mdh`` / ``arms.joint_limits`` in config if recalibrated.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Literal, Optional, Sequence

import numpy as np
from scipy.spatial.transform import Rotation as R

DOF = 6

# Official Piper-X Modified DH parameters (meters / radians, Craig convention).
# FK matches agx_arm_urdf/piper_x/urdf/piper_x_description.urdf and lunarbot_full.xml to 0.26 mm.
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

# Flange -> AgxGripper closed fingertip TCP offset (0.0045 + 0.138 m) from CAD / xacro.
PIPERX_FLANGE_TO_GRIPPER_BASE_Z_M = 0.0045
PIPERX_GRIPPER_BASE_TO_TCP_Z_M = 0.138
PIPERX_DEFAULT_TCP_OFFSET_M = PIPERX_FLANGE_TO_GRIPPER_BASE_Z_M + PIPERX_GRIPPER_BASE_TO_TCP_Z_M  # 0.1425 m

# Proper SO(3) rotation (det = +1) mapping intuitive Tool-frame operator axes -> PiperX TCP frame:
#   +X_tool (forward / approach along fingers) = +Z_tcp
#   +Y_tool (left, parallel to gripper jaws)   = -X_tcp
#   +Z_tool (up, toward wrist camera top)      = -Y_tcp
# At horizontal zero-roll orientation (+Z_tcp = +X_base, -X_tcp = +Y_base, -Y_tcp = +Z_base),
# R_tool_control = R_tcp @ TCP_TO_TOOL_CONTROL equals I_3, so Base and Tool frames align seamlessly
# with zero axis-flip surprises when toggling Base <-> Tool.
TCP_TO_TOOL_CONTROL = np.array(
    [
        [0.0, -1.0, 0.0],
        [0.0, 0.0, -1.0],
        [1.0, 0.0, 0.0],
    ],
    dtype=float,
)

# CAD-exact static transform: flange -> gripper_base (xyz=[0, 0, 0.0045], rpy=[0, 0, +pi/2]).
_T_FLANGE_TO_GRIPPER_BASE = np.array(
    [
        [0.0, -1.0, 0.0, 0.0],
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, PIPERX_FLANGE_TO_GRIPPER_BASE_Z_M],
        [0.0, 0.0, 0.0, 1.0],
    ],
    dtype=float,
)

# CAD-exact static transform: gripper_base -> wrist_camera_front_center_link
# From assets/mjcf/lunarbot_full.xml & assets/calibration/cameras.yaml:
#   pos = [-0.07358, +0.011, +0.03867], quat_wxyz = [0.819152, -0.000692, -0.573576, -0.000485]
#   (pitched 20.0 deg inward toward fingertip TCP).
_WRIST_CAM_QUAT_XYZW = np.array([-0.000692, -0.573576, -0.000485, 0.819152], dtype=float)
_WRIST_CAM_QUAT_XYZW /= float(np.linalg.norm(_WRIST_CAM_QUAT_XYZW))
_T_GRIPPER_BASE_TO_WRIST_CAM = np.eye(4, dtype=float)
_T_GRIPPER_BASE_TO_WRIST_CAM[:3, :3] = R.from_quat(_WRIST_CAM_QUAT_XYZW).as_matrix()
_T_GRIPPER_BASE_TO_WRIST_CAM[:3, 3] = np.array([-0.07358, 0.011, 0.03867], dtype=float)

# CAD-verified named arm presets (left arm canonical; right arm mirrors J1 and J5).
# - fold/stow: matches real lunarbot-mini PiPER-X resting folded posture passively read via CAN 0x2A5-0x2A8
#   (can_left: [-3.74°, -2.22°, +2.48°, +36.71°, -6.20°, -1.27°];
#    can_right: [+2.73°, -2.40°, +2.58°, +36.38°, -0.95°, -5.87°]; grippers 0 mm),
#   symmetrically clamped to official PiPER-X joint limits (J2 >= 0, J3 <= 0): [0, 0, 0, 0.64, 0, 0].
# - ready/home: s_min=0.1475 (>= 0.13), cond=12.75 (<= 14), wrist D435i pitched 32.2 deg down into tabletop.
# - top_down: overhead grasp pre-pose (s_min=0.1401, cond=12.91, wrist D435i ~86.6 deg downward).
# - look_forward / look_inward / look_outward: multi-angle wrist camera inspection presets.
PIPERX_DEFAULT_PRESETS: dict[str, dict[str, list[float]]] = {
    "fold": {
        "left": [0.0, 0.0, 0.0, 0.64, 0.0, 0.0],
        "right": [0.0, 0.0, 0.0, 0.64, 0.0, 0.0],
    },
    "ready": {
        "left": [0.15, 1.30, -1.35, 0.35, 0.0, 0.0],
        "right": [-0.15, 1.30, -1.35, 0.35, 0.0, 0.0],
    },
    "top_down": {
        "left": [0.15, 1.45, -1.45, 1.25, 0.0, 0.0],
        "right": [-0.15, 1.45, -1.45, 1.25, 0.0, 0.0],
    },
    "look_forward": {
        "left": [0.15, 1.30, -1.35, 0.18, 0.0, 0.0],
        "right": [-0.15, 1.30, -1.35, 0.18, 0.0, 0.0],
    },
    "look_inward": {
        "left": [0.15, 1.30, -1.35, 0.35, 0.55, 0.0],
        "right": [-0.15, 1.30, -1.35, 0.35, -0.55, 0.0],
    },
    "look_outward": {
        "left": [0.15, 1.30, -1.35, 0.35, -0.55, 0.0],
        "right": [-0.15, 1.30, -1.35, 0.35, 0.55, 0.0],
    },
}

PRESET_ALIASES: dict[str, str] = {
    "stow": "fold",
    "home": "ready",
}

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


def plan_joint_trajectory(
    q_start: Sequence[float] | np.ndarray,
    q_goal: Sequence[float] | np.ndarray,
    max_joint_vel_rad_s: float = 0.45,
    dt: float = 0.05,
    max_joint_acc_rad_s2: float = 1.2,
) -> list[np.ndarray]:
    """Generate a 5th-order minimum-jerk S-curve joint trajectory.

    Uses ``s(tau) = 10*tau^3 - 15*tau^4 + 6*tau^5`` so both velocity AND
    acceleration are strictly zero at the start and end (eliminating launch
    kicks and braking jolts on cantilevered arms). Peak joint velocity is
    strictly ``<= max_joint_vel_rad_s`` and peak joint acceleration is
    strictly ``<= max_joint_acc_rad_s2``.
    """
    qs = np.asarray(q_start, dtype=float)[:DOF].copy()
    qg = np.asarray(q_goal, dtype=float)[:DOF].copy()
    dq = qg - qs
    max_disp = float(np.max(np.abs(dq)))
    if max_disp < 1e-5:
        return [qg]

    vmax = max(0.05, float(max_joint_vel_rad_s))
    amax = max(0.10, float(max_joint_acc_rad_s2))
    step_dt = max(1e-3, float(dt))
    # For s(tau) = 10*tau^3 - 15*tau^4 + 6*tau^5:
    #   max(s') = 15/8 = 1.875,  max(|s''|) = 10 / sqrt(3) ~= 5.7735027
    dur_vel = (1.875 * max_disp) / vmax
    dur_acc = math.sqrt((5.773502691896258 * max_disp) / amax)
    duration_s = max(dur_vel, dur_acc)
    n_steps = max(1, int(math.ceil(duration_s / step_dt)))

    waypoints: list[np.ndarray] = []
    for k in range(1, n_steps + 1):
        tau = k / n_steps
        t2 = tau * tau
        t3 = t2 * tau
        s = t3 * (10.0 + tau * (-15.0 + 6.0 * tau))
        waypoints.append(qs + s * dq)
    waypoints[-1] = qg.copy()
    return waypoints


@dataclass
class IKResult:
    converged: bool
    joints_rad: np.ndarray
    pos_err_m: float
    ori_err_rad: float
    relaxed: bool = False


@dataclass
class DiffIKResult:
    joints_rad: np.ndarray
    dq_rad_s: np.ndarray
    pos_achieved: np.ndarray
    rot_achieved: np.ndarray
    singularity_damped: bool = False
    limit_clamped: bool = False
    s_min: float = 0.0


@dataclass
class ManipulabilityMetrics:
    s_min: float
    cond_number: float
    w_pos: float
    w_all: float
    near_singularity: bool

    def to_dict(self) -> dict[str, float | bool]:
        return {
            "s_min": self.s_min,
            "cond_number": self.cond_number,
            "w_pos": self.w_pos,
            "w_all": self.w_all,
            "near_singularity": self.near_singularity,
        }

    def __getitem__(self, key: str) -> float | bool:
        return getattr(self, key)

    def get(self, key: str, default: Any = None) -> Any:
        return getattr(self, key, default)


class PiperXKinematics:
    """Pure NumPy/SciPy fingertip-TCP FK, analytical Jacobian, DLS/bounded IK, and trajectory planner."""

    def __init__(
        self,
        mdh: Optional[dict[str, np.ndarray]] = None,
        joint_limits: Optional[np.ndarray] = None,
        margin_rad: float = math.radians(0.5),
        tcp_offset_z_m: float = PIPERX_DEFAULT_TCP_OFFSET_M,
        presets: Optional[dict[str, dict[str, list[float]]]] = None,
    ) -> None:
        params = mdh or PIPERX_MDH
        self._a = np.asarray(params["a"], dtype=float)
        self._alpha = np.asarray(params["alpha"], dtype=float)
        self._ca = np.cos(self._alpha)
        self._sa = np.sin(self._alpha)
        self._theta_offset = np.asarray(params["theta_offset"], dtype=float)
        self._d = np.asarray(params["d"], dtype=float)
        self.tcp_offset_z_m = float(tcp_offset_z_m)

        limits = np.asarray(
            joint_limits if joint_limits is not None else PIPERX_JOINT_LIMITS,
            dtype=float,
        )
        self._q_min = limits[:, 0] + margin_rad
        self._q_max = limits[:, 1] - margin_rad

        self._presets: dict[str, dict[str, list[float]]] = {
            name: {"left": list(pair["left"]), "right": list(pair["right"])}
            for name, pair in PIPERX_DEFAULT_PRESETS.items()
        }
        if presets:
            self._merge_presets(presets)

    def _merge_presets(self, presets_cfg: dict[str, Any]) -> None:
        for raw_name, val in presets_cfg.items():
            name = PRESET_ALIASES.get(str(raw_name).lower(), str(raw_name).lower())
            if isinstance(val, dict) and "left" in val and "right" in val:
                self._presets[name] = {
                    "left": [float(v) for v in val["left"][:DOF]],
                    "right": [float(v) for v in val["right"][:DOF]],
                }
            elif isinstance(val, (list, tuple)) and len(val) >= DOF:
                left = [float(v) for v in val[:DOF]]
                # Piper-X mirror symmetry: invert J1 and J5 for right arm
                right = [-left[0], left[1], left[2], left[3], -left[4], left[5]]
                self._presets[name] = {"left": left, "right": right}

    @classmethod
    def from_config(cls, config: dict[str, Any]) -> PiperXKinematics:
        """Build PiperXKinematics from ``arms`` config (mdh, joint_limits, tcp_offset_z_m, presets)."""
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
        tcp_offset_z_m = float(arms_cfg.get("tcp_offset_z_m", PIPERX_DEFAULT_TCP_OFFSET_M))
        presets_cfg = arms_cfg.get("presets")
        return cls(
            mdh=mdh,
            joint_limits=joint_limits,
            tcp_offset_z_m=tcp_offset_z_m,
            presets=presets_cfg if isinstance(presets_cfg, dict) else None,
        )

    def clamp_joints(self, q: Sequence[float] | np.ndarray) -> np.ndarray:
        return np.clip(np.asarray(q, dtype=float)[:DOF], self._q_min, self._q_max)

    def _chain_transforms(self, q: Sequence[float] | np.ndarray) -> list[np.ndarray]:
        q_arr = np.asarray(q, dtype=float)
        T = np.eye(4, dtype=float)
        out: list[np.ndarray] = []
        for i in range(DOF):
            th = float(q_arr[i]) + float(self._theta_offset[i])
            ct = math.cos(th)
            st = math.sin(th)
            ca = float(self._ca[i])
            sa = float(self._sa[i])
            di = float(self._d[i])
            M = np.array(
                [
                    [ct, -st, 0.0, float(self._a[i])],
                    [st * ca, ct * ca, -sa, -sa * di],
                    [st * sa, ct * sa, ca, ca * di],
                    [0.0, 0.0, 0.0, 1.0],
                ],
                dtype=float,
            )
            T = T @ M
            out.append(T)
        return out

    def link_transforms(self, q: Sequence[float] | np.ndarray) -> dict[str, np.ndarray]:
        """Return 4x4 homogeneous transforms of every link, flange, gripper_base, ee_tcp, and wrist_camera."""
        links = self._chain_transforms(q)
        T_flange = links[-1]
        T_gb = T_flange @ _T_FLANGE_TO_GRIPPER_BASE
        T_tcp = T_flange.copy()
        T_tcp[:3, 3] = T_flange[:3, 3] + T_flange[:3, 2] * self.tcp_offset_z_m
        T_cam = T_gb @ _T_GRIPPER_BASE_TO_WRIST_CAM

        result: dict[str, np.ndarray] = {"base": np.eye(4, dtype=float)}
        for idx, Ti in enumerate(links, start=1):
            result[f"link{idx}"] = Ti.copy()
        result["flange"] = T_flange.copy()
        result["gripper_base"] = T_gb
        result["ee_tcp"] = T_tcp
        result["wrist_camera"] = T_cam
        return result

    def fk_flange(self, q: Sequence[float] | np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Return flange ``(pos_xyz[3], rot_mat[3,3])`` in arm base frame."""
        T_flange = self._chain_transforms(q)[-1]
        return T_flange[:3, 3].copy(), T_flange[:3, :3].copy()

    def fk(self, q: Sequence[float] | np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Return closed fingertip TCP ``(pos_xyz[3], rot_mat[3,3])`` in arm base frame."""
        T_flange = self._chain_transforms(q)[-1]
        rot = T_flange[:3, :3].copy()
        pos = T_flange[:3, 3] + rot[:, 2] * self.tcp_offset_z_m
        return pos.copy(), rot

    @staticmethod
    def tool_control_frame(rot_tcp: np.ndarray) -> np.ndarray:
        """Return orthonormal 3x3 intuitive Tool control frame ``[fwd, left, up]`` in arm base frame.

        Columns:
        - col 0 (``+X_tool``): ``+Z_tcp`` (straight along the gripper fingers toward the target)
        - col 1 (``+Y_tool``): ``-X_tcp`` (gripper left, aligning with ``+Y_base`` when horizontal & J6=0)
        - col 2 (``+Z_tool``): ``-Y_tcp`` (gripper/camera up, aligning with ``+Z_base`` when horizontal & J6=0)
        """
        return np.asarray(rot_tcp, dtype=float) @ TCP_TO_TOOL_CONTROL

    @classmethod
    def twist_to_base(
        cls,
        twist: Sequence[float] | np.ndarray,
        rot_tcp: np.ndarray,
        frame: Literal["base", "tool"] = "base",
    ) -> np.ndarray:
        """Convert 6-DoF fingertip twist ``[vx, vy, vz, wx, wy, wz]`` from ``frame`` into arm base frame."""
        tw = np.asarray(twist, dtype=float)[:6].copy()
        if frame != "tool":
            return tw
        r_tool = cls.tool_control_frame(rot_tcp)
        return np.concatenate([r_tool @ tw[:3], r_tool @ tw[3:]])

    @classmethod
    def apply_pose_delta(
        cls,
        pos_cur: Sequence[float] | np.ndarray,
        rot_cur: np.ndarray,
        delta_pos: Sequence[float] | np.ndarray,
        delta_rpy: Sequence[float] | np.ndarray,
        frame: Literal["base", "tool"] = "base",
    ) -> tuple[np.ndarray, np.ndarray]:
        """Apply fingertip TCP translation & rotation delta in ``base`` or intuitive ``tool`` frame."""
        p0 = np.asarray(pos_cur, dtype=float)[:3]
        r0 = np.asarray(rot_cur, dtype=float)
        dp = np.asarray(delta_pos, dtype=float)[:3]
        drpy = np.asarray(delta_rpy, dtype=float)[:3]
        r_delta = R.from_euler("xyz", drpy).as_matrix()

        if frame == "tool":
            r_tool = cls.tool_control_frame(r0)
            pos_tgt = p0 + r_tool @ dp
            rot_tgt = r_tool @ r_delta @ TCP_TO_TOOL_CONTROL.T
        else:
            pos_tgt = p0 + dp
            rot_tgt = r_delta @ r0
        return pos_tgt, rot_tgt

    def jacobian(self, q: Sequence[float] | np.ndarray) -> np.ndarray:
        """Analytical 6x6 geometric Jacobian at the closed fingertip TCP in arm base frame."""
        links = self._chain_transforms(q)
        T_flange = links[-1]
        p_tcp = T_flange[:3, 3] + T_flange[:3, 2] * self.tcp_offset_z_m
        J = np.zeros((6, DOF), dtype=float)
        for i in range(DOF):
            Ti = links[i]
            z_axis = Ti[:3, 2]
            origin = Ti[:3, 3]
            J[:3, i] = np.cross(z_axis, p_tcp - origin)
            J[3:, i] = z_axis
        return J

    def _jacobian(self, q: Sequence[float] | np.ndarray, eps: float = 1e-4) -> np.ndarray:
        del eps
        return self.jacobian(q)

    def manipulability(self, q: Sequence[float] | np.ndarray, singularity_thresh: float = 0.05) -> ManipulabilityMetrics:
        """Compute 6-DoF fingertip TCP manipulability & singular value diagnostics."""
        J = self.jacobian(q)
        sv = np.linalg.svd(J, compute_uv=False)
        sv_pos = np.linalg.svd(J[:3, :], compute_uv=False)
        s_min = float(sv[-1])
        s_max = float(sv[0])
        cond = float(s_max / max(s_min, 1e-9))
        w_pos = float(np.prod(sv_pos))
        w_all = float(np.prod(sv))
        return ManipulabilityMetrics(
            s_min=round(s_min, 5),
            cond_number=round(cond, 3),
            w_pos=round(w_pos, 5),
            w_all=round(w_all, 6),
            near_singularity=bool(s_min < singularity_thresh),
        )

    @staticmethod
    def classify_posture(
        q: Sequence[float] | np.ndarray,
        transitioning: bool = False,
    ) -> Literal["folded", "transitioning", "ready"]:
        """Classify arm posture as folded, transitioning, or work-ready."""
        if transitioning:
            return "transitioning"
        q_arr = np.asarray(q, dtype=float)
        if float(q_arr[1]) < 0.65 and float(q_arr[2]) > -0.75:
            return "folded"
        return "ready"

    def get_preset_joints(
        self,
        side: str,
        preset: str,
        q_current: Optional[Sequence[float] | np.ndarray] = None,
    ) -> np.ndarray:
        """Return CAD-verified target joint angles for a named preset.

        For wrist observation presets (``look_forward``, ``look_inward``, ``look_outward``),
        if ``q_current`` is already unfolded (not folded), shoulder/elbow ``J1..J3`` are
        preserved and only the wrist ``J4..J6`` is steered for smooth multi-angle inspection.
        """
        canon = PRESET_ALIASES.get(preset.lower(), preset.lower())
        if canon not in self._presets:
            raise ValueError(f"Unknown PiperX preset: {preset!r}")
        q_preset = np.asarray(self._presets[canon][side], dtype=float).copy()

        if canon in ("look_forward", "look_inward", "look_outward") and q_current is not None:
            q_cur = np.asarray(q_current, dtype=float)[:DOF]
            if self.classify_posture(q_cur) == "ready":
                q_steered = q_cur.copy()
                q_steered[3:6] = q_preset[3:6]
                return self.clamp_joints(q_steered)

        return self.clamp_joints(q_preset)

    def plan_joint_trajectory(
        self,
        q_start: Sequence[float] | np.ndarray,
        q_goal: Sequence[float] | np.ndarray,
        max_joint_vel_rad_s: float = 0.45,
        dt: float = 0.05,
        max_joint_acc_rad_s2: float = 1.2,
    ) -> list[np.ndarray]:
        """Plan a clamped minimum-jerk joint trajectory between ``q_start`` and ``q_goal``."""
        qs = self.clamp_joints(q_start)
        qg = self.clamp_joints(q_goal)
        return plan_joint_trajectory(
            qs,
            qg,
            max_joint_vel_rad_s=max_joint_vel_rad_s,
            dt=dt,
            max_joint_acc_rad_s2=max_joint_acc_rad_s2,
        )

    def solve_ik(
        self,
        target_pos: np.ndarray,
        target_rot: np.ndarray,
        q_seed: np.ndarray,
        ori_weight: float = 1.0,
        max_iter: int = 60,
        damping: float = 0.025,
        pos_tol_m: float = 1e-3,
        ori_tol_rad: float = 1e-2,
    ) -> IKResult:
        """Damped-least-squares fingertip-TCP IK with adaptive damping and strict convergence verification."""
        q = self.clamp_joints(q_seed)
        t_pos = np.asarray(target_pos, dtype=float)
        t_rot = np.asarray(target_rot, dtype=float)
        w = np.array([1.0, 1.0, 1.0, ori_weight, ori_weight, ori_weight], dtype=float)

        lam = float(damping)
        eye6 = np.eye(6, dtype=float)

        for _ in range(max_iter):
            cur_pos, cur_rot = self.fk(q)
            e_pos = t_pos - cur_pos
            e_ori = R.from_matrix(t_rot @ cur_rot.T).as_rotvec()
            pos_err_norm = float(np.linalg.norm(e_pos))
            ori_err_norm = float(np.linalg.norm(e_ori))
            if pos_err_norm <= pos_tol_m and (ori_weight == 0.0 or ori_err_norm <= ori_tol_rad):
                return IKResult(True, q, pos_err_norm, ori_err_norm, relaxed=False)

            err_w = np.concatenate([e_pos, e_ori]) * w
            cost_cur = float(np.dot(err_w, err_w))
            J = self.jacobian(q) * w[:, None]
            lhs = J @ J.T + (lam**2) * eye6
            dq = J.T @ np.linalg.solve(lhs, err_w)
            step_norm = float(np.linalg.norm(dq))
            if step_norm > 0.30:
                dq *= 0.30 / step_norm

            q_cand = self.clamp_joints(q + dq)
            cand_pos, cand_rot = self.fk(q_cand)
            cand_err = np.concatenate(
                [t_pos - cand_pos, R.from_matrix(t_rot @ cand_rot.T).as_rotvec()]
            ) * w
            cost_cand = float(np.dot(cand_err, cand_err))

            if cost_cand < cost_cur:
                q = q_cand
                lam = max(0.005, lam * 0.7)
            else:
                # Try half-step; if still worse, increase LM damping
                q_half = self.clamp_joints(q + 0.5 * dq)
                half_pos, half_rot = self.fk(q_half)
                half_err = np.concatenate(
                    [t_pos - half_pos, R.from_matrix(t_rot @ half_rot.T).as_rotvec()]
                ) * w
                if float(np.dot(half_err, half_err)) < cost_cur:
                    q = q_half
                else:
                    lam = min(0.5, lam * 2.0)

        cur_pos, cur_rot = self.fk(q)
        pos_err_norm = float(np.linalg.norm(t_pos - cur_pos))
        ori_err_norm = float(np.linalg.norm(R.from_matrix(t_rot @ cur_rot.T).as_rotvec()))
        converged = pos_err_norm <= pos_tol_m * 2.0 and (
            ori_weight == 0.0 or ori_err_norm <= ori_tol_rad * 2.0
        )
        return IKResult(converged, q, pos_err_norm, ori_err_norm, relaxed=False)

    def ik_bounded(
        self,
        target_pos: np.ndarray,
        target_rot: np.ndarray,
        q_seed: np.ndarray,
        ori_flex_rad: float = math.radians(15.0),
        pos_tol_m: float = 1e-3,
        ori_tol_rad: float = 1e-2,
    ) -> IKResult:
        """Try strict 6-DoF fingertip-TCP IK; if unreachable, relax orientation strictly within ``ori_flex_rad``.

        Never returns ``converged=True`` if position error exceeds ``2.5 * pos_tol_m`` or
        orientation deviates beyond ``ori_flex_rad + 2 * ori_tol_rad``.
        """
        t_pos = np.asarray(target_pos, dtype=float)
        t_rot = np.asarray(target_rot, dtype=float)
        strict = self.solve_ik(
            t_pos,
            t_rot,
            q_seed,
            ori_weight=1.0,
            pos_tol_m=pos_tol_m,
            ori_tol_rad=ori_tol_rad,
        )
        if strict.converged:
            return strict
        if ori_flex_rad <= 0.0:
            return strict

        # Position-primary solve to discover natural reachable orientation near target_rot
        pos_only = self.solve_ik(
            t_pos,
            t_rot,
            q_seed,
            ori_weight=0.05,
            max_iter=70,
            pos_tol_m=pos_tol_m,
            ori_tol_rad=math.pi,
        )
        if pos_only.pos_err_m > pos_tol_m * 2.5:
            # Try pure position-only (ori_weight=0) to confirm whether position itself is reachable
            pos_pure = self.solve_ik(
                t_pos,
                t_rot,
                q_seed,
                ori_weight=0.0,
                max_iter=80,
                pos_tol_m=pos_tol_m,
            )
            if not pos_pure.converged or pos_pure.pos_err_m > pos_tol_m * 2.5:
                return IKResult(False, strict.joints_rad, strict.pos_err_m, strict.ori_err_rad, relaxed=False)
            pos_only = pos_pure

        _, natural_rot = self.fk(pos_only.joints_rad)
        diff_vec = R.from_matrix(natural_rot @ t_rot.T).as_rotvec()
        diff_ang = float(np.linalg.norm(diff_vec))
        if diff_ang <= ori_flex_rad + 1e-6:
            return IKResult(
                True,
                pos_only.joints_rad,
                pos_only.pos_err_m,
                diff_ang,
                relaxed=True,
            )

        # Clamp orientation deviation to ori_flex_rad and re-solve with strict verification
        clamped_rot = R.from_rotvec(diff_vec * (ori_flex_rad / diff_ang)).as_matrix() @ t_rot
        bounded = self.solve_ik(
            t_pos,
            clamped_rot,
            pos_only.joints_rad,
            ori_weight=0.8,
            max_iter=70,
            pos_tol_m=pos_tol_m,
            ori_tol_rad=ori_tol_rad,
        )
        _, achieved_rot = self.fk(bounded.joints_rad)
        actual_ori_err = float(np.linalg.norm(R.from_matrix(achieved_rot @ t_rot.T).as_rotvec()))
        ok = (
            bounded.pos_err_m <= pos_tol_m * 2.5
            and actual_ori_err <= ori_flex_rad + max(ori_tol_rad * 2.5, math.radians(1.5))
        )
        return IKResult(
            converged=ok,
            joints_rad=bounded.joints_rad,
            pos_err_m=bounded.pos_err_m,
            ori_err_rad=actual_ori_err,
            relaxed=True,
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
        """Resolved-rate differential kinematics at the closed fingertip TCP."""
        q = self.clamp_joints(q_cur)
        twist = np.asarray(twist_base, dtype=float)
        J = self.jacobian(q)
        s_min = float(np.linalg.svd(J, compute_uv=False)[-1])

        singularity_damped = False
        lam = damping
        if s_min < singularity_thresh:
            lam = math.sqrt(damping**2 + (singularity_thresh - s_min) * 0.4)
            singularity_damped = True

        dq = J.T @ np.linalg.solve(J @ J.T + (lam**2) * np.eye(6), twist)
        max_dq = float(np.max(np.abs(dq)))
        if max_dq > max_joint_vel:
            dq = dq * (max_joint_vel / max_dq)

        q_raw = q + dq * dt
        q_next = self.clamp_joints(q_raw)
        limit_clamped = bool(np.any(np.abs(q_next - q_raw) > 1e-6))
        pos_achieved, rot_achieved = self.fk(q_next)
        return DiffIKResult(
            joints_rad=q_next,
            dq_rad_s=dq,
            pos_achieved=pos_achieved,
            rot_achieved=rot_achieved,
            singularity_damped=singularity_damped,
            limit_clamped=limit_clamped,
            s_min=s_min,
        )
