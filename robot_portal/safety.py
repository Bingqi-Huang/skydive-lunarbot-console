"""Onboard hard safety guard: watchdog, LiDAR obstacle clamping, arm limits, and divergence resync."""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Any

from shared.protocol import Pose6D, SECTOR_LABELS

# Unit direction vectors in robot body frame (+X forward, +Y left) for the 8 LiDAR sectors.
SECTOR_VECTORS: tuple[tuple[float, float], ...] = tuple(
    (math.cos(math.radians(deg)), math.sin(math.radians(deg)))
    for deg in (0, 45, 90, 135, 180, -135, -90, -45)
)


@dataclass
class BaseFilterResult:
    vx: float
    vy: float
    wz: float
    clamped: bool
    blocked_directions: list[str]
    warning: str = ""


@dataclass
class ArmGuardResult:
    pose: Pose6D
    clamped: bool
    dual_arm_gap_m: float
    gap_warn: bool
    warning: str = ""


class SafetyGuard:
    """Enforces onboard safety invariants independently of the Mac client."""

    def __init__(self, config: dict[str, Any]) -> None:
        safety_cfg = config.get("safety", {})
        base_cfg = config.get("base", {})
        arms_cfg = config.get("arms", {})

        self.watchdog_timeout_s = float(safety_cfg.get("watchdog_timeout_ms", 350)) / 1000.0
        self.lidar_stop_m = float(safety_cfg.get("lidar_stop_distance_m", 0.45))
        self.lidar_warn_m = float(safety_cfg.get("lidar_warn_distance_m", 1.20))
        self.dual_arm_min_gap_m = float(safety_cfg.get("dual_arm_min_gap_m", 0.08))
        self.divergence_resync_m = float(safety_cfg.get("divergence_resync_m", 0.06))

        self.max_vx = float(base_cfg.get("max_vx_mps", 0.50))
        self.max_vy = float(base_cfg.get("max_vy_mps", 0.35))
        self.max_wz = float(base_cfg.get("max_wz_rps", 0.80))

        self.mount_left_base_link: tuple[float, float, float] = tuple(
            float(v) for v in arms_cfg.get("mount_left_in_base_link", [0.4155, 0.201, 0.111998])[:3]
        )  # type: ignore[assignment]
        self.mount_right_base_link: tuple[float, float, float] = tuple(
            float(v) for v in arms_cfg.get("mount_right_in_base_link", [0.4155, -0.201, 0.111998])[:3]
        )  # type: ignore[assignment]

        self.arm_bounds: dict[str, dict[str, Any]] = {}
        for side in ("left", "right"):
            side_cfg = arms_cfg.get(side, {})
            ws_min = side_cfg.get("workspace_min", [-0.80, -0.80, -0.80])
            ws_max = side_cfg.get("workspace_max", [0.80, 0.80, 0.85])
            z_floor = float(side_cfg.get("z_floor_m", ws_min[2]))
            ws_min = [float(ws_min[0]), float(ws_min[1]), max(float(ws_min[2]), z_floor)]
            self.arm_bounds[side] = {
                "z_floor_m": z_floor,
                "min": ws_min,
                "max": [float(ws_max[0]), float(ws_max[1]), float(ws_max[2])],
            }

        self.estop_active: bool = False
        self.estop_reason: str = ""
        self.watchdog_tripped: bool = False
        self._last_heartbeat_mono: float = time.monotonic()
        self._has_active_client: bool = False

    def register_client_activity(self, now: float | None = None) -> None:
        self._has_active_client = True
        self._last_heartbeat_mono = time.monotonic() if now is None else now
        self.watchdog_tripped = False

    def clear_client_activity(self) -> None:
        self._has_active_client = False
        self.watchdog_tripped = False

    def check_watchdog(self, now: float | None = None) -> bool:
        """Return True if watchdog tripped due to lapsed heartbeat while a client was active."""
        if not self._has_active_client:
            return False
        t = time.monotonic() if now is None else now
        if (t - self._last_heartbeat_mono) > self.watchdog_timeout_s:
            self.watchdog_tripped = True
            return True
        return False

    def engage_estop(self, reason: str = "operator") -> None:
        self.estop_active = True
        self.estop_reason = reason

    def release_estop(self) -> None:
        self.estop_active = False
        self.estop_reason = ""
        self.watchdog_tripped = False
        self._last_heartbeat_mono = time.monotonic()

    def can_move(self) -> tuple[bool, str]:
        if self.estop_active:
            return False, f"急停已触发 ({self.estop_reason})，请先解除急停"
        if self.watchdog_tripped:
            return False, "通信看门狗超时，已自动停机"
        return True, ""

    def blocked_sectors(self, sectors_m: list[float]) -> list[str]:
        return [
            SECTOR_LABELS[i]
            for i, dist in enumerate(sectors_m[:8])
            if dist < self.lidar_stop_m
        ]

    def filter_base_velocity(
        self,
        vx: float,
        vy: float,
        wz: float,
        sectors_m: list[float],
    ) -> BaseFilterResult:
        """Clamp base velocity to speed limits and block motion toward close LiDAR obstacles."""
        blocked = self.blocked_sectors(sectors_m)
        ok, reason = self.can_move()
        if not ok:
            return BaseFilterResult(0.0, 0.0, 0.0, True, blocked, reason)

        clamped = False
        nvx = max(-self.max_vx, min(self.max_vx, vx))
        nvy = max(-self.max_vy, min(self.max_vy, vy))
        nwz = max(-self.max_wz, min(self.max_wz, wz))
        if (nvx, nvy, nwz) != (vx, vy, wz):
            clamped = True

        warnings: list[str] = []
        # Exact 2D convex-cone projection onto the intersection of ALL blocked half-spaces
        # { v in R^2 : v . n_i <= 0 for every blocked sector i }.
        # Sequential single-sector projection can push v back into an earlier blocked sector;
        # in R^2, the exact global projection is either v0 itself, the closest feasible
        # projection onto one active half-space boundary, or (0, 0).
        blocked_normals: list[tuple[float, float, str, float]] = []
        for i, dist in enumerate(sectors_m[:8]):
            if dist < self.lidar_stop_m:
                ux, uy = SECTOR_VECTORS[i]
                blocked_normals.append((ux, uy, SECTOR_LABELS[i], dist))

        if blocked_normals:
            violated = [
                (ux, uy, label, dist)
                for ux, uy, label, dist in blocked_normals
                if nvx * ux + nvy * uy > 1e-6
            ]
            if violated:
                clamped = True
                for _, _, label, dist in violated:
                    warnings.append(f"{label} 方向障碍物过近 ({dist:.2f}m)，已拦截该方向移动")

                # Candidate 0: origin (always satisfies v . n_j <= 0 for all j)
                best_x, best_y = 0.0, 0.0
                best_dist_sq = nvx * nvx + nvy * nvy

                for ux, uy, _, _ in blocked_normals:
                    proj = nvx * ux + nvy * uy
                    cx = nvx - proj * ux
                    cy = nvy - proj * uy
                    if all(cx * nx + cy * ny <= 1e-6 for nx, ny, _, _ in blocked_normals):
                        d2 = (cx - nvx) ** 2 + (cy - nvy) ** 2
                        if d2 < best_dist_sq:
                            best_dist_sq = d2
                            best_x, best_y = cx, cy

                nvx, nvy = best_x, best_y

                # Diagonal half-space projection can expand one axis past [-max_vx, max_vx] or
                # [-max_vy, max_vy]. Because C = { v : v . n_i <= 0 } is a homogeneous convex cone,
                # uniform radial scaling s * v (0 <= s <= 1) enforces the axis speed box while
                # preserving every obstacle constraint s * (v . n_i) <= 0.
                scale = 1.0
                if self.max_vx <= 0.0:
                    if abs(nvx) > 0.0:
                        scale = 0.0
                elif abs(nvx) > self.max_vx:
                    scale = min(scale, self.max_vx / abs(nvx))
                if self.max_vy <= 0.0:
                    if abs(nvy) > 0.0:
                        scale = 0.0
                elif abs(nvy) > self.max_vy:
                    scale = min(scale, self.max_vy / abs(nvy))
                if scale < 1.0:
                    nvx *= scale
                    nvy *= scale
                    if (self.max_vx > 0.0 and abs(nvx) > self.max_vx) or (
                        self.max_vy > 0.0 and abs(nvy) > self.max_vy
                    ):
                        one_ulp_down = math.nextafter(1.0, 0.0)
                        nvx *= one_ulp_down
                        nvy *= one_ulp_down
                    clamped = True

        # Snap tiny floating-point residuals to zero without violating blocked half-spaces
        if abs(nvx) < 1e-4 and abs(nvy) < 1e-4:
            nvx = 0.0
            nvy = 0.0
        else:
            if abs(nvx) < 1e-4 and all(nvy * ny <= 1e-6 for _, ny, _, _ in blocked_normals):
                nvx = 0.0
            if abs(nvy) < 1e-4 and all(nvx * nx <= 1e-6 for nx, _, _, _ in blocked_normals):
                nvy = 0.0

        return BaseFilterResult(
            vx=nvx,
            vy=nvy,
            wz=nwz,
            clamped=clamped,
            blocked_directions=blocked,
            warning="；".join(dict.fromkeys(warnings)),
        )

    def compute_dual_arm_gap(
        self,
        left_pose: Pose6D,
        right_pose: Pose6D,
        lift_left_m: float = 0.0,
        lift_right_m: float = 0.0,
    ) -> float:
        """Compute true 3D Euclidean distance between left & right TCPs in ``base_link`` frame."""
        ml = self.mount_left_base_link
        mr = self.mount_right_base_link
        dx = (ml[0] + left_pose.x) - (mr[0] + right_pose.x)
        dy = (ml[1] + left_pose.y) - (mr[1] + right_pose.y)
        dz = (ml[2] + float(lift_left_m) + left_pose.z) - (mr[2] + float(lift_right_m) + right_pose.z)
        return math.sqrt(dx * dx + dy * dy + dz * dz)

    def guard_arm_target(
        self,
        side: str,
        current_pose: Pose6D,
        target_pose: Pose6D,
        other_arm_pose: Pose6D,
        lift_left_m: float = 0.0,
        lift_right_m: float = 0.0,
    ) -> ArmGuardResult:
        """Enforce z_floor, workspace envelope, and CAD base_link dual-arm minimum clearance."""
        bounds = self.arm_bounds[side]
        ws_min = bounds["min"]
        ws_max = bounds["max"]
        z_floor = bounds["z_floor_m"]

        clamped = False
        warnings: list[str] = []
        x = max(ws_min[0], min(ws_max[0], target_pose.x))
        y = max(ws_min[1], min(ws_max[1], target_pose.y))
        z = max(ws_min[2], min(ws_max[2], target_pose.z))

        if target_pose.z < z_floor:
            clamped = True
            warnings.append(f"触及桌面防撞底限 z_floor={z_floor:.3f}m")
        elif (x, y, z) != (target_pose.x, target_pose.y, target_pose.z):
            clamped = True
            warnings.append("触及工作空间软限位，已夹紧")

        guarded = Pose6D(
            x=x,
            y=y,
            z=z,
            roll=target_pose.roll,
            pitch=target_pose.pitch,
            yaw=target_pose.yaw,
        )

        if side == "left":
            cur_gap = self.compute_dual_arm_gap(current_pose, other_arm_pose, lift_left_m, lift_right_m)
            new_gap = self.compute_dual_arm_gap(guarded, other_arm_pose, lift_left_m, lift_right_m)
        else:
            cur_gap = self.compute_dual_arm_gap(other_arm_pose, current_pose, lift_left_m, lift_right_m)
            new_gap = self.compute_dual_arm_gap(other_arm_pose, guarded, lift_left_m, lift_right_m)

        gap_warn = new_gap < self.dual_arm_min_gap_m
        if gap_warn and new_gap < cur_gap:
            # Prevent moving even closer when already inside minimum gap envelope
            guarded = current_pose.model_copy()
            clamped = True
            new_gap = cur_gap
            warnings.append(f"双臂间距过近 ({new_gap*100:.1f}cm < {self.dual_arm_min_gap_m*100:.1f}cm)，已拦截互撞")

        return ArmGuardResult(
            pose=guarded,
            clamped=clamped,
            dual_arm_gap_m=new_gap,
            gap_warn=gap_warn,
            warning="；".join(warnings),
        )

    def check_pose_divergence(
        self,
        commanded: Pose6D,
        measured: Pose6D,
    ) -> tuple[bool, float]:
        """Return (diverged, error_m) to detect silently dropped firmware commands."""
        err = math.sqrt(
            (commanded.x - measured.x) ** 2
            + (commanded.y - measured.y) ** 2
            + (commanded.z - measured.z) ** 2
        )
        return err > self.divergence_resync_m, err
