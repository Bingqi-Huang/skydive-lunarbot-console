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

        self.arm_bounds: dict[str, dict[str, Any]] = {}
        for side in ("left", "right"):
            side_cfg = arms_cfg.get(side, {})
            ws_min = side_cfg.get("workspace_min", [0.10, -0.55 if side == "right" else -0.10, 0.05])
            ws_max = side_cfg.get("workspace_max", [0.60, 0.10 if side == "right" else 0.55, 0.65])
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
        # Project translational velocity onto every blocked obstacle sector; strip positive projection.
        for i, dist in enumerate(sectors_m[:8]):
            if dist >= self.lidar_stop_m:
                continue
            ux, uy = SECTOR_VECTORS[i]
            proj = nvx * ux + nvy * uy
            if proj > 1e-4:
                nvx -= proj * ux
                nvy -= proj * uy
                clamped = True
                warnings.append(f"{SECTOR_LABELS[i]} 方向障碍物过近 ({dist:.2f}m)，已拦截该方向移动")

        # Snap tiny floating-point residuals to zero
        if abs(nvx) < 1e-4:
            nvx = 0.0
        if abs(nvy) < 1e-4:
            nvy = 0.0

        return BaseFilterResult(
            vx=nvx,
            vy=nvy,
            wz=nwz,
            clamped=clamped,
            blocked_directions=blocked,
            warning="；".join(dict.fromkeys(warnings)),
        )

    def compute_dual_arm_gap(self, left_pose: Pose6D, right_pose: Pose6D) -> float:
        dx = left_pose.x - right_pose.x
        dy = left_pose.y - right_pose.y
        dz = left_pose.z - right_pose.z
        return math.sqrt(dx * dx + dy * dy + dz * dz)

    def guard_arm_target(
        self,
        side: str,
        current_pose: Pose6D,
        target_pose: Pose6D,
        other_arm_pose: Pose6D,
    ) -> ArmGuardResult:
        """Enforce z_floor, workspace envelope, and dual-arm minimum clearance."""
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

        cur_gap = self.compute_dual_arm_gap(current_pose, other_arm_pose)
        new_gap = self.compute_dual_arm_gap(guarded, other_arm_pose)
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
