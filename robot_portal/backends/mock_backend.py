"""High-fidelity local MockRobotBackend for Mac-first development & Skydive UI testing.

Simulates:
- 12m x 10m indoor laboratory occupancy map (walls, central workbench, pantry counter, charging dock).
- AgileX Ranger Mini 4WIS base with step & velocity modes, obstacle collision, and simulated nav following.
- Real-time 2D raycast LiDAR computing accurate 8-sector obstacle distances and scan points.
- Dual PiperX arms (with PiperXKinematics IK & SafetyGuard z_floor/gap/divergence protection) + Lift column.
- 3 live synthetic RGB + metric Depth camera streams (scene, left_wrist, right_wrist) with click-to-measure depth.
"""

from __future__ import annotations

import math
import threading
import time
from typing import Any

import cv2
import numpy as np
from scipy.spatial.transform import Rotation as R

from robot_portal.backends.base import RobotBackend
from robot_portal.kinematics import PiperXKinematics
from robot_portal.safety import SafetyGuard
from shared.protocol import (
    ActionReceipt,
    ArmDeltaCommand,
    ArmDeltaFeedback,
    ArmGripperCommand,
    ArmPresetCommand,
    ArmState,
    ArmTwistCommand,
    BaseMoveCommand,
    BaseState,
    CAMERA_IDS,
    CommandEnvelope,
    DepthQueryResponse,
    EStopCommand,
    HeartbeatPing,
    LidarState,
    LiftCommand,
    LiftState,
    NavCancelCommand,
    NavGoalCommand,
    NavState,
    OccupancyMapMeta,
    Pose2D,
    Pose6D,
    RobotModeCommand,
    SafetyState,
    TelemetryFrame,
)


def _wrap_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def _pose_deg_from_down(pose: Pose6D) -> float:
    """Compute angle (deg) between tool +Z axis and world downward -Z axis."""
    rot = R.from_euler("xyz", [pose.roll, pose.pitch, pose.yaw]).as_matrix()
    tool_z = rot[:, 2]
    cos_val = max(-1.0, min(1.0, float(np.dot(tool_z, np.array([0.0, 0.0, -1.0])))))
    return round(math.degrees(math.acos(cos_val)), 1)


class MockRobotBackend(RobotBackend):
    """Stateful mock simulator implementing the full RobotBackend contract."""

    def __init__(self, config: dict[str, Any]) -> None:
        self.config = config
        self.safety = SafetyGuard(config)
        self.kin = PiperXKinematics.from_config(config)
        self._lock = threading.RLock()

        # --- Occupancy Map (12m x 10m @ 0.05 m/px -> 240 x 200) ---
        self._map_res = 0.05
        self._map_w = 240
        self._map_h = 200
        self._origin_x = -6.0
        self._origin_y = -5.0
        self._map_version = 1
        self._occ_grid = self._build_mock_lab_map()
        self._map_png_cache = self._encode_map_png()

        # --- Base & Nav State ---
        self._robot_mode: str = "mapping"
        self._base = BaseState(pose=Pose2D(x=-2.2, y=-1.5, yaw=0.15), steering_mode="idle")
        self._vel_cmd_expire_mono: float = 0.0
        self._nav = NavState(status="idle")
        self._nav_waypoints: list[tuple[float, float]] = []
        self._nav_goal_yaw: float = 0.0
        self._lidar = LidarState()

        # --- Lift & Dual PiperX Arm State ---
        lift_cfg = config.get("lift", {})
        self._lift_presets = lift_cfg.get("presets", {"travel": 0.05, "table": 0.30, "high": 0.45})
        self._lift = LiftState(
            height_m=0.30,
            min_m=float(lift_cfg.get("min_height_m", 0.0)),
            max_m=float(lift_cfg.get("max_height_m", 0.5)),
        )

        self._gripper_max_m = float(config.get("arms", {}).get("gripper_max_width_m", 0.10))
        self._ori_flex_rad = math.radians(float(config.get("arms", {}).get("ori_flex_deg", 15.0)))
        self._arms: dict[str, ArmState] = {
            "left": self._make_default_arm("left"),
            "right": self._make_default_arm("right"),
        }
        self._arm_setpoints: dict[str, Pose6D] = {
            "left": self._arms["left"].end_pose.model_copy(),
            "right": self._arms["right"].end_pose.model_copy(),
        }
        self._arm_twists: dict[str, tuple[np.ndarray, float]] = {
            "left": (np.zeros(6, dtype=float), 0.0),
            "right": (np.zeros(6, dtype=float), 0.0),
        }

        # Synthetic workbench objects in robot body frame (x, y, z, color_bgr, label)
        self._mock_objects = [
            {"x": 0.40, "y": 0.14, "z": 0.09, "color": (98, 118, 196), "name": "red_cube"},
            {"x": 0.42, "y": -0.14, "z": 0.10, "color": (168, 146, 122), "name": "blue_cup"},
            {"x": 0.35, "y": 0.00, "z": 0.08, "color": (126, 160, 136), "name": "green_box"},
        ]

        self._last_action_summary = "Mock 系统就绪"
        self._frame_seq = 0
        self._update_lidar()

    def _make_default_arm(self, side: str) -> ArmState:
        j1 = 0.55 if side == "left" else -0.55
        # Piper-X uses Yaw(J1)-Pitch(J2-4)-Yaw(J5)-Roll(J6); J5=0 keeps left/right mirror-symmetric.
        q0 = np.array([j1, 1.45, -1.25, 0.0, 0.0, 0.0], dtype=float)
        pos, rot = self.kin.fk(q0)
        rx, ry, rz = R.from_matrix(rot).as_euler("xyz")
        pose = Pose6D(
            x=round(float(pos[0]), 4),
            y=round(float(pos[1]), 4),
            z=round(float(pos[2]), 4),
            roll=round(float(rx), 4),
            pitch=round(float(ry), 4),
            yaw=round(float(rz), 4),
        )
        return ArmState(
            side=side,  # type: ignore[arg-type]
            enabled=True,
            joints_rad=[round(float(v), 4) for v in q0],
            end_pose=pose,
            tcp_vel_base=[0.0] * 6,
            gripper_width_m=0.07,
            gripper_pct=round(0.07 / self._gripper_max_m * 100.0, 1),
            deg_from_down=_pose_deg_from_down(pose),
        )

    def _build_mock_lab_map(self) -> np.ndarray:
        """Build ROS-style grayscale occupancy grid (254=free, 0=occupied, 205=unknown)."""
        grid = np.full((self._map_h, self._map_w), 254, dtype=np.uint8)
        # Outer walls (thickness 4 px = 20 cm)
        grid[:4, :] = 0
        grid[-4:, :] = 0
        grid[:, :4] = 0
        grid[:, -4:] = 0

        def fill_world_box(x0: float, y0: float, x1: float, y1: float, val: int = 0) -> None:
            px0, py0 = self._world_to_pixel(x0, y0)
            px1, py1 = self._world_to_pixel(x1, y1)
            r0, r1 = sorted((py0, py1))
            c0, c1 = sorted((px0, px1))
            grid[max(0, r0) : min(self._map_h, r1), max(0, c0) : min(self._map_w, c1)] = val

        # Central manipulation workbench
        fill_world_box(-0.6, -0.5, 1.2, 0.7, 0)
        # Upper-right pantry counter
        fill_world_box(2.6, 1.8, 5.4, 3.3, 0)
        # Partition wall with wide doorway between x=1.6 and y=-4.8..-0.6
        fill_world_box(1.5, -4.8, 1.75, -1.6, 0)
        # Left storage rack
        fill_world_box(-5.5, 1.6, -3.4, 3.8, 0)
        # Unexplored corner patch (unknown gray)
        fill_world_box(3.8, -4.6, 5.6, -2.5, 205)
        return grid

    def _encode_map_png(self) -> bytes:
        ok, buf = cv2.imencode(".png", self._occ_grid)
        return buf.tobytes() if ok else b""

    def _world_to_pixel(self, x: float, y: float) -> tuple[int, int]:
        col = int(round((x - self._origin_x) / self._map_res))
        row = self._map_h - 1 - int(round((y - self._origin_y) / self._map_res))
        return col, row

    def _is_occupied(self, x: float, y: float, radius_m: float = 0.28) -> bool:
        steps = max(1, int(radius_m / self._map_res))
        cx, cy = self._world_to_pixel(x, y)
        if cx < steps or cx >= self._map_w - steps or cy < steps or cy >= self._map_h - steps:
            return True
        patch = self._occ_grid[cy - steps : cy + steps + 1, cx - steps : cx + steps + 1]
        return bool(np.any(patch < 50))

    def _raycast(self, ox: float, oy: float, angle: float, max_range: float = 6.0) -> float:
        step = 0.04
        ca, sa = math.cos(angle), math.sin(angle)
        d = 0.15
        while d <= max_range:
            px, py = self._world_to_pixel(ox + ca * d, oy + sa * d)
            if px < 0 or px >= self._map_w or py < 0 or py >= self._map_h:
                return d
            if self._occ_grid[py, px] < 50:
                return d
            d += step
        return max_range

    def _update_lidar(self) -> None:
        pose = self._base.pose
        num_rays = 72
        sector_mins = [6.0] * 8
        scan_pts: list[list[float]] = []

        for idx in range(num_rays):
            rel_deg = idx * (360.0 / num_rays)
            # Map angle into [-180, 180)
            rel_signed = ((rel_deg + 180.0) % 360.0) - 180.0
            world_ang = pose.yaw + math.radians(rel_signed)
            dist = self._raycast(pose.x, pose.y, world_ang, max_range=6.0)

            # Bucket into 8 sectors centered at 0, 45, 90, 135, 180, -135, -90, -45
            sector_idx = int(((rel_deg + 22.5) % 360.0) // 45.0) % 8
            if dist < sector_mins[sector_idx]:
                sector_mins[sector_idx] = dist

            if idx % 2 == 0 and dist < 5.8:
                scan_pts.append(
                    [
                        round(pose.x + math.cos(world_ang) * dist, 3),
                        round(pose.y + math.sin(world_ang) * dist, 3),
                    ]
                )

        rounded_sectors = [round(v, 2) for v in sector_mins]
        blocked = self.safety.blocked_sectors(rounded_sectors)
        self._lidar = LidarState(
            sectors_m=rounded_sectors,
            blocked_directions=blocked,
            scan_xy_map=scan_pts,
        )

    def _apply_base_delta(self, dx_body: float, dy_body: float, dyaw: float) -> bool:
        pose = self._base.pose
        mid_yaw = pose.yaw + 0.5 * dyaw
        cy, sy = math.cos(mid_yaw), math.sin(mid_yaw)
        nx = pose.x + dx_body * cy - dy_body * sy
        ny = pose.y + dx_body * sy + dy_body * cy
        nyaw = _wrap_angle(pose.yaw + dyaw)
        if not self._is_occupied(nx, ny, radius_m=0.25):
            self._base.pose.x = round(nx, 4)
            self._base.pose.y = round(ny, 4)
            self._base.pose.yaw = round(nyaw, 4)
            return True

        # Wall-sliding fallback when moving holonomically near an obstacle
        moved = False
        nx_only = pose.x + dx_body * cy
        ny_only_x = pose.y + dx_body * sy
        if abs(dx_body) > 1e-6 and not self._is_occupied(nx_only, ny_only_x, radius_m=0.25):
            self._base.pose.x = round(nx_only, 4)
            self._base.pose.y = round(ny_only_x, 4)
            moved = True
        else:
            nx_y = pose.x - dy_body * sy
            ny_y = pose.y + dy_body * cy
            if abs(dy_body) > 1e-6 and not self._is_occupied(nx_y, ny_y, radius_m=0.25):
                self._base.pose.x = round(nx_y, 4)
                self._base.pose.y = round(ny_y, 4)
                moved = True
        self._base.pose.yaw = round(nyaw, 4)
        return moved

    def _clear_arm_twists(self) -> None:
        for side in ("left", "right"):
            self._arm_twists[side] = (np.zeros(6, dtype=float), 0.0)
            self._arms[side].tcp_vel_base = [0.0] * 6

    def _step_arm_differential(self, side: str, dt: float, now: float) -> None:
        arm = self._arms[side]
        twist, expire_mono = self._arm_twists[side]
        if now >= expire_mono or float(np.linalg.norm(twist)) <= 1e-6:
            arm.tcp_vel_base = [0.0] * 6
            return

        other = self._arms["right" if side == "left" else "left"]
        cur = arm.end_pose
        cand = Pose6D(
            x=cur.x + float(twist[0]) * dt,
            y=cur.y + float(twist[1]) * dt,
            z=cur.z + float(twist[2]) * dt,
            roll=_wrap_angle(cur.roll + float(twist[3]) * dt),
            pitch=_wrap_angle(cur.pitch + float(twist[4]) * dt),
            yaw=_wrap_angle(cur.yaw + float(twist[5]) * dt),
        )
        guard = self.safety.guard_arm_target(side, cur, cand, other.end_pose)
        eff_v = np.array(
            [
                (guard.pose.x - cur.x) / dt,
                (guard.pose.y - cur.y) / dt,
                (guard.pose.z - cur.z) / dt,
            ],
            dtype=float,
        )
        eff_twist = np.concatenate([eff_v, twist[3:]])
        if float(np.linalg.norm(eff_twist)) <= 1e-6:
            arm.tcp_vel_base = [0.0] * 6
            arm.warning = guard.warning or arm.warning
            return

        diff = self.kin.step_differential_ik(np.asarray(arm.joints_rad, dtype=float), eff_twist, dt)
        rx, ry, rz = R.from_matrix(diff.rot_achieved).as_euler("xyz")
        next_pose = Pose6D(
            x=round(float(diff.pos_achieved[0]), 4),
            y=round(float(diff.pos_achieved[1]), 4),
            z=round(float(diff.pos_achieved[2]), 4),
            roll=round(float(rx), 4),
            pitch=round(float(ry), 4),
            yaw=round(float(rz), 4),
        )
        post_guard = self.safety.guard_arm_target(side, cur, next_pose, other.end_pose)

        warnings = [w for w in (guard.warning, post_guard.warning) if w]
        if diff.singularity_damped:
            warnings.append("接近奇异位形，已启用阻尼减速")
        if diff.limit_clamped:
            warnings.append("已达关节限位")

        if post_guard.clamped and post_guard.pose == cur:
            # Post-IK step would violate z_floor or dual-arm gap; hold current joints
            arm.tcp_vel_base = [0.0] * 6
            arm.warning = "；".join(dict.fromkeys(warnings)) or None
            return

        arm.joints_rad = [round(float(v), 4) for v in diff.joints_rad]
        arm.end_pose = next_pose
        arm.deg_from_down = _pose_deg_from_down(next_pose)
        arm.tcp_vel_base = [round(float(v), 4) for v in eff_twist]
        arm.warning = "；".join(dict.fromkeys(warnings)) or None
        arm.last_delta = ArmDeltaFeedback(
            dx_mm=round((next_pose.x - cur.x) * 1000.0, 1),
            dy_mm=round((next_pose.y - cur.y) * 1000.0, 1),
            dz_mm=round((next_pose.z - cur.z) * 1000.0, 1),
            dyaw_deg=round(math.degrees(_wrap_angle(next_pose.yaw - cur.yaw)), 1),
            note=arm.warning or "微分运动学跟踪",
        )
        self._arm_setpoints[side] = next_pose.model_copy()

    def step(self, dt: float) -> None:
        with self._lock:
            self._frame_seq += 1
            now = time.monotonic()
            if self.safety.check_watchdog(now):
                self._base.vx = self._base.vy = self._base.wz = 0.0
                self._base.steering_mode = "idle"
                self._clear_arm_twists()
                if self._nav.status == "navigating":
                    self._nav.status = "canceled"
                self._last_action_summary = "看门狗超时，已自动急停"

            if self.safety.estop_active:
                self._base.vx = self._base.vy = self._base.wz = 0.0
                self._base.steering_mode = "idle"
                self._clear_arm_twists()
                self._update_lidar()
                return

            # 1. Holonomic continuous base velocity (4WIS)
            if now < self._vel_cmd_expire_mono and (
                abs(self._base.vx) > 1e-4 or abs(self._base.vy) > 1e-4 or abs(self._base.wz) > 1e-4
            ):
                filt = self.safety.filter_base_velocity(
                    self._base.vx, self._base.vy, self._base.wz, self._lidar.sectors_m
                )
                self._base.vx, self._base.vy, self._base.wz = filt.vx, filt.vy, filt.wz
                self._base.steering_mode = self._classify_steering_mode(filt.vx, filt.vy, filt.wz)
                self._apply_base_delta(filt.vx * dt, filt.vy * dt, filt.wz * dt)
            elif self._nav.status == "navigating" and self._nav_waypoints:
                self._step_navigation(dt)
            else:
                self._base.vx = self._base.vy = self._base.wz = 0.0
                self._base.steering_mode = "idle"

            # 2. Continuous differential kinematics for both arms independently
            for side in ("left", "right"):
                self._step_arm_differential(side, dt, now)

            self._update_lidar()

    @staticmethod
    def _classify_steering_mode(vx: float, vy: float, wz: float) -> str:
        has_xy = abs(vx) > 1e-4 or abs(vy) > 1e-4
        has_both_xy = abs(vx) > 1e-4 and abs(vy) > 1e-4
        has_w = abs(wz) > 1e-4
        if (has_xy and has_w) or has_both_xy:
            return "holonomic"
        if has_w:
            return "spin"
        if has_xy:
            return "omni"
        return "idle"

    def _step_navigation(self, dt: float) -> None:
        tx, ty = self._nav_waypoints[0]
        pose = self._base.pose
        dx_w = tx - pose.x
        dy_w = ty - pose.y
        dist = math.hypot(dx_w, dy_w)
        if dist < 0.08:
            self._nav_waypoints.pop(0)
            if not self._nav_waypoints:
                self._base.pose.yaw = round(self._nav_goal_yaw, 4)
                self._nav.status = "arrived"
                self._nav.remaining_distance_m = 0.0
                self._nav.path_xy_map = []
                self._base.vx = self._base.vy = self._base.wz = 0.0
                self._last_action_summary = f"已到达导航目标 {self._nav.goal_label or ''}".strip()
                return
            tx, ty = self._nav_waypoints[0]
            dx_w = tx - pose.x
            dy_w = ty - pose.y
            dist = math.hypot(dx_w, dy_w)

        desired_yaw = math.atan2(dy_w, dx_w)
        yaw_err = _wrap_angle(desired_yaw - pose.yaw)
        speed = min(0.45, dist * 1.8)
        wz = max(-0.8, min(0.8, yaw_err * 2.2))
        vx_w = (dx_w / max(dist, 1e-5)) * speed
        vy_w = (dy_w / max(dist, 1e-5)) * speed
        cy, sy = math.cos(pose.yaw), math.sin(pose.yaw)
        vx_b = vx_w * cy + vy_w * sy
        vy_b = -vx_w * sy + vy_w * cy

        self._base.steering_mode = "omni"
        self._base.vx = round(vx_b, 3)
        self._base.vy = round(vy_b, 3)
        self._base.wz = round(wz, 3)
        moved = self._apply_base_delta(vx_b * dt, vy_b * dt, wz * dt)
        if not moved:
            self._nav.status = "stuck"
            self._nav_waypoints.clear()
            self._last_action_summary = "导航遇障暂停，请调整目标点"
            return

        # Compute remaining distance along path
        rem = math.hypot(self._nav_waypoints[0][0] - self._base.pose.x, self._nav_waypoints[0][1] - self._base.pose.y)
        for i in range(len(self._nav_waypoints) - 1):
            p0, p1 = self._nav_waypoints[i], self._nav_waypoints[i + 1]
            rem += math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        self._nav.remaining_distance_m = round(rem, 2)
        self._nav.path_xy_map = [[self._base.pose.x, self._base.pose.y]] + [
            [round(px, 3), round(py, 3)] for px, py in self._nav_waypoints
        ]

    def _plan_mock_path(self, gx: float, gy: float) -> list[tuple[float, float]]:
        """Lightweight A* on downsampled occupancy grid (every 4px = 20cm) for realistic obstacle-avoiding path."""
        stride = 4
        gw, gh = self._map_w // stride, self._map_h // stride
        sx, sy = self._world_to_pixel(self._base.pose.x, self._base.pose.y)
        tx, ty = self._world_to_pixel(gx, gy)
        start = (max(1, min(gw - 2, sx // stride)), max(1, min(gh - 2, sy // stride)))
        goal = (max(1, min(gw - 2, tx // stride)), max(1, min(gh - 2, ty // stride)))

        import heapq

        def cell_free(cx: int, cy: int) -> bool:
            r0, c0 = cy * stride, cx * stride
            patch = self._occ_grid[max(0, r0 - 4) : min(self._map_h, r0 + 8), max(0, c0 - 4) : min(self._map_w, c0 + 8)]
            return not bool(np.any(patch < 50))

        if not cell_free(goal[0], goal[1]):
            return []

        pq: list[tuple[float, tuple[int, int]]] = [(0.0, start)]
        came: dict[tuple[int, int], tuple[int, int] | None] = {start: None}
        g_cost: dict[tuple[int, int], float] = {start: 0.0}
        dirs = [
            (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
            (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414),
        ]
        found = False
        while pq:
            _, cur = heapq.heappop(pq)
            if cur == goal:
                found = True
                break
            for dx, dy, w in dirs:
                nxt = (cur[0] + dx, cur[1] + dy)
                if not (1 <= nxt[0] < gw - 1 and 1 <= nxt[1] < gh - 1):
                    continue
                if nxt != goal and not cell_free(nxt[0], nxt[1]):
                    continue
                ng = g_cost[cur] + w
                if ng < g_cost.get(nxt, float("inf")):
                    g_cost[nxt] = ng
                    h = math.hypot(goal[0] - nxt[0], goal[1] - nxt[1])
                    heapq.heappush(pq, (ng + h, nxt))
                    came[nxt] = cur

        if not found:
            return []

        cells: list[tuple[int, int]] = []
        node: tuple[int, int] | None = goal
        while node is not None:
            cells.append(node)
            node = came[node]
        cells.reverse()

        waypoints: list[tuple[float, float]] = []
        for idx, (cx, cy) in enumerate(cells[1:]):
            if idx % 2 == 0 or idx == len(cells) - 2:
                wx = self._origin_x + (cx * stride + stride / 2) * self._map_res
                wy = self._origin_y + (self._map_h - 1 - (cy * stride + stride / 2)) * self._map_res
                waypoints.append((round(wx, 3), round(wy, 3)))
        waypoints.append((round(gx, 3), round(gy, 3)))
        return waypoints

    def handle_command(self, envelope: CommandEnvelope) -> ActionReceipt:
        with self._lock:
            p = envelope.payload
            req_id = envelope.request_id

            if isinstance(p, HeartbeatPing):
                self.safety.register_client_activity()
                return ActionReceipt(request_id=req_id, ok=True, cmd=p.cmd, message="pong")

            if isinstance(p, EStopCommand):
                if p.engage:
                    self.engage_estop(p.reason)
                    return ActionReceipt(request_id=req_id, ok=True, cmd=p.cmd, message="急停已生效")
                self.release_estop()
                return ActionReceipt(request_id=req_id, ok=True, cmd=p.cmd, message="急停已解除")

            self.safety.register_client_activity()

            if isinstance(p, RobotModeCommand):
                self._robot_mode = p.mode
                self._last_action_summary = f"切换机器人模式 -> {p.mode}"
                return ActionReceipt(request_id=req_id, ok=True, cmd=p.cmd, message=self._last_action_summary)

            ok, reason = self.safety.can_move()
            if not ok:
                return ActionReceipt(request_id=req_id, ok=False, cmd=p.cmd, message=reason)

            if isinstance(p, BaseMoveCommand):
                return self._exec_base_move(req_id, p)
            if isinstance(p, ArmTwistCommand):
                return self._exec_arm_twist(req_id, p)
            if isinstance(p, ArmDeltaCommand):
                return self._exec_arm_delta(req_id, p)
            if isinstance(p, ArmGripperCommand):
                return self._exec_arm_gripper(req_id, p)
            if isinstance(p, ArmPresetCommand):
                return self._exec_arm_preset(req_id, p)
            if isinstance(p, LiftCommand):
                return self._exec_lift(req_id, p)
            if isinstance(p, NavGoalCommand):
                return self._exec_nav_goal(req_id, p)
            if isinstance(p, NavCancelCommand):
                self._nav.status = "canceled"
                self._nav_waypoints.clear()
                self._nav.path_xy_map = []
                self._last_action_summary = "已取消自主导航"
                return ActionReceipt(request_id=req_id, ok=True, cmd=p.cmd, message=self._last_action_summary)

            return ActionReceipt(request_id=req_id, ok=False, cmd="unknown", message="未知指令")

    def _exec_base_move(self, req_id: str, cmd: BaseMoveCommand) -> ActionReceipt:
        is_zero = abs(cmd.vx) < 1e-4 and abs(cmd.vy) < 1e-4 and abs(cmd.wz) < 1e-4
        if is_zero:
            self._base.vx = self._base.vy = self._base.wz = 0.0
            self._base.steering_mode = "idle"
            self._vel_cmd_expire_mono = 0.0
            return ActionReceipt(request_id=req_id, ok=True, cmd=cmd.cmd, message="底盘已停止")

        # Cancel active autonomous nav on manual override
        if self._nav.status == "navigating":
            self._nav.status = "canceled"
            self._nav_waypoints.clear()

        filt = self.safety.filter_base_velocity(cmd.vx, cmd.vy, cmd.wz, self._lidar.sectors_m)
        self._base.vx, self._base.vy, self._base.wz = filt.vx, filt.vy, filt.wz
        self._base.steering_mode = self._classify_steering_mode(filt.vx, filt.vy, filt.wz)
        self._vel_cmd_expire_mono = time.monotonic() + cmd.duration_s
        msg = filt.warning or f"底盘速度 vx={filt.vx:+.2f} vy={filt.vy:+.2f} wz={filt.wz:+.2f}"
        self._last_action_summary = msg
        return ActionReceipt(request_id=req_id, ok=True, cmd=cmd.cmd, message=msg, clamped=filt.clamped)

    def _exec_arm_twist(self, req_id: str, cmd: ArmTwistCommand) -> ActionReceipt:
        arm = self._arms[cmd.arm]
        side_cn = "左臂" if cmd.arm == "left" else "右臂"
        twist = np.array(
            [
                max(-0.20, min(0.20, cmd.vx)),
                max(-0.20, min(0.20, cmd.vy)),
                max(-0.20, min(0.20, cmd.vz)),
                max(-1.20, min(1.20, cmd.wx)),
                max(-1.20, min(1.20, cmd.wy)),
                max(-1.20, min(1.20, cmd.wz)),
            ],
            dtype=float,
        )
        if float(np.linalg.norm(twist)) < 1e-4:
            self._arm_twists[cmd.arm] = (np.zeros(6, dtype=float), 0.0)
            arm.tcp_vel_base = [0.0] * 6
            return ActionReceipt(request_id=req_id, ok=True, cmd=cmd.cmd, message=f"{side_cn}已停止")

        self._arm_twists[cmd.arm] = (twist, time.monotonic() + cmd.duration_s)
        msg = (
            f"{side_cn}微分 v=({twist[0]*1000:+.0f},{twist[1]*1000:+.0f},{twist[2]*1000:+.0f})mm/s "
            f"w=({twist[3]:+.2f},{twist[4]:+.2f},{twist[5]:+.2f})rad/s"
        )
        self._last_action_summary = msg
        return ActionReceipt(request_id=req_id, ok=True, cmd=cmd.cmd, message=msg)

    def _exec_arm_delta(self, req_id: str, cmd: ArmDeltaCommand) -> ActionReceipt:
        arm = self._arms[cmd.arm]
        other_side = "right" if cmd.arm == "left" else "left"
        other = self._arms[other_side]

        # Divergence guard before integrating next delta
        diverged, div_err = self.safety.check_pose_divergence(self._arm_setpoints[cmd.arm], arm.end_pose)
        if diverged:
            self._arm_setpoints[cmd.arm] = arm.end_pose.model_copy()

        base_pose = self._arm_setpoints[cmd.arm]
        delta_vec = np.array([cmd.dx, cmd.dy, cmd.dz], dtype=float)
        if cmd.frame == "tool":
            rot_cur = R.from_euler("xyz", [base_pose.roll, base_pose.pitch, base_pose.yaw]).as_matrix()
            delta_vec = rot_cur @ delta_vec

        target = Pose6D(
            x=base_pose.x + float(delta_vec[0]),
            y=base_pose.y + float(delta_vec[1]),
            z=base_pose.z + float(delta_vec[2]),
            roll=_wrap_angle(base_pose.roll + cmd.droll),
            pitch=_wrap_angle(base_pose.pitch + cmd.dpitch),
            yaw=_wrap_angle(base_pose.yaw + cmd.dyaw),
        )

        guard = self.safety.guard_arm_target(cmd.arm, arm.end_pose, target, other.end_pose)
        rot_tgt = R.from_euler("xyz", [guard.pose.roll, guard.pose.pitch, guard.pose.yaw]).as_matrix()
        ik = self.kin.ik_bounded(
            np.array([guard.pose.x, guard.pose.y, guard.pose.z]),
            rot_tgt,
            np.asarray(arm.joints_rad, dtype=float),
            self._ori_flex_rad,
        )

        prev = arm.end_pose.model_copy()
        arm.end_pose = guard.pose
        arm.joints_rad = [round(float(v), 4) for v in ik.joints_rad]
        arm.deg_from_down = _pose_deg_from_down(guard.pose)
        arm.warning = guard.warning or ("姿态已按有界松弛求解" if ik.relaxed else None)
        arm.last_delta = ArmDeltaFeedback(
            dx_mm=round((arm.end_pose.x - prev.x) * 1000.0, 1),
            dy_mm=round((arm.end_pose.y - prev.y) * 1000.0, 1),
            dz_mm=round((arm.end_pose.z - prev.z) * 1000.0, 1),
            dyaw_deg=round(math.degrees(_wrap_angle(arm.end_pose.yaw - prev.yaw)), 1),
            note=arm.warning or ("发散重同步" if diverged else "到位"),
        )
        self._arm_setpoints[cmd.arm] = arm.end_pose.model_copy()

        side_cn = "左臂" if cmd.arm == "left" else "右臂"
        msg = (
            f"{side_cn} Δ({arm.last_delta.dx_mm:+.0f}, {arm.last_delta.dy_mm:+.0f}, {arm.last_delta.dz_mm:+.0f})mm"
            + (f" · {guard.warning}" if guard.warning else "")
        )
        self._last_action_summary = msg
        return ActionReceipt(
            request_id=req_id,
            ok=True,
            cmd=cmd.cmd,
            message=msg,
            clamped=guard.clamped,
            details={"last_delta": arm.last_delta.model_dump(), "div_err_m": round(div_err, 4)},
        )

    def _exec_arm_gripper(self, req_id: str, cmd: ArmGripperCommand) -> ActionReceipt:
        arm = self._arms[cmd.arm]
        side_cn = "左爪" if cmd.arm == "left" else "右爪"
        if cmd.action == "open":
            target_w = self._gripper_max_m
            if arm.gripper_width_m >= self._gripper_max_m - 0.003:
                return ActionReceipt(request_id=req_id, ok=True, cmd=cmd.cmd, message=f"{side_cn}已处于张开状态")
        elif cmd.action == "close":
            target_w = 0.012
            if arm.gripper_width_m <= 0.015:
                return ActionReceipt(request_id=req_id, ok=True, cmd=cmd.cmd, message=f"{side_cn}已处于闭合状态")
        else:
            target_w = max(0.0, min(self._gripper_max_m, float(cmd.width_m or 0.0)))

        arm.gripper_width_m = round(target_w, 4)
        arm.gripper_pct = round(target_w / self._gripper_max_m * 100.0, 1)
        self._last_action_summary = f"{side_cn}宽度 -> {arm.gripper_width_m * 1000:.0f}mm ({arm.gripper_pct:.0f}%)"
        return ActionReceipt(request_id=req_id, ok=True, cmd=cmd.cmd, message=self._last_action_summary)

    def _exec_arm_preset(self, req_id: str, cmd: ArmPresetCommand) -> ActionReceipt:
        sides = ("left", "right") if cmd.arm == "both" else (cmd.arm,)
        for side in sides:
            arm = self._arms[side]
            y_sign = 1.0 if side == "left" else -1.0
            if cmd.preset == "home":
                j1 = 0.55 if side == "left" else -0.55
                q_target = np.array([j1, 1.45, -1.25, 0.0, 0.0, 0.0], dtype=float)
                p_fk, r_fk = self.kin.fk(q_target)
                rx, ry, rz = R.from_matrix(r_fk).as_euler("xyz")
                pose = Pose6D(
                    x=round(float(p_fk[0]), 4),
                    y=round(float(p_fk[1]), 4),
                    z=round(float(p_fk[2]), 4),
                    roll=round(float(rx), 4),
                    pitch=round(float(ry), 4),
                    yaw=round(float(rz), 4),
                )
            elif cmd.preset == "stow":
                j1 = 0.65 if side == "left" else -0.65
                q_target = np.array([j1, 0.80, -1.10, 0.0, 0.0, 0.0], dtype=float)
                p_fk, r_fk = self.kin.fk(q_target)
                rx, ry, rz = R.from_matrix(r_fk).as_euler("xyz")
                pose = Pose6D(
                    x=round(float(p_fk[0]), 4),
                    y=round(float(p_fk[1]), 4),
                    z=round(float(p_fk[2]), 4),
                    roll=round(float(rx), 4),
                    pitch=round(float(ry), 4),
                    yaw=round(float(rz), 4),
                )
            elif cmd.preset == "top_down":
                pose = Pose6D(x=0.32, y=0.16 * y_sign, z=0.25, roll=math.pi, pitch=0.0, yaw=0.0)
                rot_tgt = R.from_euler("xyz", [pose.roll, pose.pitch, pose.yaw]).as_matrix()
                ik = self.kin.ik_bounded(
                    np.array([pose.x, pose.y, pose.z]),
                    rot_tgt,
                    np.asarray(arm.joints_rad, dtype=float),
                    self._ori_flex_rad,
                )
                q_target = ik.joints_rad
                p_fk, r_fk = self.kin.fk(q_target)
                rx, ry, rz = R.from_matrix(r_fk).as_euler("xyz")
                pose = Pose6D(
                    x=round(float(p_fk[0]), 4),
                    y=round(float(p_fk[1]), 4),
                    z=round(float(p_fk[2]), 4),
                    roll=round(float(rx), 4),
                    pitch=round(float(ry), 4),
                    yaw=round(float(rz), 4),
                )
            else:  # lift_test (+5 cm)
                pose = arm.end_pose.model_copy()
                pose.z = min(0.65, pose.z + 0.05)
                rot_tgt = R.from_euler("xyz", [pose.roll, pose.pitch, pose.yaw]).as_matrix()
                ik = self.kin.ik_bounded(
                    np.array([pose.x, pose.y, pose.z]),
                    rot_tgt,
                    np.asarray(arm.joints_rad, dtype=float),
                    self._ori_flex_rad,
                )
                q_target = ik.joints_rad
                p_fk, r_fk = self.kin.fk(q_target)
                rx, ry, rz = R.from_matrix(r_fk).as_euler("xyz")
                pose = Pose6D(
                    x=round(float(p_fk[0]), 4),
                    y=round(float(p_fk[1]), 4),
                    z=round(float(p_fk[2]), 4),
                    roll=round(float(rx), 4),
                    pitch=round(float(ry), 4),
                    yaw=round(float(rz), 4),
                )

            other = self._arms["right" if side == "left" else "left"]
            guard = self.safety.guard_arm_target(side, arm.end_pose, pose, other.end_pose)
            if not guard.clamped:
                arm.joints_rad = [round(float(v), 4) for v in q_target]
                arm.end_pose = guard.pose
            else:
                arm.end_pose = guard.pose
            arm.tcp_vel_base = [0.0] * 6
            self._arm_twists[side] = (np.zeros(6, dtype=float), 0.0)
            arm.deg_from_down = _pose_deg_from_down(arm.end_pose)
            arm.warning = guard.warning or None
            self._arm_setpoints[side] = arm.end_pose.model_copy()

        self._last_action_summary = f"执行机械臂预设姿态: {cmd.arm} -> {cmd.preset}"
        return ActionReceipt(request_id=req_id, ok=True, cmd=cmd.cmd, message=self._last_action_summary)

    def _exec_lift(self, req_id: str, cmd: LiftCommand) -> ActionReceipt:
        if cmd.mode == "preset" and cmd.preset:
            target = float(self._lift_presets.get(cmd.preset, 0.25))
        elif cmd.mode == "target" and cmd.target_m is not None:
            target = float(cmd.target_m)
        else:
            target = self._lift.height_m + float(cmd.delta_m)

        clamped_target = max(self._lift.min_m, min(self._lift.max_m, target))
        clamped = abs(clamped_target - target) > 1e-5
        self._lift.height_m = round(clamped_target, 3)
        self._last_action_summary = f"升降高度 -> {self._lift.height_m * 100:.1f} cm"
        return ActionReceipt(
            request_id=req_id,
            ok=True,
            cmd=cmd.cmd,
            message=self._last_action_summary,
            clamped=clamped,
        )

    def _exec_nav_goal(self, req_id: str, cmd: NavGoalCommand) -> ActionReceipt:
        waypoints = self._plan_mock_path(cmd.x, cmd.y)
        if not waypoints:
            self._last_action_summary = "目标点不可达或位于障碍物内"
            return ActionReceipt(request_id=req_id, ok=False, cmd=cmd.cmd, message=self._last_action_summary)

        self._robot_mode = "nav"
        self._nav_waypoints = waypoints
        self._nav_goal_yaw = cmd.yaw
        self._nav = NavState(
            status="navigating",
            goal=Pose2D(x=round(cmd.x, 3), y=round(cmd.y, 3), yaw=round(cmd.yaw, 3)),
            goal_label=cmd.label,
            remaining_distance_m=round(math.hypot(cmd.x - self._base.pose.x, cmd.y - self._base.pose.y), 2),
            path_xy_map=[[self._base.pose.x, self._base.pose.y]] + [[p[0], p[1]] for p in waypoints],
        )
        self._last_action_summary = f"开始导航前往 {cmd.label or f'({cmd.x:.2f}, {cmd.y:.2f})'}"
        return ActionReceipt(request_id=req_id, ok=True, cmd=cmd.cmd, message=self._last_action_summary)

    def get_telemetry(self) -> TelemetryFrame:
        with self._lock:
            gap = self.safety.compute_dual_arm_gap(self._arms["left"].end_pose, self._arms["right"].end_pose)
            warnings: list[str] = []
            if self.safety.estop_active:
                warnings.append(f"急停激活: {self.safety.estop_reason}")
            if self.safety.watchdog_tripped:
                warnings.append("通信看门狗触发")
            if gap < self.safety.dual_arm_min_gap_m:
                warnings.append(f"双臂间距仅 {gap*100:.1f}cm")
            if self._lidar.blocked_directions:
                warnings.append(f"近距障碍: {','.join(self._lidar.blocked_directions)}")

            action_state = "ESTOP" if self.safety.estop_active else "READY"
            return TelemetryFrame(
                timestamp_ms=int(time.time() * 1000),
                backend_mode="mock",
                connected=True,
                battery_pct=91.5,
                robot_mode=self._robot_mode,  # type: ignore[arg-type]
                map_version=self._map_version,
                action_state=action_state,  # type: ignore[arg-type]
                last_action_summary=self._last_action_summary,
                base=self._base.model_copy(deep=True),
                lidar=self._lidar.model_copy(deep=True),
                left_arm=self._arms["left"].model_copy(deep=True),
                right_arm=self._arms["right"].model_copy(deep=True),
                lift=self._lift.model_copy(deep=True),
                nav=self._nav.model_copy(deep=True),
                safety=SafetyState(
                    estop_active=self.safety.estop_active,
                    watchdog_tripped=self.safety.watchdog_tripped,
                    dual_arm_gap_m=round(gap, 3),
                    gap_warn=gap < self.safety.dual_arm_min_gap_m,
                    active_warnings=warnings,
                ),
            )

    # Neutral, low-saturation palette (BGR) so mock feeds sit quietly inside the light console.
    _C_WALL = (233, 240, 244)
    _C_FLOOR = (219, 228, 234)
    _C_LINE = (204, 214, 221)
    _C_TABLE = (243, 248, 251)
    _C_TABLE_EDGE = (190, 203, 213)
    _C_INK = (72, 84, 96)
    _C_MUTED = (120, 136, 150)
    _C_FINGER = (168, 180, 190)

    def _render_camera_pair(self, camera_id: str) -> tuple[np.ndarray, np.ndarray]:
        """Render a synthetic 640x480 BGR image and aligned float32 metric depth map."""
        w, h = 640, 480
        aa = cv2.LINE_AA
        font = cv2.FONT_HERSHEY_SIMPLEX
        rgb = np.empty((h, w, 3), dtype=np.uint8)
        depth = np.full((h, w), 2.8, dtype=np.float32)

        if camera_id == "scene":
            horizon = 175
            rgb[:horizon] = self._C_WALL
            rgb[horizon:] = self._C_FLOOR
            shift = int((self._base.pose.yaw * 120) % 80)
            for gx in range(-80, w + 80, 80):
                cv2.line(
                    rgb,
                    (gx + shift, horizon),
                    (int((gx + shift - w / 2) * 2.2 + w / 2), h),
                    self._C_LINE,
                    1,
                    aa,
                )
            depth[:, :] = np.linspace(4.2, 0.55, h, dtype=np.float32)[:, None]

            # Tabletop
            cv2.rectangle(rgb, (90, 240), (550, 440), self._C_TABLE, -1)
            cv2.rectangle(rgb, (90, 240), (550, 440), self._C_TABLE_EDGE, 1, aa)
            depth[240:440, 90:550] = np.linspace(1.15, 0.65, 200, dtype=np.float32)[:, None]

            for obj in self._mock_objects:
                ox = int(w / 2 - obj["y"] * 560)
                oy = int(430 - (obj["x"] - 0.15) * 340)
                cv2.rectangle(rgb, (ox - 22, oy - 22), (ox + 22, oy + 22), obj["color"], -1)
                cv2.putText(rgb, obj["name"], (ox - 28, oy - 31), font, 0.4, self._C_MUTED, 1, aa)
                depth[max(0, oy - 22) : min(h, oy + 22), max(0, ox - 22) : min(w, ox + 22)] = float(
                    max(0.35, obj["x"] + 0.35)
                )

            for side, tag in (("left", "L"), ("right", "R")):
                arm = self._arms[side]
                px = int(max(40, min(w - 40, w / 2 - arm.end_pose.y * 560)))
                py = int(max(90, min(h - 30, 420 - arm.end_pose.z * 480)))
                jaw = int(10 + arm.gripper_pct * 0.2)
                cv2.circle(rgb, (px, py), 6, self._C_INK, -1, aa)
                cv2.line(rgb, (px - jaw, py + 10), (px - jaw, py + 24), self._C_INK, 2, aa)
                cv2.line(rgb, (px + jaw, py + 10), (px + jaw, py + 24), self._C_INK, 2, aa)
                cv2.putText(rgb, tag, (px - 4, py - 13), font, 0.42, self._C_INK, 1, aa)

            caption = (
                f"scene   x {self._base.pose.x:+.2f}   y {self._base.pose.y:+.2f}   "
                f"front {self._lidar.sectors_m[0]:.2f} m   lift {self._lift.height_m * 100:.0f} cm"
            )
        else:
            side = "left" if camera_id == "left_wrist" else "right"
            arm = self._arms[side]
            rgb[:, :] = (228, 236, 241)
            table_dist = max(0.08, arm.end_pose.z)
            depth[:, :] = float(table_dist)
            for gx in range(0, w, 64):
                cv2.line(rgb, (gx, 0), (gx, h), (216, 226, 232), 1)
            for gy in range(0, h, 64):
                cv2.line(rgb, (0, gy), (w, gy), (216, 226, 232), 1)

            for obj in self._mock_objects:
                dx = obj["x"] - arm.end_pose.x
                dy = obj["y"] - arm.end_pose.y
                px = int(w / 2 - dy * 900)
                py = int(h / 2 - dx * 900)
                if -60 <= px <= w + 60 and -60 <= py <= h + 60:
                    rad = int(max(18, min(70, 14 / max(0.18, table_dist))))
                    cv2.rectangle(rgb, (px - rad, py - rad), (px + rad, py + rad), obj["color"], -1)
                    depth[max(0, py - rad) : min(h, py + rad), max(0, px - rad) : min(w, px + rad)] = float(
                        max(0.05, table_dist - 0.05)
                    )

            jaw_px = int(28 + arm.gripper_pct * 1.1)
            cv2.rectangle(rgb, (w // 2 - jaw_px - 16, h - 84), (w // 2 - jaw_px, h), self._C_FINGER, -1)
            cv2.rectangle(rgb, (w // 2 + jaw_px, h - 84), (w // 2 + jaw_px + 16, h), self._C_FINGER, -1)
            caption = (
                f"{side} wrist   z {arm.end_pose.z * 1000:.0f} mm   grip {arm.gripper_pct:.0f}%"
            )

        cv2.putText(rgb, caption, (16, 26), font, 0.42, self._C_MUTED, 1, aa)

        if self.safety.estop_active:
            cv2.rectangle(rgb, (0, 0), (w, 3), (48, 48, 214), -1)
            cv2.putText(rgb, "E-STOP", (w - 74, 26), font, 0.45, (48, 48, 214), 1, aa)

        return rgb, depth

    def get_camera_jpeg(self, camera_id: str, depth: bool = False) -> bytes:
        if camera_id not in CAMERA_IDS:
            camera_id = "scene"
        with self._lock:
            rgb, depth_m = self._render_camera_pair(camera_id)

        if depth:
            # Grayscale depth: near = dark, far = light. Keeps the console free of rainbow colormaps.
            norm = np.clip((depth_m - 0.1) / 3.5, 0.0, 1.0)
            g = 60.0 + norm * 185.0
            # Warm sepia tint (BGR) instead of pure grayscale
            frame = np.stack([g * 0.86, g * 0.94, g], axis=-1).clip(0, 255).astype(np.uint8)
            cv2.putText(
                frame,
                "depth   near 0.1 m  -  far 3.6 m",
                (16, 26),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.42,
                (30, 30, 30),
                1,
                cv2.LINE_AA,
            )
        else:
            frame = rgb

        ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
        return buf.tobytes() if ok else b""

    def query_depth(self, camera_id: str, u: float, v: float) -> DepthQueryResponse:
        if camera_id not in CAMERA_IDS:
            return DepthQueryResponse(camera_id=camera_id, u=u, v=v, valid=False)
        with self._lock:
            _, depth_m = self._render_camera_pair(camera_id)
        h, w = depth_m.shape
        px = max(0, min(w - 1, int(round(u * (w - 1)))))
        py = max(0, min(h - 1, int(round(v * (h - 1)))))
        d = float(depth_m[py, px])

        cam_cfg = self.config.get("cameras", {}).get(camera_id, {})
        fov_h = math.radians(float(cam_cfg.get("fov_h_deg", 72.0)))
        fx = (w / 2.0) / math.tan(fov_h / 2.0)
        fy = fx
        cx, cy = w / 2.0, h / 2.0
        # Camera frame: +X right, +Y down, +Z forward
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

    def get_map_meta(self) -> OccupancyMapMeta:
        return OccupancyMapMeta(
            width=self._map_w,
            height=self._map_h,
            resolution=self._map_res,
            origin_x=self._origin_x,
            origin_y=self._origin_y,
            version=self._map_version,
        )

    def get_map_png(self) -> bytes:
        return self._map_png_cache

    def engage_estop(self, reason: str = "operator") -> None:
        with self._lock:
            self.safety.engage_estop(reason)
            self._base.vx = self._base.vy = self._base.wz = 0.0
            self._base.steering_mode = "idle"
            self._clear_arm_twists()
            if self._nav.status == "navigating":
                self._nav.status = "canceled"
            self._last_action_summary = f"紧急停止 ({reason})"

    def release_estop(self) -> None:
        with self._lock:
            self.safety.release_estop()
            self._last_action_summary = "急停已解除，系统就绪"
