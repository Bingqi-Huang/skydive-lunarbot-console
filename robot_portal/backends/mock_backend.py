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
from robot_portal.backends.mujoco_sim import MuJoCoCameraRenderer, RobotVisualState, build_visual_state
from robot_portal.kinematics import (
    ForceGripperController,
    FourWheelSteeringKinematics,
    PiperXKinematics,
    WholeRobotCollisionChecker,
    is_gripper_thermal_or_overcurrent_fault,
)
from robot_portal.safety import SafetyGuard
from shared.protocol import (
    ActionReceipt,
    ArmBaseYawCommand,
    ArmDeltaCommand,
    ArmDeltaFeedback,
    ArmGripperCommand,
    ArmPresetCommand,
    ArmState,
    ArmTeleopCommand,
    ArmTwistCommand,
    BaseMoveCommand,
    BaseState,
    CAMERA_IDS,
    CommandEnvelope,
    DepthQueryResponse,
    EStopCommand,
    HeartbeatPing,
    LidarState,
    LiftAxisState,
    LiftCommand,
    LiftState,
    NavCancelCommand,
    NavGoalCommand,
    NavInitialPoseCommand,
    NavState,
    OccupancyMapMeta,
    Pose2D,
    Pose6D,
    RobotModeCommand,
    SafetyState,
    TeleopArmState,
    TeleopState,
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
        self.collision = WholeRobotCollisionChecker(config, self.kin)
        self._wheels = FourWheelSteeringKinematics()
        self._collision_pairs_by_side: dict[str, list[str]] = {"left": [], "right": []}
        self._control_epoch: int = 0
        self._nav_epoch: int = 0
        self._arm_epoch: dict[str, int] = {"left": 0, "right": 0}
        self._control_loop_fault: str | None = None
        teleop_cfg = config.get("teleop", {}) or {}
        self._teleop_sides: set[str] = set()
        self._teleop_state = TeleopState(
            active=False,
            control_source="console",
            leader_host=str(teleop_cfg.get("leader_host", "192.168.1.149")),
            high_follow=bool(teleop_cfg.get("high_follow", True)),
            slow_align=bool(teleop_cfg.get("slow_align", True)),
            leader_online=True,
            left=TeleopArmState(side="left", leader_online=True, leader_hz=10.0),
            right=TeleopArmState(side="right", leader_online=True, leader_hz=10.0),
            summary="控制台控制 · 仿真主臂在线",
        )
        mock_cfg = config.get("mock", {})
        use_mujoco = bool(mock_cfg.get("use_mujoco_cameras", True))
        self._mujoco_renderer: MuJoCoCameraRenderer | None = (
            MuJoCoCameraRenderer(
                min_stream_interval_s=float(mock_cfg.get("camera_min_interval_s", 0.11)),
            )
            if use_mujoco
            else None
        )
        self._lock = threading.RLock()
        self._jpeg_lock = threading.Lock()
        self._jpeg_cache: dict[tuple[str, bool], tuple[RobotVisualState, bytes]] = {}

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
        # Start 0.65 m in front of the central workbench (clear of 0.45 m LiDAR stop limit)
        # so onboard 3D cameras immediately see the workbench & tabletop objects on launch.
        self._robot_mode: str = "mapping"
        self._base = BaseState(pose=Pose2D(x=-1.25, y=0.10, yaw=0.0), steering_mode="idle")
        self._vel_cmd_expire_mono: float = 0.0
        self._nav = NavState(status="idle")
        self._nav_waypoints: list[tuple[float, float]] = []
        self._nav_goal_yaw: float = 0.0
        self._lidar = LidarState()

        # --- Lift & Dual PiperX Arm State ---
        # Start at 0.00 m (mechanical bottom zero after boot auto-rezero) to match real hardware 1:1.
        lift_cfg = config.get("lift", {})
        self._lift_presets = lift_cfg.get("presets", {"travel": 0.0, "table": 0.30, "high": 0.60})
        lift_min = float(lift_cfg.get("min_height_m", 0.0))
        lift_max = float(lift_cfg.get("max_height_m", 0.69))
        init_h = round(max(lift_min, min(lift_max, float(lift_cfg.get("mock_initial_height_m", lift_min)))), 3)
        self._lift = LiftState(
            height_m=init_h,
            min_m=lift_min,
            max_m=lift_max,
            moving=False,
            online=True,
            initialized=True,
            left=LiftAxisState(
                online=True,
                initialized=True,
                height_m=init_h,
                target_m=init_h,
                moving=False,
                reached=True,
            ),
            right=LiftAxisState(
                online=True,
                initialized=True,
                height_m=init_h,
                target_m=init_h,
                moving=False,
                reached=True,
            ),
            warning=None,
        )

        arms_cfg = config.get("arms", {})
        self._gripper_max_m = float(arms_cfg.get("gripper_max_width_m", 0.10))
        self._gripper_default_force_n = max(0.5, min(3.0, float(arms_cfg.get("gripper_force_n", 1.2))))
        self._gripper_ctrl: dict[str, ForceGripperController] = {
            side: ForceGripperController(
                max_width_m=self._gripper_max_m,
                default_force_n=self._gripper_default_force_n,
                close_speed_mps=float(arms_cfg.get("gripper_close_speed_mps", 0.08)),
                retighten_speed_mps=float(arms_cfg.get("gripper_retighten_speed_mps", 0.025)),
                hold_preload_m=float(arms_cfg.get("gripper_hold_preload_m", 0.002)),
                initial_width_m=0.0,
            )
            for side in ("left", "right")
        }
        # Optional simulated graspable object width (m) per arm for elastic contact force simulation
        self._mock_grasp_obj_width_m: dict[str, float | None] = {"left": None, "right": None}
        self._mock_grasp_stiffness_npm: float = 300.0
        self._ori_flex_rad = math.radians(float(arms_cfg.get("ori_flex_deg", 15.0)))
        self._preset_vel_rad_s = float(arms_cfg.get("preset_max_joint_vel_rad_s", 0.45))
        self._hard_singularity_smin = float(arms_cfg.get("hard_singularity_s_min", 0.025))
        self._arm_trajectories: dict[str, list[np.ndarray]] = {
            "left": [],
            "right": [],
        }
        self._arms: dict[str, ArmState] = {
            "left": self._make_default_arm("left"),
            "right": self._make_default_arm("right"),
        }
        self._arm_setpoints: dict[str, Pose6D] = {
            "left": self._arms["left"].end_pose.model_copy(),
            "right": self._arms["right"].end_pose.model_copy(),
        }
        self._arm_twists: dict[str, tuple[np.ndarray, str, float]] = {
            "left": (np.zeros(6, dtype=float), "base", 0.0),
            "right": (np.zeros(6, dtype=float), "base", 0.0),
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

    def close(self) -> None:
        if self._mujoco_renderer is not None:
            self._mujoco_renderer.close()

    def _visual_state(self) -> RobotVisualState:
        ll, lr = self._current_lift_heights()
        return build_visual_state(
            base_x=self._base.pose.x,
            base_y=self._base.pose.y,
            base_yaw=self._base.pose.yaw,
            wheel_steering_rad=self._base.wheel_steering_rad,
            wheel_spin_rad=self._base.wheel_spin_rad,
            left_lift_m=ll,
            right_lift_m=lr,
            left_q=self._arms["left"].joints_rad,
            right_q=self._arms["right"].joints_rad,
            left_gripper_m=self._arms["left"].gripper_width_m,
            right_gripper_m=self._arms["right"].gripper_width_m,
            estop_active=self.safety.estop_active,
        )

    @staticmethod
    def _format_collision_pairs(violations: list[str], worst_pair: tuple[str, str], fallback: str = "") -> list[str]:
        if violations:
            return list(dict.fromkeys(violations[:3]))
        if worst_pair[0] and worst_pair[1]:
            return [f"{worst_pair[0]} ↔ {worst_pair[1]}"]
        return [fallback] if fallback else []

    def _make_default_arm(self, side: str) -> ArmState:
        q0 = self.kin.get_preset_joints(side, "fold")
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
        manip = self.kin.manipulability(q0)
        return ArmState(
            side=side,  # type: ignore[arg-type]
            enabled=True,
            joints_rad=[round(float(v), 4) for v in q0],
            end_pose=pose,
            tcp_vel_base=[0.0] * 6,
            gripper_width_m=0.0,
            gripper_pct=0.0,
            gripper_force_n=0.0,
            gripper_force_threshold_n=self._gripper_default_force_n,
            gripper_state="closed_empty",
            gripper_fault=None,
            deg_from_down=_pose_deg_from_down(pose),
            posture_state=self.kin.classify_posture(q0),
            manipulability=round(manip.w_pos, 5),
            min_singular_value=round(manip.s_min, 4),
            collision_blocked=False,
        )

    def _current_lift_heights(self) -> tuple[float, float]:
        ll = self._lift.left.height_m if self._lift.left is not None else self._lift.height_m
        lr = self._lift.right.height_m if self._lift.right is not None else self._lift.height_m
        return float(ll), float(lr)

    @property
    def control_loop_fault(self) -> str | None:
        with self._lock:
            return self._control_loop_fault

    def latch_control_loop_fault(self, reason: str) -> None:
        with self._lock:
            self._control_loop_fault = str(reason)
        self.engage_estop(f"control_loop_fault: {reason}")

    def _can_move_locked(self) -> tuple[bool, str]:
        if self._control_loop_fault is not None:
            return False, f"控制循环故障已锁定，拒绝执行运动指令: {self._control_loop_fault}"
        return self.safety.can_move()

    def _update_arm_kin_metrics(self, side: str, q_arr: np.ndarray) -> None:
        arm = self._arms[side]
        manip = self.kin.manipulability(q_arr)
        arm.manipulability = round(manip.w_pos, 5)
        arm.min_singular_value = round(manip.s_min, 4)
        arm.posture_state = self.kin.classify_posture(
            q_arr, transitioning=bool(self._arm_trajectories[side])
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
            self._arm_twists[side] = (np.zeros(6, dtype=float), "base", 0.0)
            self._arm_trajectories[side].clear()
            self._arms[side].tcp_vel_base = [0.0] * 6
            self._arms[side].posture_state = self.kin.classify_posture(
                self._arms[side].joints_rad, transitioning=False
            )

    def _step_arm_trajectory(self, side: str) -> bool:
        """Advance an active smooth cosine joint trajectory by one 20 Hz tick."""
        traj = self._arm_trajectories[side]
        if not traj:
            return False

        arm = self._arms[side]
        other_side = "right" if side == "left" else "left"
        q_next = traj.pop(0)
        ll, lr = self._current_lift_heights()
        gl = self._arms["left"].gripper_width_m
        gr = self._arms["right"].gripper_width_m
        q_other = np.asarray(self._arms[other_side].joints_rad, dtype=float)
        ql, qr = (q_next, q_other) if side == "left" else (q_other, q_next)

        col = self.collision.check_configuration(ql, qr, ll, lr, gl, gr, active_side=side)
        if col.colliding:
            traj.clear()
            arm.collision_blocked = True
            arm.ik_status = "rejected_collision"
            arm.tcp_vel_base = [0.0] * 6
            arm.warning = f"平滑轨迹实时碰撞拦截: {col.reason}"
            self._collision_pairs_by_side[side] = self._format_collision_pairs(
                col.violations, col.worst_pair, col.reason
            )
            self._update_arm_kin_metrics(side, np.asarray(arm.joints_rad, dtype=float))
            return True

        pos, rot = self.kin.fk(q_next)
        rx, ry, rz = R.from_matrix(rot).as_euler("xyz")
        next_pose = Pose6D(
            x=round(float(pos[0]), 4),
            y=round(float(pos[1]), 4),
            z=round(float(pos[2]), 4),
            roll=round(float(rx), 4),
            pitch=round(float(ry), 4),
            yaw=round(float(rz), 4),
        )
        arm.joints_rad = [round(float(v), 4) for v in q_next]
        arm.end_pose = next_pose
        arm.deg_from_down = _pose_deg_from_down(next_pose)
        arm.tcp_vel_base = [0.0] * 6
        arm.collision_blocked = False
        arm.ik_status = "ok"
        arm.warning = None
        self._collision_pairs_by_side[side] = []
        self._arm_setpoints[side] = next_pose.model_copy()
        self._update_arm_kin_metrics(side, q_next)
        return True

    def _step_arm_differential(self, side: str, dt: float, now: float) -> None:
        arm = self._arms[side]
        twist_cmd, frame, expire_mono = self._arm_twists[side]
        if now >= expire_mono or float(np.linalg.norm(twist_cmd)) <= 1e-6:
            arm.tcp_vel_base = [0.0] * 6
            return

        q_cur = np.asarray(arm.joints_rad, dtype=float)
        _, rot_cur = self.kin.fk(q_cur)
        twist = self.kin.twist_to_base(twist_cmd, rot_cur, frame)  # type: ignore[arg-type]

        other_side = "right" if side == "left" else "left"
        other = self._arms[other_side]
        ll, lr = self._current_lift_heights()
        cur = arm.end_pose
        cand = Pose6D(
            x=cur.x + float(twist[0]) * dt,
            y=cur.y + float(twist[1]) * dt,
            z=cur.z + float(twist[2]) * dt,
            roll=_wrap_angle(cur.roll + float(twist[3]) * dt),
            pitch=_wrap_angle(cur.pitch + float(twist[4]) * dt),
            yaw=_wrap_angle(cur.yaw + float(twist[5]) * dt),
        )
        guard = self.safety.guard_arm_target(side, cur, cand, other.end_pose, lift_left_m=ll, lift_right_m=lr)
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
            arm.collision_blocked = guard.gap_warn
            arm.ik_status = "rejected_collision" if guard.gap_warn else "limit"
            if guard.gap_warn:
                self._collision_pairs_by_side[side] = [guard.warning or "双臂间距过近"]
            arm.warning = guard.warning or arm.warning
            return

        m_cur = self.kin.manipulability(q_cur)
        diff = self.kin.step_differential_ik(q_cur, eff_twist, dt)
        m_next = self.kin.manipulability(diff.joints_rad)

        if (m_cur.s_min < self._hard_singularity_smin and m_next.s_min <= m_cur.s_min) or (
            m_next.s_min < self._hard_singularity_smin and m_next.s_min < m_cur.s_min
        ):
            arm.tcp_vel_base = [0.0] * 6
            arm.ik_status = "singularity"
            arm.warning = f"接近硬奇异位形 (σ_min={m_next.s_min:.3f})，已暂停运动"
            return

        q_other = np.asarray(other.joints_rad, dtype=float)
        gl = self._arms["left"].gripper_width_m
        gr = self._arms["right"].gripper_width_m
        ql_cur, qr_cur = (q_cur, q_other) if side == "left" else (q_other, q_cur)
        ql_nxt, qr_nxt = (diff.joints_rad, q_other) if side == "left" else (q_other, diff.joints_rad)
        col_cur = self.collision.check_configuration(ql_cur, qr_cur, ll, lr, gl, gr, active_side=side)
        col_nxt = self.collision.check_configuration(ql_nxt, qr_nxt, ll, lr, gl, gr, active_side=side)
        if col_nxt.colliding and col_nxt.min_clearance_m <= col_cur.min_clearance_m + 1e-4:
            arm.tcp_vel_base = [0.0] * 6
            arm.collision_blocked = True
            arm.ik_status = "rejected_collision"
            arm.warning = f"自碰撞防护拦截: {col_nxt.reason}"
            self._collision_pairs_by_side[side] = self._format_collision_pairs(
                col_nxt.violations, col_nxt.worst_pair, col_nxt.reason
            )
            return

        rx, ry, rz = R.from_matrix(diff.rot_achieved).as_euler("xyz")
        next_pose = Pose6D(
            x=round(float(diff.pos_achieved[0]), 4),
            y=round(float(diff.pos_achieved[1]), 4),
            z=round(float(diff.pos_achieved[2]), 4),
            roll=round(float(rx), 4),
            pitch=round(float(ry), 4),
            yaw=round(float(rz), 4),
        )
        post_guard = self.safety.guard_arm_target(
            side, cur, next_pose, other.end_pose, lift_left_m=ll, lift_right_m=lr
        )

        warnings = [w for w in (guard.warning, post_guard.warning) if w]
        if diff.singularity_damped:
            warnings.append("接近奇异位形，已启用阻尼减速")
        if diff.limit_clamped:
            warnings.append("已达关节限位")

        if post_guard.clamped:
            # Post-IK step would violate z_floor, workspace, or dual-arm gap; hold current joints
            arm.tcp_vel_base = [0.0] * 6
            arm.collision_blocked = post_guard.gap_warn
            arm.ik_status = "rejected_collision" if post_guard.gap_warn else "limit"
            if post_guard.gap_warn:
                self._collision_pairs_by_side[side] = [post_guard.warning or "双臂间距过近"]
            arm.warning = "；".join(dict.fromkeys(warnings)) or None
            return

        arm.joints_rad = [round(float(v), 4) for v in diff.joints_rad]
        arm.end_pose = next_pose
        arm.deg_from_down = _pose_deg_from_down(next_pose)
        arm.tcp_vel_base = [round(float(v), 4) for v in eff_twist]
        arm.collision_blocked = False
        arm.ik_status = (
            "singularity"
            if diff.singularity_damped
            else ("limit" if diff.limit_clamped else "ok")
        )
        self._collision_pairs_by_side[side] = []
        arm.warning = "；".join(dict.fromkeys(warnings)) or None
        self._update_arm_kin_metrics(side, diff.joints_rad)
        arm.last_delta = ArmDeltaFeedback(
            dx_mm=round((next_pose.x - cur.x) * 1000.0, 1),
            dy_mm=round((next_pose.y - cur.y) * 1000.0, 1),
            dz_mm=round((next_pose.z - cur.z) * 1000.0, 1),
            dyaw_deg=round(math.degrees(_wrap_angle(next_pose.yaw - cur.yaw)), 1),
            note=arm.warning or ("指尖系微分跟踪" if frame == "tool" else "微分运动学跟踪"),
        )
        self._arm_setpoints[side] = next_pose.model_copy()

    def _sync_wheel_kinematics(self, dt: float) -> None:
        wstate = self._wheels.step(self._base.vx, self._base.vy, self._base.wz, dt)
        self._base.wheel_steering_rad = wstate.steering_rad
        self._base.wheel_spin_rad = wstate.spin_rad

    def step(self, dt: float) -> None:
        with self._lock:
            self._frame_seq += 1
            now = time.monotonic()
            if self.safety.check_watchdog(now):
                self._control_epoch += 1
                self._nav_epoch += 1
                self._base.vx = self._base.vy = self._base.wz = 0.0
                self._base.steering_mode = "idle"
                self._clear_arm_twists()
                for side in ("left", "right"):
                    self._gripper_ctrl[side].halt_on_estop(self._arms[side].gripper_width_m)
                    self._arms[side].gripper_state = self._gripper_ctrl[side].state
                if self._nav.status == "navigating":
                    self._nav.status = "canceled"
                self._last_action_summary = "看门狗超时，已自动急停"

            if self.safety.estop_active or self.safety.watchdog_tripped:
                self._base.vx = self._base.vy = self._base.wz = 0.0
                self._base.steering_mode = "idle"
                self._clear_arm_twists()
                self._sync_wheel_kinematics(dt)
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

            self._sync_wheel_kinematics(dt)

            # 2. Smooth trajectories or continuous differential kinematics + force gripper loop
            for side in ("left", "right"):
                if not self._step_arm_trajectory(side):
                    self._step_arm_differential(side, dt, now)
                self._step_mock_gripper(side, dt)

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
        p = envelope.payload
        req_id = envelope.request_id

        # Arm preset & base-yaw planning & trajectory collision pre-check run off-lock so 20 Hz step() never stalls
        if isinstance(p, ArmPresetCommand):
            with self._lock:
                sides = ("left", "right") if p.arm == "both" else (p.arm,)
                if any(s in self._teleop_sides for s in sides):
                    return ActionReceipt(
                        request_id=req_id,
                        ok=False,
                        cmd=p.cmd,
                        message="当前为主臂遥操控制模式，请先切回控制台再操作网页端机械臂",
                        clamped=True,
                    )
            return self._exec_arm_preset(req_id, p)
        if isinstance(p, ArmBaseYawCommand):
            with self._lock:
                if p.arm in self._teleop_sides:
                    return ActionReceipt(
                        request_id=req_id,
                        ok=False,
                        cmd=p.cmd,
                        message="当前为主臂遥操控制模式，请先切回控制台再操作网页端机械臂",
                        clamped=True,
                    )
            return self._exec_arm_base_yaw(req_id, p)

        with self._lock:
            if isinstance(p, HeartbeatPing):
                self.safety.register_client_activity()
                return ActionReceipt(request_id=req_id, ok=True, cmd=p.cmd, message="pong")

            if isinstance(p, EStopCommand):
                if p.engage:
                    res = self.engage_estop(p.reason)
                    return ActionReceipt(request_id=req_id, ok=True, cmd=p.cmd, message="急停已生效", details=res)
                if not self.release_estop():
                    fault_reason = self._control_loop_fault or "未知故障"
                    return ActionReceipt(
                        request_id=req_id,
                        ok=False,
                        cmd=p.cmd,
                        message=f"控制循环故障锁定，无法解除急停: {fault_reason}",
                    )
                return ActionReceipt(request_id=req_id, ok=True, cmd=p.cmd, message="急停已解除")

            if isinstance(p, NavCancelCommand):
                self._nav_epoch += 1
                self._nav.status = "canceled"
                self._nav_waypoints.clear()
                self._nav.path_xy_map = []
                self._last_action_summary = "已取消自主导航"
                return ActionReceipt(request_id=req_id, ok=True, cmd=p.cmd, message=self._last_action_summary)

            self.safety.register_client_activity()

            if isinstance(p, RobotModeCommand):
                self._robot_mode = p.mode
                self._nav.mapping_active = p.mode == "mapping"
                if p.map_name:
                    self._nav.active_map_name = p.map_name
                self._last_action_summary = f"切换机器人模式 -> {p.mode}"
                return ActionReceipt(request_id=req_id, ok=True, cmd=p.cmd, message=self._last_action_summary)

            if isinstance(p, NavInitialPoseCommand):
                self._base.pose = Pose2D(x=round(p.x, 4), y=round(p.y, 4), yaw=round(p.yaw, 4))
                self._nav.localization_lost = False
                self._update_lidar()
                self._last_action_summary = f"已设置初始位姿 ({p.x:.2f}, {p.y:.2f})"
                return ActionReceipt(request_id=req_id, ok=True, cmd=p.cmd, message=self._last_action_summary)

            if isinstance(p, LiftCommand) and p.mode == "stop":
                return self._exec_lift(req_id, p)

            ok, reason = self._can_move_locked()
            if not ok:
                return ActionReceipt(request_id=req_id, ok=False, cmd=p.cmd, message=reason)

            if isinstance(p, BaseMoveCommand):
                return self._exec_base_move(req_id, p)
            if isinstance(p, ArmTeleopCommand):
                return self._exec_arm_teleop(req_id, p)
            if isinstance(p, ArmTwistCommand):
                if p.arm in self._teleop_sides:
                    return ActionReceipt(
                        request_id=req_id,
                        ok=False,
                        cmd=p.cmd,
                        message="当前为主臂遥操控制模式，请先切回控制台再操作网页端机械臂",
                        clamped=True,
                    )
                return self._exec_arm_twist(req_id, p)
            if isinstance(p, ArmDeltaCommand):
                if p.arm in self._teleop_sides:
                    return ActionReceipt(
                        request_id=req_id,
                        ok=False,
                        cmd=p.cmd,
                        message="当前为主臂遥操控制模式，请先切回控制台再操作网页端机械臂",
                        clamped=True,
                    )
                return self._exec_arm_delta(req_id, p)
            if isinstance(p, ArmGripperCommand):
                if p.arm in self._teleop_sides:
                    return ActionReceipt(
                        request_id=req_id,
                        ok=False,
                        cmd=p.cmd,
                        message="当前为主臂遥操控制模式，请先切回控制台再操作网页端机械臂",
                        clamped=True,
                    )
                return self._exec_arm_gripper(req_id, p)
            if isinstance(p, LiftCommand):
                return self._exec_lift(req_id, p)
            if isinstance(p, NavGoalCommand):
                return self._exec_nav_goal(req_id, p)

            return ActionReceipt(request_id=req_id, ok=False, cmd="unknown", message="未知指令")

    def _exec_base_move(self, req_id: str, cmd: BaseMoveCommand) -> ActionReceipt:
        is_zero = abs(cmd.vx) < 1e-4 and abs(cmd.vy) < 1e-4 and abs(cmd.wz) < 1e-4
        if is_zero:
            self._base.vx = self._base.vy = self._base.wz = 0.0
            self._base.steering_mode = "idle"
            self._vel_cmd_expire_mono = 0.0
            return ActionReceipt(request_id=req_id, ok=True, cmd=cmd.cmd, message="底盘已停止")

        # Cancel active autonomous nav on manual override
        self._nav_epoch += 1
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
        self._arm_epoch[cmd.arm] += 1
        self._arm_trajectories[cmd.arm].clear()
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
            self._arm_twists[cmd.arm] = (np.zeros(6, dtype=float), "base", 0.0)
            arm.tcp_vel_base = [0.0] * 6
            self._update_arm_kin_metrics(cmd.arm, np.asarray(arm.joints_rad, dtype=float))
            return ActionReceipt(request_id=req_id, ok=True, cmd=cmd.cmd, message=f"{side_cn}已停止")

        self._arm_twists[cmd.arm] = (twist, cmd.frame, time.monotonic() + cmd.duration_s)
        frame_tag = "Tool" if cmd.frame == "tool" else "Base"
        msg = (
            f"{side_cn}[{frame_tag}]微分 v=({twist[0]*1000:+.0f},{twist[1]*1000:+.0f},{twist[2]*1000:+.0f})mm/s "
            f"w=({twist[3]:+.2f},{twist[4]:+.2f},{twist[5]:+.2f})rad/s"
        )
        self._last_action_summary = msg
        return ActionReceipt(request_id=req_id, ok=True, cmd=cmd.cmd, message=msg)

    def _exec_arm_delta(self, req_id: str, cmd: ArmDeltaCommand) -> ActionReceipt:
        arm = self._arms[cmd.arm]
        other_side = "right" if cmd.arm == "left" else "left"
        other = self._arms[other_side]
        self._arm_epoch[cmd.arm] += 1
        self._arm_trajectories[cmd.arm].clear()
        self._arm_twists[cmd.arm] = (np.zeros(6, dtype=float), "base", 0.0)
        arm.tcp_vel_base = [0.0] * 6

        # Divergence guard before integrating next delta
        diverged, div_err = self.safety.check_pose_divergence(self._arm_setpoints[cmd.arm], arm.end_pose)
        if diverged:
            self._arm_setpoints[cmd.arm] = arm.end_pose.model_copy()

        base_pose = self._arm_setpoints[cmd.arm]
        rot_cur = R.from_euler("xyz", [base_pose.roll, base_pose.pitch, base_pose.yaw]).as_matrix()
        pos_tgt, rot_tgt = self.kin.apply_pose_delta(
            np.array([base_pose.x, base_pose.y, base_pose.z], dtype=float),
            rot_cur,
            np.array([cmd.dx, cmd.dy, cmd.dz], dtype=float),
            np.array([cmd.droll, cmd.dpitch, cmd.dyaw], dtype=float),
            cmd.frame,
        )
        rx_t, ry_t, rz_t = R.from_matrix(rot_tgt).as_euler("xyz")

        target = Pose6D(
            x=float(pos_tgt[0]),
            y=float(pos_tgt[1]),
            z=float(pos_tgt[2]),
            roll=float(rx_t),
            pitch=float(ry_t),
            yaw=float(rz_t),
        )

        raw_reach = float(np.linalg.norm(np.array([target.x, target.y, target.z - 0.123], dtype=float)))
        if raw_reach > 0.78:
            msg = f"IK 无解或超出可达范围 (目标距肩 {raw_reach*100:.1f}cm)，已拒绝运动"
            arm.ik_status = "rejected_ik"
            arm.warning = msg
            self._last_action_summary = msg
            return ActionReceipt(
                request_id=req_id,
                ok=False,
                cmd=cmd.cmd,
                message=msg,
                clamped=True,
                details={"ik_converged": False, "raw_reach_m": round(raw_reach, 4)},
            )

        ll, lr = self._current_lift_heights()
        guard = self.safety.guard_arm_target(
            cmd.arm, arm.end_pose, target, other.end_pose, lift_left_m=ll, lift_right_m=lr
        )
        if guard.gap_warn and guard.pose == arm.end_pose:
            arm.collision_blocked = True
            arm.ik_status = "rejected_collision"
            arm.warning = guard.warning or "双臂间距过近，已拒绝运动"
            self._collision_pairs_by_side[cmd.arm] = [arm.warning]
            self._last_action_summary = arm.warning
            return ActionReceipt(
                request_id=req_id,
                ok=False,
                cmd=cmd.cmd,
                message=arm.warning,
                clamped=True,
                details={"collision_blocked": True, "dual_arm_gap_m": round(guard.dual_arm_gap_m, 4)},
            )

        rot_guarded = R.from_euler("xyz", [guard.pose.roll, guard.pose.pitch, guard.pose.yaw]).as_matrix()
        ik = self.kin.ik_bounded(
            np.array([guard.pose.x, guard.pose.y, guard.pose.z]),
            rot_guarded,
            np.asarray(arm.joints_rad, dtype=float),
            self._ori_flex_rad,
        )
        if not ik.converged:
            msg = f"IK 无解或超出可达范围 (位置误差 {ik.pos_err_m*1000:.1f}mm)，已拒绝运动"
            arm.ik_status = "rejected_ik"
            arm.warning = msg
            self._last_action_summary = msg
            return ActionReceipt(
                request_id=req_id,
                ok=False,
                cmd=cmd.cmd,
                message=msg,
                clamped=True,
                details={
                    "ik_converged": False,
                    "pos_err_m": round(ik.pos_err_m, 4),
                    "ori_err_rad": round(ik.ori_err_rad, 4),
                },
            )

        q_other = np.asarray(other.joints_rad, dtype=float)
        gl = self._arms["left"].gripper_width_m
        gr = self._arms["right"].gripper_width_m
        ql, qr = (ik.joints_rad, q_other) if cmd.arm == "left" else (q_other, ik.joints_rad)
        col = self.collision.check_configuration(ql, qr, ll, lr, gl, gr, active_side=cmd.arm)
        if col.colliding:
            msg = f"自碰撞防护拦截: {col.reason}"
            arm.collision_blocked = True
            arm.ik_status = "rejected_collision"
            arm.warning = msg
            self._collision_pairs_by_side[cmd.arm] = self._format_collision_pairs(
                col.violations, col.worst_pair, col.reason
            )
            self._last_action_summary = msg
            return ActionReceipt(
                request_id=req_id,
                ok=False,
                cmd=cmd.cmd,
                message=msg,
                clamped=True,
                details={
                    "collision_blocked": True,
                    "worst_pair": list(col.worst_pair),
                    "min_clearance_m": col.min_clearance_m,
                },
            )

        p_fk, r_fk = self.kin.fk(ik.joints_rad)
        rx_a, ry_a, rz_a = R.from_matrix(r_fk).as_euler("xyz")
        achieved_pose = Pose6D(
            x=round(float(p_fk[0]), 4),
            y=round(float(p_fk[1]), 4),
            z=round(float(p_fk[2]), 4),
            roll=round(float(rx_a), 4),
            pitch=round(float(ry_a), 4),
            yaw=round(float(rz_a), 4),
        )

        prev = arm.end_pose.model_copy()
        arm.end_pose = achieved_pose
        arm.joints_rad = [round(float(v), 4) for v in ik.joints_rad]
        arm.deg_from_down = _pose_deg_from_down(achieved_pose)
        arm.collision_blocked = False
        arm.ik_status = "relaxed" if ik.relaxed else "ok"
        self._collision_pairs_by_side[cmd.arm] = []
        arm.warning = guard.warning or ("姿态已按有界松弛求解" if ik.relaxed else None)
        self._update_arm_kin_metrics(cmd.arm, ik.joints_rad)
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

    def set_mock_grasp_object_width(self, side: str, width_m: float | None) -> None:
        """Inject or clear a simulated graspable object width (m) inside the given gripper."""
        with self._lock:
            self._mock_grasp_obj_width_m[side] = None if width_m is None else max(0.0, float(width_m))

    def _effective_mock_object_width(self, side: str) -> float | None:
        override = self._mock_grasp_obj_width_m.get(side)
        if override is not None:
            return override
        # Auto-detect proximity to mock workbench objects in robot body frame
        arm = self._arms[side]
        ll, lr = self._current_lift_heights()
        mount = self.collision.mount_left if side == "left" else self.collision.mount_right
        lift_z = ll if side == "left" else lr
        tcp_x = float(mount[0]) + arm.end_pose.x
        tcp_y = float(mount[1]) + arm.end_pose.y
        tcp_z = float(mount[2]) + lift_z + arm.end_pose.z
        for obj in self._mock_objects:
            # Workbench sits near x ≈ 0.35..0.55 m in body frame at table height
            dist = math.hypot(tcp_x - (obj["x"] + 0.35), tcp_y - obj["y"])
            if dist < 0.14 and abs(tcp_z - 0.55) < 0.35:
                return 0.045
        return None

    def _step_mock_gripper(self, side: str, dt: float) -> None:
        arm = self._arms[side]
        ctrl = self._gripper_ctrl[side]
        obj_w = self._effective_mock_object_width(side)
        k = self._mock_grasp_stiffness_npm

        # Update simulated jaw width & elastic contact force from the current command
        cmd_w = ctrl.cmd_width_m
        cmd_f = ctrl.cmd_force_n
        if obj_w is not None and cmd_w < obj_w:
            # Equilibrium where elastic contact force k*(obj_w - w) meets hardware force cap cmd_f
            min_phys_w = max(0.0, obj_w - (cmd_f / k))
            target_phys_w = max(cmd_w, min_phys_w)
            max_step = 0.12 * dt
            dw = max(-max_step, min(max_step, target_phys_w - arm.gripper_width_m))
            new_w = max(0.0, min(self._gripper_max_m, arm.gripper_width_m + dw))
            new_f = min(cmd_f, k * max(0.0, obj_w - new_w))
        else:
            max_step = 0.12 * dt
            dw = max(-max_step, min(max_step, cmd_w - arm.gripper_width_m))
            new_w = max(0.0, min(self._gripper_max_m, arm.gripper_width_m + dw))
            new_f = 0.0

        arm.gripper_width_m = round(new_w, 4)
        arm.gripper_pct = round(arm.gripper_width_m / max(1e-6, self._gripper_max_m) * 100.0, 1)
        arm.gripper_force_n = round(new_f, 3)

        gout = ctrl.step(dt, arm.gripper_width_m, arm.gripper_force_n, arm.gripper_fault or "")
        arm.gripper_state = gout.state
        arm.gripper_force_threshold_n = gout.force_threshold_n
        if gout.note:
            side_cn = "左爪" if side == "left" else "右爪"
            self._last_action_summary = f"{side_cn}: {gout.note}"

    def _exec_arm_gripper(self, req_id: str, cmd: ArmGripperCommand) -> ActionReceipt:
        arm = self._arms[cmd.arm]
        ctrl = self._gripper_ctrl[cmd.arm]
        side_cn = "左爪" if cmd.arm == "left" else "右爪"

        if cmd.action == "open":
            out = ctrl.command_open(force_n=cmd.force_n)
            arm.gripper_width_m = round(out.cmd_width_m, 4)
            arm.gripper_pct = round(out.cmd_width_m / max(1e-6, self._gripper_max_m) * 100.0, 1)
            arm.gripper_force_n = 0.0
            arm.gripper_state = out.state
            arm.gripper_force_threshold_n = out.force_threshold_n
            self._last_action_summary = f"{side_cn}已张开 ({arm.gripper_width_m * 1000:.0f}mm)"
            return ActionReceipt(
                request_id=req_id,
                ok=True,
                cmd=cmd.cmd,
                message=self._last_action_summary,
                details={"gripper_state": out.state, "force_threshold_n": out.force_threshold_n},
            )

        if cmd.action == "close":
            fault_txt = str(arm.gripper_fault or "")
            out = ctrl.command_close(
                measured_width_m=arm.gripper_width_m,
                measured_force_n=arm.gripper_force_n,
                force_n=cmd.force_n,
                fault_text=fault_txt,
            )
            arm.gripper_state = out.state
            arm.gripper_force_threshold_n = out.force_threshold_n
            if is_gripper_thermal_or_overcurrent_fault(fault_txt):
                self._last_action_summary = f"{side_cn}硬件保护告警({fault_txt})，已拒绝高力度闭合"
                return ActionReceipt(
                    request_id=req_id,
                    ok=False,
                    cmd=cmd.cmd,
                    message=self._last_action_summary,
                    clamped=True,
                )
            self._last_action_summary = f"{side_cn}{out.note or '力反馈闭合中'}"
            return ActionReceipt(
                request_id=req_id,
                ok=True,
                cmd=cmd.cmd,
                message=self._last_action_summary,
                details={
                    "gripper_state": out.state,
                    "force_threshold_n": out.force_threshold_n,
                    "cmd_width_m": out.cmd_width_m,
                },
            )

        target_w = max(0.0, min(self._gripper_max_m, float(cmd.width_m or 0.0)))
        fault_txt = str(arm.gripper_fault or "")
        out = ctrl.command_set_width(
            target_w,
            force_n=cmd.force_n,
            measured_width_m=arm.gripper_width_m,
            fault_text=fault_txt,
        )
        if is_gripper_thermal_or_overcurrent_fault(fault_txt) and target_w < self._gripper_max_m - 0.003:
            arm.gripper_state = out.state
            arm.gripper_force_threshold_n = out.force_threshold_n
            self._last_action_summary = f"{side_cn}硬件保护告警({fault_txt})，已拒绝高力度设定"
            return ActionReceipt(
                request_id=req_id,
                ok=False,
                cmd=cmd.cmd,
                message=self._last_action_summary,
                clamped=True,
            )
        arm.gripper_width_m = round(out.cmd_width_m, 4)
        arm.gripper_pct = round(out.cmd_width_m / max(1e-6, self._gripper_max_m) * 100.0, 1)
        arm.gripper_state = out.state
        arm.gripper_force_threshold_n = out.force_threshold_n
        self._last_action_summary = f"{side_cn}宽度 -> {arm.gripper_width_m * 1000:.0f}mm ({arm.gripper_pct:.0f}%)"
        return ActionReceipt(
            request_id=req_id,
            ok=True,
            cmd=cmd.cmd,
            message=self._last_action_summary,
            details={"gripper_state": out.state, "force_threshold_n": out.force_threshold_n},
        )

    def _exec_arm_preset(self, req_id: str, cmd: ArmPresetCommand) -> ActionReceipt:
        sides = ("left", "right") if cmd.arm == "both" else (cmd.arm,)
        with self._lock:
            self.safety.register_client_activity()
            ok_move, reason = self._can_move_locked()
            if not ok_move:
                return ActionReceipt(request_id=req_id, ok=False, cmd=cmd.cmd, message=reason)
            epoch = self._control_epoch
            for s in sides:
                self._arm_epoch[s] += 1
            arm_epochs = {s: self._arm_epoch[s] for s in sides}
            ll, lr = self._current_lift_heights()
            gl = float(self._arms["left"].gripper_width_m)
            gr = float(self._arms["right"].gripper_width_m)
            q_snap = {
                "left": np.asarray(self._arms["left"].joints_rad, dtype=float).copy(),
                "right": np.asarray(self._arms["right"].joints_rad, dtype=float).copy(),
            }
            cur_z_snap = {side: float(self._arms[side].end_pose.z) for side in sides}
            bounds_snap = {
                side: {
                    "z_floor_m": float(self.safety.arm_bounds[side]["z_floor_m"]),
                    "min": list(self.safety.arm_bounds[side]["min"]),
                    "max": list(self.safety.arm_bounds[side]["max"]),
                }
                for side in sides
            }
            ori_flex_rad = self._ori_flex_rad
            preset_vel_rad_s = self._preset_vel_rad_s

        # Phase 2: plan trajectories & run z_floor / workspace / whole-robot CAD collision checks OFF-LOCK
        trajs: dict[str, list[np.ndarray]] = {}
        for side in sides:
            q_cur = q_snap[side]
            if cmd.preset == "lift_test":
                pos_cur, rot_cur = self.kin.fk(q_cur)
                target_pos = pos_cur.copy()
                target_pos[2] = min(0.70, float(target_pos[2]) + 0.05)
                ik = self.kin.ik_bounded(target_pos, rot_cur, q_cur, ori_flex_rad)
                if not ik.converged:
                    msg = f"试提 5 cm IK 无解 (误差 {ik.pos_err_m*1000:.1f}mm)，已拒绝运动"
                    with self._lock:
                        if self._control_epoch == epoch:
                            self._arms[side].ik_status = "rejected_ik"
                            self._arms[side].warning = msg
                            self._last_action_summary = msg
                    return ActionReceipt(request_id=req_id, ok=False, cmd=cmd.cmd, message=msg, clamped=True)
                q_target = ik.joints_rad
            else:
                q_target = self.kin.get_preset_joints(side, cmd.preset, q_current=q_cur)

            if cmd.preset in ("fold", "stow") and abs(float(q_cur[0])) > 0.55:
                q_mid = q_cur.copy()
                q_mid[0] = float(self.kin.get_preset_joints(side, "ready")[0])
                seg1 = self.kin.plan_joint_trajectory(q_cur, q_mid, max_joint_vel_rad_s=preset_vel_rad_s, dt=0.05)
                seg2 = self.kin.plan_joint_trajectory(q_mid, q_target, max_joint_vel_rad_s=preset_vel_rad_s, dt=0.05)
                trajs[side] = seg1 + seg2
            else:
                trajs[side] = self.kin.plan_joint_trajectory(
                    q_cur, q_target, max_joint_vel_rad_s=preset_vel_rad_s, dt=0.05
                )

        # Validate EVERY waypoint against z_floor_m & workspace bounds before accepting execution
        for side in sides:
            bounds = bounds_snap[side]
            z_floor = bounds["z_floor_m"]
            ws_min = bounds["min"]
            ws_max = bounds["max"]
            cur_z = cur_z_snap[side]
            for idx, q_wp in enumerate(trajs[side]):
                pos_wp, _ = self.kin.fk(q_wp)
                x_w, y_w, z_w = float(pos_wp[0]), float(pos_wp[1]), float(pos_wp[2])
                if z_w < z_floor - 1e-4 and (idx == len(trajs[side]) - 1 or z_w < cur_z - 1e-4):
                    msg = (
                        f"预设姿态 ({cmd.preset}) 触及安全底面 z_floor "
                        f"({z_w * 100:.1f} cm < {z_floor * 100:.1f} cm)，已拒绝"
                    )
                    with self._lock:
                        if self._control_epoch == epoch:
                            self._arms[side].ik_status = "limit"
                            self._arms[side].warning = msg
                            self._last_action_summary = msg
                    return ActionReceipt(
                        request_id=req_id,
                        ok=False,
                        cmd=cmd.cmd,
                        message=msg,
                        clamped=True,
                        details={"z_floor_blocked": True, "failed_waypoint_idx": idx},
                    )
                if (
                    x_w < ws_min[0] - 1e-3
                    or x_w > ws_max[0] + 1e-3
                    or y_w < ws_min[1] - 1e-3
                    or y_w > ws_max[1] + 1e-3
                    or z_w > ws_max[2] + 1e-3
                ):
                    msg = f"预设姿态 ({cmd.preset}) 超出工作空间包络，已拒绝"
                    with self._lock:
                        if self._control_epoch == epoch:
                            self._arms[side].ik_status = "limit"
                            self._arms[side].warning = msg
                            self._last_action_summary = msg
                    return ActionReceipt(
                        request_id=req_id,
                        ok=False,
                        cmd=cmd.cmd,
                        message=msg,
                        clamped=True,
                        details={"workspace_blocked": True, "failed_waypoint_idx": idx},
                    )

        if len(sides) == 2:
            col = self.collision.check_dual_trajectory(trajs["left"], trajs["right"], ll, lr, gl, gr)
        else:
            s = sides[0]
            other_s = "right" if s == "left" else "left"
            col = self.collision.check_trajectory(s, trajs[s], q_snap[other_s], ll, lr, gl, gr)

        if col.colliding:
            msg = f"预设轨迹碰撞拦截 ({cmd.preset}): {col.reason}"
            pairs = self._format_collision_pairs(col.violations, col.worst_pair, col.reason)
            with self._lock:
                if self._control_epoch == epoch:
                    for side in sides:
                        self._arms[side].collision_blocked = True
                        self._arms[side].ik_status = "rejected_collision"
                        self._arms[side].warning = msg
                        self._collision_pairs_by_side[side] = list(pairs)
                    self._last_action_summary = msg
            return ActionReceipt(
                request_id=req_id,
                ok=False,
                cmd=cmd.cmd,
                message=msg,
                clamped=True,
                details={
                    "collision_blocked": True,
                    "failed_waypoint_idx": col.failed_waypoint_idx,
                    "worst_pair": list(col.worst_pair),
                },
            )

        # Phase 3: re-acquire lock, re-verify safety epoch & kinematic state consistency, then commit
        with self._lock:
            if (
                self.safety.estop_active
                or self.safety.watchdog_tripped
                or self._control_loop_fault is not None
                or self._control_epoch != epoch
                or any(self._arm_epoch[s] != arm_epochs[s] for s in sides)
            ):
                msg = "机械臂预设规划期间触发急停/停止/新指令，已取消旧规划"
                self._last_action_summary = msg
                return ActionReceipt(
                    request_id=req_id,
                    ok=False,
                    cmd=cmd.cmd,
                    message=msg,
                    clamped=True,
                    details={"plan_invalidated": True},
                )

            ll_now, lr_now = self._current_lift_heights()
            lift_shifted = abs(ll - ll_now) >= 0.015 or abs(lr - lr_now) >= 0.015
            joints_shifted = any(
                float(np.max(np.abs(np.asarray(self._arms[s].joints_rad, dtype=float) - q_snap[s]))) >= 0.08
                for s in ("left", "right")
            )
            if lift_shifted or joints_shifted:
                msg = "机械臂预设规划期间位姿或升降高度已变化，已取消旧规划，请重试"
                self._last_action_summary = msg
                return ActionReceipt(
                    request_id=req_id,
                    ok=False,
                    cmd=cmd.cmd,
                    message=msg,
                    clamped=True,
                    details={
                        "plan_stale": True,
                        "lift_shifted": lift_shifted,
                        "joints_shifted": joints_shifted,
                    },
                )

            for side in sides:
                arm = self._arms[side]
                self._arm_twists[side] = (np.zeros(6, dtype=float), "base", 0.0)
                self._arm_trajectories[side] = list(trajs[side])
                arm.tcp_vel_base = [0.0] * 6
                arm.collision_blocked = False
                arm.ik_status = "ok"
                arm.warning = None
                self._collision_pairs_by_side[side] = []
                if cmd.preset in ("fold", "stow"):
                    gout = self._gripper_ctrl[side].command_set_width(0.0)
                    arm.gripper_width_m = 0.0
                    arm.gripper_pct = 0.0
                    arm.gripper_force_n = 0.0
                    arm.gripper_state = gout.state
                if len(self._arm_trajectories[side]) <= 1:
                    self._step_arm_trajectory(side)
                else:
                    arm.posture_state = "transitioning"

            self._last_action_summary = f"平滑执行机械臂预设姿态: {cmd.arm} -> {cmd.preset}"
            return ActionReceipt(
                request_id=req_id,
                ok=True,
                cmd=cmd.cmd,
                message=self._last_action_summary,
                details={
                    "waypoints": {s: len(trajs[s]) for s in sides},
                    "max_joint_vel_rad_s": preset_vel_rad_s,
                },
            )

    def _exec_arm_base_yaw(self, req_id: str, cmd: ArmBaseYawCommand) -> ActionReceipt:
        side = cmd.arm
        other_side = "right" if side == "left" else "left"
        side_cn = "左臂" if side == "left" else "右臂"
        with self._lock:
            self.safety.register_client_activity()
            ok_move, reason = self._can_move_locked()
            if not ok_move:
                return ActionReceipt(request_id=req_id, ok=False, cmd=cmd.cmd, message=reason)
            epoch = self._control_epoch
            self._arm_epoch[side] += 1
            arm_epoch = self._arm_epoch[side]
            ll, lr = self._current_lift_heights()
            gl = float(self._arms["left"].gripper_width_m)
            gr = float(self._arms["right"].gripper_width_m)
            q_cur = np.asarray(self._arms[side].joints_rad, dtype=float).copy()
            q_other = np.asarray(self._arms[other_side].joints_rad, dtype=float).copy()
            was_folded = self._arms[side].posture_state == "folded"
            preset_vel_rad_s = self._preset_vel_rad_s

        raw_j1 = (
            math.radians(float(cmd.target_deg))
            if cmd.target_deg is not None
            else float(q_cur[0]) + math.radians(float(cmd.delta_deg))
        )
        q_target = q_cur.copy()
        q_target[0] = raw_j1
        q_target = self.kin.clamp_joints(q_target)
        clamped_j1 = abs(float(q_target[0]) - raw_j1) > 1e-4

        traj = self.kin.plan_joint_trajectory(q_cur, q_target, max_joint_vel_rad_s=preset_vel_rad_s, dt=0.05)
        col = self.collision.check_trajectory(side, traj, q_other, ll, lr, gl, gr, q_start=q_cur)
        if col.colliding:
            hint = "（请先展开工作位再旋转基座）" if was_folded else ""
            msg = f"{side_cn}基座旋转碰撞拦截{hint}: {col.reason}"
            pairs = self._format_collision_pairs(col.violations, col.worst_pair, col.reason)
            with self._lock:
                if self._control_epoch == epoch:
                    self._arms[side].collision_blocked = True
                    self._arms[side].ik_status = "rejected_collision"
                    self._arms[side].warning = msg
                    self._collision_pairs_by_side[side] = list(pairs)
                    self._last_action_summary = msg
            return ActionReceipt(
                request_id=req_id,
                ok=False,
                cmd=cmd.cmd,
                message=msg,
                clamped=True,
                details={
                    "collision_blocked": True,
                    "failed_waypoint_idx": col.failed_waypoint_idx,
                    "worst_pair": list(col.worst_pair),
                },
            )

        with self._lock:
            if self.safety.estop_active or self._control_epoch != epoch or self._arm_epoch[side] != arm_epoch:
                msg = "基座旋转规划期间触发急停或新指令，已取消"
                self._last_action_summary = msg
                return ActionReceipt(request_id=req_id, ok=False, cmd=cmd.cmd, message=msg, clamped=True)
            arm = self._arms[side]
            self._arm_twists[side] = (np.zeros(6, dtype=float), "base", 0.0)
            self._arm_trajectories[side] = list(traj)
            arm.tcp_vel_base = [0.0] * 6
            arm.collision_blocked = False
            arm.ik_status = "ok"
            arm.warning = None
            self._collision_pairs_by_side[side] = []
            if len(self._arm_trajectories[side]) <= 1:
                self._step_arm_trajectory(side)
            else:
                arm.posture_state = "transitioning"
            tgt_deg = math.degrees(float(q_target[0]))
            lim_note = "（已达 J1 机械限位 ±149.5°）" if clamped_j1 else ""
            msg = f"{side_cn}基座平滑旋转 -> J1={tgt_deg:+.0f}°{lim_note}"
            self._last_action_summary = msg

        return ActionReceipt(
            request_id=req_id,
            ok=True,
            cmd=cmd.cmd,
            message=msg,
            clamped=clamped_j1,
            details={"target_j1_deg": round(math.degrees(float(q_target[0])), 1), "steps": len(traj)},
        )

    def _exec_lift(self, req_id: str, cmd: LiftCommand) -> ActionReceipt:
        assert self._lift.left is not None and self._lift.right is not None
        axes = {"left": self._lift.left, "right": self._lift.right}
        sides = ("left", "right") if cmd.side == "both" else (cmd.side,)
        side_label = {"both": "双升降柱", "left": "左升降柱", "right": "右升降柱"}[cmd.side]

        if cmd.mode == "stop":
            for s in sides:
                ax = axes[s]
                ax.moving = False
                ax.target_m = ax.height_m
                ax.reached = True
            self._lift.moving = self._lift.left.moving or self._lift.right.moving
            self._last_action_summary = f"已停止{side_label}"
            return ActionReceipt(request_id=req_id, ok=True, cmd=cmd.cmd, message=self._last_action_summary)

        ll = float(self._lift.left.height_m)
        lr = float(self._lift.right.height_m)
        if cmd.mode == "rezero":
            raw_l = self._lift.min_m if "left" in sides else ll
            raw_r = self._lift.min_m if "right" in sides else lr
        elif cmd.mode == "preset" and cmd.preset:
            pval = float(self._lift_presets.get(cmd.preset, 0.30))
            raw_l = pval if "left" in sides else ll
            raw_r = pval if "right" in sides else lr
        elif cmd.mode == "target" and cmd.target_m is not None:
            tval = float(cmd.target_m)
            raw_l = tval if "left" in sides else ll
            raw_r = tval if "right" in sides else lr
        else:
            raw_l = (ll + float(cmd.delta_m)) if "left" in sides else ll
            raw_r = (lr + float(cmd.delta_m)) if "right" in sides else lr

        target_l = round(max(self._lift.min_m, min(self._lift.max_m, raw_l)), 3)
        target_r = round(max(self._lift.min_m, min(self._lift.max_m, raw_r)), 3)
        clamped = abs(target_l - raw_l) > 1e-5 or abs(target_r - raw_r) > 1e-5

        col = self.collision.check_lift_trajectory(
            self._arms["left"].joints_rad,
            self._arms["right"].joints_rad,
            ll,
            target_l,
            lr,
            target_r,
            self._arms["left"].gripper_width_m,
            self._arms["right"].gripper_width_m,
        )
        if col.colliding:
            msg = f"升降路径碰撞拦截: {col.reason}"
            pairs = self._format_collision_pairs(col.violations, col.worst_pair, col.reason)
            self._collision_pairs_by_side["left"] = list(pairs)
            self._collision_pairs_by_side["right"] = list(pairs)
            self._lift.warning = msg
            self._last_action_summary = msg
            return ActionReceipt(
                request_id=req_id,
                ok=False,
                cmd=cmd.cmd,
                message=msg,
                clamped=True,
                details={
                    "collision_blocked": True,
                    "failed_waypoint_idx": col.failed_waypoint_idx,
                    "worst_pair": list(col.worst_pair),
                },
            )

        if cmd.mode == "rezero":
            for s, t_h in (("left", target_l), ("right", target_r)):
                if s not in sides:
                    continue
                ax = axes[s]
                ax.height_m = t_h
                ax.target_m = t_h
                ax.initialized = True
                ax.moving = False
                ax.reached = True
                ax.fault = False
                ax.fault_text = ""
            self._lift.height_m = round((self._lift.left.height_m + self._lift.right.height_m) / 2.0, 4)
            self._lift.initialized = self._lift.left.initialized and self._lift.right.initialized
            self._lift.moving = self._lift.left.moving or self._lift.right.moving
            self._lift.warning = None
            self._collision_pairs_by_side["left"] = []
            self._collision_pairs_by_side["right"] = []
            self._last_action_summary = f"已执行{side_label}回零 ({self._lift.min_m * 100:.1f} cm)"
            return ActionReceipt(request_id=req_id, ok=True, cmd=cmd.cmd, message=self._last_action_summary)

        for s, t_h in (("left", target_l), ("right", target_r)):
            if s not in sides:
                continue
            ax = axes[s]
            ax.height_m = t_h
            ax.target_m = t_h
            ax.moving = False
            ax.reached = True
        self._lift.height_m = round((self._lift.left.height_m + self._lift.right.height_m) / 2.0, 4)
        self._lift.moving = False
        self._lift.warning = None
        self._collision_pairs_by_side["left"] = []
        self._collision_pairs_by_side["right"] = []
        suffix = "（已限幅）" if clamped else ""
        if cmd.side == "both" and abs(target_l - target_r) >= 1e-4:
            self._last_action_summary = f"左柱->{target_l * 100:.1f}cm / 右柱->{target_r * 100:.1f}cm{suffix}"
        else:
            disp_h = target_l if cmd.side in ("left", "both") else target_r
            self._last_action_summary = f"{side_label} -> {disp_h * 100:.1f} cm{suffix}"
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
            ll, lr = self._current_lift_heights()
            gap = self.collision.compute_dual_arm_tcp_gap(
                self._arms["left"].joints_rad,
                self._arms["right"].joints_rad,
                lift_left_m=ll,
                lift_right_m=lr,
            )
            warnings: list[str] = []
            if self._control_loop_fault is not None:
                warnings.append(f"控制循环故障锁定: {self._control_loop_fault}")
            if self.safety.estop_active:
                warnings.append(f"急停激活: {self.safety.estop_reason}")
            if self.safety.watchdog_tripped:
                warnings.append("通信看门狗触发")
            if gap < self.safety.dual_arm_min_gap_m:
                warnings.append(f"双臂间距仅 {gap*100:.1f}cm")
            for side, label in (("left", "左臂"), ("right", "右臂")):
                if self._arms[side].collision_blocked and self._arms[side].warning:
                    warnings.append(f"{label}: {self._arms[side].warning}")
            if self._lidar.blocked_directions:
                warnings.append(f"近距障碍: {','.join(self._lidar.blocked_directions)}")

            collision_pairs = list(
                dict.fromkeys(self._collision_pairs_by_side["left"] + self._collision_pairs_by_side["right"])
            )
            self_col_active = bool(
                collision_pairs
                or self._arms["left"].collision_blocked
                or self._arms["right"].collision_blocked
                or self._arms["left"].ik_status == "rejected_collision"
                or self._arms["right"].ik_status == "rejected_collision"
            )
            ik_err_active = any(
                self._arms[s].ik_status == "rejected_ik" for s in ("left", "right")
            )
            if ik_err_active:
                warnings.append("机械臂 IK 不可达/超限已拒绝")

            any_traj = bool(self._arm_trajectories["left"] or self._arm_trajectories["right"])
            action_state = "ESTOP" if self.safety.estop_active else ("BUSY" if any_traj else "READY")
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
                    self_collision_active=self_col_active,
                    collision_pairs=collision_pairs,
                    ik_error_active=ik_err_active,
                    active_warnings=warnings,
                ),
                teleop=self._teleop_state.model_copy(deep=True),
            )

    def _exec_arm_teleop(self, req_id: str, cmd: ArmTeleopCommand) -> ActionReceipt:
        if cmd.enable:
            sides = ("left", "right") if cmd.arms == "both" else (cmd.arms,)
            self._teleop_sides = set(sides)
            self._clear_arm_twists()
            leader = (cmd.leader_host or self._teleop_state.leader_host).strip() or self._teleop_state.leader_host
            self._teleop_state = TeleopState(
                active=True,
                control_source="teleop",
                leader_host=leader,
                high_follow=cmd.high_follow,
                slow_align=cmd.slow_align,
                leader_online=True,
                left=TeleopArmState(
                    side="left",
                    leader_online=True,
                    phase=("high_follow" if "left" in sides else "idle"),
                    last_message=("高跟随接管中 (仿真)" if "left" in sides else ""),
                ),
                right=TeleopArmState(
                    side="right",
                    leader_online=True,
                    phase=("high_follow" if "right" in sides else "idle"),
                    last_message=("高跟随接管中 (仿真)" if "right" in sides else ""),
                ),
                summary="主臂遥操 · 双臂高跟随中 (仿真)",
            )
            self._last_action_summary = "已切入主臂遥操模式（仿真）"
        else:
            self._teleop_sides.clear()
            self._teleop_state = TeleopState(
                active=False,
                control_source="console",
                leader_host=self._teleop_state.leader_host,
                high_follow=self._teleop_state.high_follow,
                slow_align=self._teleop_state.slow_align,
                leader_online=True,
                left=TeleopArmState(side="left", leader_online=True, leader_hz=10.0),
                right=TeleopArmState(side="right", leader_online=True, leader_hz=10.0),
                summary="控制台控制 · 仿真主臂在线",
            )
            self._last_action_summary = "已切回控制台模式（仿真）"
        return ActionReceipt(
            request_id=req_id,
            ok=True,
            cmd=cmd.cmd,
            message=self._last_action_summary,
            details={"teleop": self._teleop_state.model_dump()},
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

    def _render_synthetic_camera_pair(self, camera_id: str) -> tuple[np.ndarray, np.ndarray]:
        """Render a fallback synthetic 640x480 BGR image and aligned float32 metric depth map."""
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

    def _render_camera_rgb(self, camera_id: str, vstate: RobotVisualState, *, allow_stale: bool = False) -> np.ndarray:
        if self._mujoco_renderer is not None:
            rgb = self._mujoco_renderer.render_rgb(camera_id, vstate, allow_stale=allow_stale)
            if rgb is not None:
                if vstate.estop_active:
                    rgb = rgb.copy()
                    h, w = rgb.shape[:2]
                    cv2.rectangle(rgb, (0, 0), (w, 4), (48, 48, 214), -1)
                    cv2.putText(
                        rgb,
                        "E-STOP",
                        (w - 80, 28),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.5,
                        (48, 48, 214),
                        2,
                        cv2.LINE_AA,
                    )
                return rgb
        with self._lock:
            rgb_syn, _ = self._render_synthetic_camera_pair(camera_id)
            return rgb_syn

    def _render_camera_pair(
        self, camera_id: str, *, allow_stale: bool = False
    ) -> tuple[np.ndarray, np.ndarray]:
        """Render 640x480 BGR + metric depth via MuJoCo 3D cameras (off-lock), with synthetic fallback."""
        with self._lock:
            vstate = self._visual_state()
            estop = self.safety.estop_active

        if self._mujoco_renderer is not None:
            rendered = self._mujoco_renderer.render_camera_pair(
                camera_id, vstate, allow_stale=allow_stale
            )
            if rendered is not None:
                rgb, depth = rendered
                if estop:
                    rgb = rgb.copy()
                    h, w = rgb.shape[:2]
                    cv2.rectangle(rgb, (0, 0), (w, 4), (48, 48, 214), -1)
                    cv2.putText(
                        rgb,
                        "E-STOP",
                        (w - 80, 28),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.5,
                        (48, 48, 214),
                        2,
                        cv2.LINE_AA,
                    )
                return rgb, depth

        with self._lock:
            return self._render_synthetic_camera_pair(camera_id)

    def _encode_camera_jpeg(
        self, camera_id: str, depth: bool = False, *, allow_stale: bool = False
    ) -> bytes:
        if camera_id not in CAMERA_IDS:
            camera_id = "scene"
        with self._lock:
            vstate = self._visual_state()

        cache_key = (camera_id, depth)
        with self._jpeg_lock:
            cached = self._jpeg_cache.get(cache_key)
            if cached is not None and cached[0] == vstate:
                return cached[1]

        if depth:
            from robot_portal.backends.ros_nav_adapter import render_depth_preview_jpeg

            _, depth_m = self._render_camera_pair(camera_id, allow_stale=allow_stale)
            jpg = render_depth_preview_jpeg(depth_m, quality=85)
            if jpg:
                with self._jpeg_lock:
                    self._jpeg_cache[cache_key] = (vstate, jpg)
            return jpg
        else:
            frame = self._render_camera_rgb(camera_id, vstate, allow_stale=allow_stale)

        ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
        jpg = buf.tobytes() if ok else b""
        if jpg:
            with self._jpeg_lock:
                self._jpeg_cache[cache_key] = (vstate, jpg)
        return jpg

    def get_camera_jpeg(self, camera_id: str, depth: bool = False) -> bytes:
        return self._encode_camera_jpeg(camera_id, depth=depth, allow_stale=False)

    def get_stream_camera_jpeg(self, camera_id: str, depth: bool = False) -> bytes:
        return self._encode_camera_jpeg(camera_id, depth=depth, allow_stale=True)

    def query_depth(self, camera_id: str, u: float, v: float) -> DepthQueryResponse:
        if camera_id not in CAMERA_IDS:
            return DepthQueryResponse(camera_id=camera_id, u=u, v=v, valid=False)
        _, depth_m = self._render_camera_pair(camera_id, allow_stale=False)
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

    def engage_estop(self, reason: str = "operator") -> dict[str, Any]:
        with self._lock:
            self._control_epoch += 1
            self._nav_epoch += 1
            self._teleop_sides.clear()
            if self._teleop_state.active:
                self._teleop_state = TeleopState(
                    active=False,
                    control_source="console",
                    leader_host=self._teleop_state.leader_host,
                    high_follow=self._teleop_state.high_follow,
                    slow_align=self._teleop_state.slow_align,
                    leader_online=True,
                    left=TeleopArmState(side="left", leader_online=True, leader_hz=10.0),
                    right=TeleopArmState(side="right", leader_online=True, leader_hz=10.0),
                    summary="控制台控制 · 急停已退出遥操",
                )
            self.safety.engage_estop(reason)
            self._base.vx = self._base.vy = self._base.wz = 0.0
            self._base.steering_mode = "idle"
            self._clear_arm_twists()
            for side in ("left", "right"):
                self._gripper_ctrl[side].halt_on_estop(self._arms[side].gripper_width_m)
                self._arms[side].gripper_state = self._gripper_ctrl[side].state
            self._lift.moving = False
            if self._lift.left is not None:
                self._lift.left.moving = False
            if self._lift.right is not None:
                self._lift.right.moving = False
            if self._nav.status == "navigating":
                self._nav.status = "canceled"
            self._last_action_summary = f"紧急停止 ({reason})"
        return {
            "ok": True,
            "estop_active": True,
            "stop_results": {
                "base": {"ok": True, "message": "mock zero-vel"},
                "nav": {"ok": True, "message": "mock nav canceled"},
                "arms": {"ok": True, "message": "mock arms stopped"},
                "lift": {"ok": True, "message": "mock lift stopped"},
            },
            "errors": [],
        }

    def release_estop(self) -> bool:
        with self._lock:
            if self._control_loop_fault is not None:
                self._last_action_summary = (
                    f"控制循环故障锁定，无法解除急停: {self._control_loop_fault}"
                )
                return False
            self.safety.release_estop()
            self._last_action_summary = "急停已解除，系统就绪"
            return True
