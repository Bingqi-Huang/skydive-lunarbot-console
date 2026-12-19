"""Real-robot backend sharing identical SafetyGuard, kinematics & protocol with MockRobotBackend."""

from __future__ import annotations

import math
import threading
import time
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation as R

from robot_portal.backends.base import RobotBackend
from robot_portal.backends.piperx_adapter import PiperXHardwareAdapter
from robot_portal.backends.ros_nav_adapter import RosNavAdapter
from robot_portal.kinematics import (
    FourWheelSteeringKinematics,
    PiperXKinematics,
    WholeBodyCollisionChecker,
)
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
    rot = R.from_euler("xyz", [pose.roll, pose.pitch, pose.yaw]).as_matrix()
    tool_z = rot[:, 2]
    cos_val = max(-1.0, min(1.0, float(np.dot(tool_z, np.array([0.0, 0.0, -1.0])))))
    return round(math.degrees(math.acos(cos_val)), 1)


def _pose_from_fk(pos: np.ndarray, rot: np.ndarray) -> Pose6D:
    rx, ry, rz = R.from_matrix(rot).as_euler("xyz")
    return Pose6D(
        x=round(float(pos[0]), 4),
        y=round(float(pos[1]), 4),
        z=round(float(pos[2]), 4),
        roll=round(float(rx), 4),
        pitch=round(float(ry), 4),
        yaw=round(float(rz), 4),
    )


class RealRobotBackend(RobotBackend):
    """Real AgileX Ranger Mini + Lift + Dual PiperX backend implementing RobotBackend."""

    def __init__(
        self,
        config: dict[str, Any],
        ros_adapter: RosNavAdapter | None = None,
        arm_adapter: PiperXHardwareAdapter | None = None,
    ) -> None:
        self.config = config
        self.safety = SafetyGuard(config)
        self.kin = PiperXKinematics.from_config(config)
        self._wheel_kin = FourWheelSteeringKinematics()
        self._collision = WholeBodyCollisionChecker()
        self._collision_pairs: list[str] = []
        self.ros = ros_adapter or RosNavAdapter(config)
        self.arms_hw = arm_adapter or PiperXHardwareAdapter(config, ros_adapter=self.ros)
        self._lock = threading.RLock()

        lift_cfg = config.get("lift", {})
        arms_cfg = config.get("arms", {})
        self._lift_presets = lift_cfg.get("presets", {"travel": 0.05, "table": 0.30, "high": 0.45})
        self._lift = LiftState(
            height_m=float(self._lift_presets.get("table", 0.30)),
            min_m=float(lift_cfg.get("min_height_m", 0.0)),
            max_m=float(lift_cfg.get("max_height_m", 0.5)),
        )

        self._gripper_max_m = float(arms_cfg.get("gripper_max_width_m", 0.10))
        self._ori_flex_rad = math.radians(float(arms_cfg.get("ori_flex_deg", 15.0)))
        self._motion_backend = str(arms_cfg.get("motion_backend", "joint_stream")).lower()

        self._robot_mode: str = "mapping"
        self._base = BaseState(pose=Pose2D(), steering_mode="idle")
        self._vel_cmd_expire_mono: float = 0.0
        self._base_manual_active: bool = False
        self._estop_zero_sent: bool = False
        self._nav = NavState(status="idle")
        self._nav_goal_sent_mono: float = 0.0
        self._lidar = LidarState()

        self._arms: dict[str, ArmState] = {
            "left": self._make_default_arm("left"),
            "right": self._make_default_arm("right"),
        }
        self._arm_q_cmd: dict[str, np.ndarray] = {
            side: np.asarray(self._arms[side].joints_rad, dtype=float) for side in ("left", "right")
        }
        self._arm_setpoints: dict[str, Pose6D] = {
            side: self._arms[side].end_pose.model_copy() for side in ("left", "right")
        }
        self._arm_twists: dict[str, tuple[np.ndarray, float]] = {
            "left": (np.zeros(6, dtype=float), 0.0),
            "right": (np.zeros(6, dtype=float), 0.0),
        }

        self._last_action_summary = "真机后端待连接"

    def _make_default_arm(self, side: str) -> ArmState:
        j1 = 0.55 if side == "left" else -0.55
        # Piper-X uses Yaw(J1)-Pitch(J2-4)-Yaw(J5)-Roll(J6); J5=0 keeps left/right mirror-symmetric.
        q0 = np.array([j1, 1.45, -1.25, 0.0, 0.0, 0.0], dtype=float)
        pos, rot = self.kin.fk(q0)
        pose = _pose_from_fk(pos, rot)
        return ArmState(
            side=side,  # type: ignore[arg-type]
            enabled=False,
            joints_rad=[round(float(v), 4) for v in q0],
            end_pose=pose,
            tcp_vel_base=[0.0] * 6,
            gripper_width_m=min(0.07, self._gripper_max_m),
            gripper_pct=round(min(0.07, self._gripper_max_m) / max(1e-6, self._gripper_max_m) * 100.0, 1),
            deg_from_down=_pose_deg_from_down(pose),
        )

    def start(self) -> None:
        with self._lock:
            self.ros.connect()
            self.arms_hw.connect()
            self._sync_from_hardware(reset_setpoints=True)
            self._last_action_summary = "真机后端已连接就绪"

    def close(self) -> None:
        with self._lock:
            self._vel_cmd_expire_mono = 0.0
            self._base.vx = self._base.vy = self._base.wz = 0.0
            self._base.steering_mode = "idle"
            self._base_manual_active = False
            self._clear_arm_twists()
            try:
                self.ros.publish_cmd_vel(0.0, 0.0, 0.0)
            except Exception:
                pass
            self.arms_hw.close()
            self.ros.close()

    def _sync_lidar_from_ros(self) -> None:
        sectors, scan_pts = self.ros.get_lidar_state()
        self._lidar = LidarState(
            sectors_m=sectors,
            blocked_directions=self.safety.blocked_sectors(sectors),
            scan_xy_map=scan_pts,
        )

    def _sync_from_hardware(self, reset_setpoints: bool = False) -> None:
        self._base.pose = self.ros.get_base_pose()
        self._sync_lidar_from_ros()
        self._lift.height_m = self.arms_hw.read_lift_height_m()

        for side in ("left", "right"):
            snap = self.arms_hw.read_arm_state(side)
            arm = self._arms[side]
            q_arr = np.asarray(snap.joints_rad[:6], dtype=float)
            arm.enabled = snap.enabled
            arm.joints_rad = [round(float(v), 4) for v in q_arr]
            if snap.measured_end_pose is not None and self._motion_backend == "endpose":
                pose = snap.measured_end_pose
            else:
                pos, rot = self.kin.fk(q_arr)
                pose = _pose_from_fk(pos, rot)
            arm.end_pose = pose
            arm.deg_from_down = _pose_deg_from_down(pose)
            arm.gripper_width_m = round(max(0.0, min(self._gripper_max_m, snap.gripper_width_m)), 4)
            arm.gripper_pct = round(arm.gripper_width_m / max(1e-6, self._gripper_max_m) * 100.0, 1)
            if reset_setpoints:
                self._arm_q_cmd[side] = q_arr.copy()
                self._arm_setpoints[side] = pose.model_copy()

    def _clear_arm_twists(self) -> None:
        for side in ("left", "right"):
            self._arm_twists[side] = (np.zeros(6, dtype=float), 0.0)
            self._arms[side].tcp_vel_base = [0.0] * 6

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

    def _step_arm_differential(self, side: str, dt: float, now: float) -> None:
        arm = self._arms[side]
        twist, expire_mono = self._arm_twists[side]
        if now >= expire_mono or float(np.linalg.norm(twist)) <= 1e-6:
            arm.tcp_vel_base = [0.0] * 6
            return

        diverged, _ = self.safety.check_pose_divergence(self._arm_setpoints[side], arm.end_pose)
        if diverged:
            self._arm_setpoints[side] = arm.end_pose.model_copy()
            self._arm_q_cmd[side] = np.asarray(arm.joints_rad, dtype=float)

        other = self._arms["right" if side == "left" else "left"]
        cur = self._arm_setpoints[side]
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
            arm.ik_status = "limit"
            arm.warning = guard.warning or arm.warning
            return

        q_cur = self._arm_q_cmd[side]
        diff = self.kin.step_differential_ik(q_cur, eff_twist, dt)
        if diff.rejected:
            arm.tcp_vel_base = [0.0] * 6
            arm.ik_status = "rejected_ik"
            arm.warning = diff.reject_reason or "微分 IK 求解失败，已拒绝下发真机"
            return

        col = self._collision.check_motion(
            side=side,
            q_start=q_cur,
            q_end=diff.joints_rad,
            other_q=other.joints_rad,
            lift_height_m=self._lift.height_m,
            left_gripper_m=self._arms["left"].gripper_width_m,
            right_gripper_m=self._arms["right"].gripper_width_m,
            steps=3,
            steering_rad=self._base.wheel_steering_rad,
        )
        if col.in_collision:
            arm.tcp_vel_base = [0.0] * 6
            arm.ik_status = "rejected_collision"
            arm.warning = f"整机自碰撞已拦截：{col.summary}"
            self._collision_pairs = col.colliding_pairs
            return

        next_pose = _pose_from_fk(diff.pos_achieved, diff.rot_achieved)
        post_guard = self.safety.guard_arm_target(side, cur, next_pose, other.end_pose)

        warnings = [w for w in (guard.warning, post_guard.warning) if w]
        if diverged:
            warnings.append("位姿偏差过大，已重新同步")
        if diff.singularity_damped:
            warnings.append("接近奇异位形，已启用阻尼减速")
        if diff.limit_clamped:
            warnings.append("已达关节限位")

        if post_guard.clamped:
            arm.tcp_vel_base = [0.0] * 6
            arm.ik_status = "limit"
            arm.warning = "；".join(dict.fromkeys(warnings)) or None
            return

        speed_ratio = min(1.0, max(0.25, float(np.max(np.abs(diff.dq_rad_s))) / 1.5))
        if self._motion_backend == "endpose":
            self.arms_hw.send_end_pose_target(side, next_pose, speed_ratio=speed_ratio)
        else:
            self.arms_hw.send_joint_target(side, diff.joints_rad.tolist(), speed_ratio=speed_ratio)

        self._arm_q_cmd[side] = diff.joints_rad.copy()
        self._arm_setpoints[side] = next_pose.model_copy()
        arm.tcp_vel_base = [round(float(v), 4) for v in eff_twist]
        arm.ik_status = "singularity" if diff.singularity_damped else ("limit" if diff.limit_clamped else "ok")
        arm.warning = "；".join(dict.fromkeys(warnings)) or None
        if other.ik_status != "rejected_collision":
            self._collision_pairs = []
        arm.last_delta = ArmDeltaFeedback(
            dx_mm=round((next_pose.x - cur.x) * 1000.0, 1),
            dy_mm=round((next_pose.y - cur.y) * 1000.0, 1),
            dz_mm=round((next_pose.z - cur.z) * 1000.0, 1),
            dyaw_deg=round(math.degrees(_wrap_angle(next_pose.yaw - cur.yaw)), 1),
            note=arm.warning or "真机微分跟踪",
        )

    def _update_nav_progress(self, now: float) -> None:
        if self._nav.status != "navigating" or self._nav.goal is None:
            return
        path = self.ros.get_nav_path()
        if path:
            self._nav.path_xy_map = path
            rem = math.hypot(path[0][0] - self._base.pose.x, path[0][1] - self._base.pose.y)
            for i in range(len(path) - 1):
                rem += math.hypot(path[i + 1][0] - path[i][0], path[i + 1][1] - path[i][1])
            self._nav.remaining_distance_m = round(rem, 2)
        else:
            self._nav.remaining_distance_m = round(
                math.hypot(self._nav.goal.x - self._base.pose.x, self._nav.goal.y - self._base.pose.y), 2
            )

        dist_to_goal = math.hypot(self._nav.goal.x - self._base.pose.x, self._nav.goal.y - self._base.pose.y)
        if dist_to_goal < 0.15 and (now - self._nav_goal_sent_mono) > 0.2:
            self._nav.status = "arrived"
            self._nav.remaining_distance_m = 0.0
            self._nav.path_xy_map = []
            self._last_action_summary = f"已到达导航目标 {self._nav.goal_label or ''}".strip()

    def step(self, dt: float) -> None:
        with self._lock:
            now = time.monotonic()
            self._sync_from_hardware(reset_setpoints=False)

            if self.safety.check_watchdog(now):
                self._vel_cmd_expire_mono = 0.0
                self._base.vx = self._base.vy = self._base.wz = 0.0
                self._base.steering_mode = "idle"
                self._base_manual_active = False
                self._clear_arm_twists()
                self.ros.publish_cmd_vel(0.0, 0.0, 0.0)
                if self._nav.status == "navigating":
                    self._nav.status = "canceled"
                    self.ros.cancel_nav()
                self.arms_hw.stop_all()
                self._last_action_summary = "看门狗超时，真机已自动急停"

            if self.safety.estop_active:
                self._base.vx = self._base.vy = self._base.wz = 0.0
                self._base.steering_mode = "idle"
                self._clear_arm_twists()
                if not self._estop_zero_sent:
                    self.ros.publish_cmd_vel(0.0, 0.0, 0.0)
                    self._estop_zero_sent = True
                return

            self._estop_zero_sent = False

            # 1. Holonomic continuous base velocity (4WIS) — never spam zero when Nav stack owns cmd_vel
            if now < self._vel_cmd_expire_mono and (
                abs(self._base.vx) > 1e-4 or abs(self._base.vy) > 1e-4 or abs(self._base.wz) > 1e-4
            ):
                filt = self.safety.filter_base_velocity(
                    self._base.vx, self._base.vy, self._base.wz, self._lidar.sectors_m
                )
                self._base.vx, self._base.vy, self._base.wz = filt.vx, filt.vy, filt.wz
                self._base.steering_mode = self._classify_steering_mode(filt.vx, filt.vy, filt.wz)
                self.ros.publish_cmd_vel(filt.vx, filt.vy, filt.wz)
                self._base_manual_active = True
            else:
                if self._base_manual_active:
                    self._base.vx = self._base.vy = self._base.wz = 0.0
                    self._base.steering_mode = "idle"
                    self.ros.publish_cmd_vel(0.0, 0.0, 0.0)
                    self._base_manual_active = False
                elif self._nav.status == "navigating":
                    ovx, ovy, owz = self.ros.get_base_odom_vel()
                    self._base.vx = round(ovx, 3)
                    self._base.vy = round(ovy, 3)
                    self._base.wz = round(owz, 3)
                    self._base.steering_mode = self._classify_steering_mode(ovx, ovy, owz)
                else:
                    self._base.vx = self._base.vy = self._base.wz = 0.0
                    self._base.steering_mode = "idle"

            wstate = self._wheel_kin.step(self._base.vx, self._base.vy, self._base.wz, dt)
            self._base.wheel_steering_rad = wstate.steering_rad
            self._base.wheel_spin_rad = wstate.spin_rad

            self._update_nav_progress(now)

            # 2. Concurrent dual-arm differential kinematics
            for side in ("left", "right"):
                self._step_arm_differential(side, dt, now)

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
                self.ros.cancel_nav()
                self._nav.status = "canceled"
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
            self._base_manual_active = False
            self.ros.publish_cmd_vel(0.0, 0.0, 0.0)
            return ActionReceipt(request_id=req_id, ok=True, cmd=cmd.cmd, message="底盘已停止")

        if self._nav.status == "navigating":
            self.ros.cancel_nav()
            self._nav.status = "canceled"
            self._nav.path_xy_map = []

        self._sync_lidar_from_ros()
        filt = self.safety.filter_base_velocity(cmd.vx, cmd.vy, cmd.wz, self._lidar.sectors_m)
        self._base.vx, self._base.vy, self._base.wz = filt.vx, filt.vy, filt.wz
        self._base.steering_mode = self._classify_steering_mode(filt.vx, filt.vy, filt.wz)
        self._vel_cmd_expire_mono = time.monotonic() + cmd.duration_s
        self._base_manual_active = True
        self.ros.publish_cmd_vel(filt.vx, filt.vy, filt.wz)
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
        other = self._arms["right" if cmd.arm == "left" else "left"]

        diverged, div_err = self.safety.check_pose_divergence(self._arm_setpoints[cmd.arm], arm.end_pose)
        if diverged:
            self._arm_setpoints[cmd.arm] = arm.end_pose.model_copy()
            self._arm_q_cmd[cmd.arm] = np.asarray(arm.joints_rad, dtype=float)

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
        q_cur = self._arm_q_cmd[cmd.arm]
        ik = self.kin.ik_bounded(
            np.array([guard.pose.x, guard.pose.y, guard.pose.z]),
            rot_tgt,
            q_cur,
            self._ori_flex_rad,
        )

        side_cn = "左臂" if cmd.arm == "left" else "右臂"
        if not ik.converged:
            arm.ik_status = "rejected_ik"
            arm.warning = f"IK 求解失败已拒绝：{ik.reject_reason or '目标不可达'}"
            self._last_action_summary = f"{side_cn}{arm.warning}"
            return ActionReceipt(
                request_id=req_id,
                ok=False,
                cmd=cmd.cmd,
                message=arm.warning,
                clamped=True,
                details={"pos_err_m": round(ik.pos_err_m, 4), "ori_err_rad": round(ik.ori_err_rad, 4)},
            )

        col = self._collision.check_motion(
            side=cmd.arm,
            q_start=q_cur,
            q_end=ik.joints_rad,
            other_q=other.joints_rad,
            lift_height_m=self._lift.height_m,
            left_gripper_m=self._arms["left"].gripper_width_m,
            right_gripper_m=self._arms["right"].gripper_width_m,
            steps=5,
            steering_rad=self._base.wheel_steering_rad,
        )
        if col.in_collision:
            arm.ik_status = "rejected_collision"
            arm.warning = f"整机自碰撞已拒绝：{col.summary}"
            self._collision_pairs = col.colliding_pairs
            self._last_action_summary = f"{side_cn}{arm.warning}"
            return ActionReceipt(
                request_id=req_id,
                ok=False,
                cmd=cmd.cmd,
                message=arm.warning,
                clamped=True,
                details={"collision_pairs": col.colliding_pairs},
            )

        p_ach, r_ach = self.kin.fk(ik.joints_rad)
        ach_pose = _pose_from_fk(p_ach, r_ach)

        if self._motion_backend == "endpose":
            self.arms_hw.send_end_pose_target(cmd.arm, ach_pose, speed_ratio=cmd.speed_ratio)
        else:
            self.arms_hw.send_joint_target(cmd.arm, ik.joints_rad.tolist(), speed_ratio=cmd.speed_ratio)

        prev = arm.end_pose.model_copy()
        self._arm_q_cmd[cmd.arm] = ik.joints_rad.copy()
        self._arm_setpoints[cmd.arm] = ach_pose.model_copy()
        arm.ik_status = "relaxed" if ik.relaxed else "ok"
        arm.warning = guard.warning or ("姿态已按有界松弛求解" if ik.relaxed else None)
        if other.ik_status != "rejected_collision":
            self._collision_pairs = []
        arm.last_delta = ArmDeltaFeedback(
            dx_mm=round((ach_pose.x - prev.x) * 1000.0, 1),
            dy_mm=round((ach_pose.y - prev.y) * 1000.0, 1),
            dz_mm=round((ach_pose.z - prev.z) * 1000.0, 1),
            dyaw_deg=round(math.degrees(_wrap_angle(ach_pose.yaw - prev.yaw)), 1),
            note=arm.warning or ("发散重同步" if diverged else "已下发真机"),
        )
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

        self.arms_hw.set_gripper(cmd.arm, target_w)
        arm.gripper_width_m = round(target_w, 4)
        arm.gripper_pct = round(target_w / max(1e-6, self._gripper_max_m) * 100.0, 1)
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
            elif cmd.preset == "stow":
                j1 = 0.65 if side == "left" else -0.65
                q_target = np.array([j1, 0.80, -1.10, 0.0, 0.0, 0.0], dtype=float)
            elif cmd.preset == "top_down":
                j1 = 0.12 if side == "left" else -0.12
                q_target = np.array([j1, 1.25, -1.25, 1.35, 0.0, 0.0], dtype=float)
            else:  # lift_test (+5 cm)
                pose_t = arm.end_pose.model_copy()
                pose_t.z = min(0.65, pose_t.z + 0.05)
                rot_tgt = R.from_euler("xyz", [pose_t.roll, pose_t.pitch, pose_t.yaw]).as_matrix()
                ik = self.kin.ik_bounded(
                    np.array([pose_t.x, pose_t.y, pose_t.z]),
                    rot_tgt,
                    self._arm_q_cmd[side],
                    self._ori_flex_rad,
                )
                if not ik.converged:
                    arm.ik_status = "rejected_ik"
                    arm.warning = f"预设 {cmd.preset} IK 不可达已拒绝：{ik.reject_reason}"
                    self._last_action_summary = arm.warning
                    return ActionReceipt(request_id=req_id, ok=False, cmd=cmd.cmd, message=arm.warning, clamped=True)
                q_target = ik.joints_rad

            p_fk, r_fk = self.kin.fk(q_target)
            pose = _pose_from_fk(p_fk, r_fk)
            other = self._arms["right" if side == "left" else "left"]
            guard = self.safety.guard_arm_target(side, arm.end_pose, pose, other.end_pose)

            if guard.clamped:
                if guard.pose == arm.end_pose:
                    arm.warning = guard.warning or None
                    self._arm_twists[side] = (np.zeros(6, dtype=float), 0.0)
                    arm.tcp_vel_base = [0.0] * 6
                    continue
                ik_g = self.kin.ik_bounded(
                    np.array([guard.pose.x, guard.pose.y, guard.pose.z]),
                    R.from_euler("xyz", [guard.pose.roll, guard.pose.pitch, guard.pose.yaw]).as_matrix(),
                    self._arm_q_cmd[side],
                    self._ori_flex_rad,
                )
                if not ik_g.converged:
                    arm.ik_status = "rejected_ik"
                    arm.warning = f"预设 {cmd.preset} IK 不可达已拒绝：{ik_g.reject_reason}"
                    return ActionReceipt(request_id=req_id, ok=False, cmd=cmd.cmd, message=arm.warning, clamped=True)
                q_target = ik_g.joints_rad
                p_fk, r_fk = self.kin.fk(q_target)
                pose = _pose_from_fk(p_fk, r_fk)

            col = self._collision.check_motion(
                side=side,
                q_start=self._arm_q_cmd[side],
                q_end=q_target,
                other_q=other.joints_rad,
                lift_height_m=self._lift.height_m,
                left_gripper_m=self._arms["left"].gripper_width_m,
                right_gripper_m=self._arms["right"].gripper_width_m,
                steps=6,
                steering_rad=self._base.wheel_steering_rad,
            )
            if col.in_collision:
                arm.ik_status = "rejected_collision"
                arm.warning = f"预设 {cmd.preset} 触发整机自碰撞已拒绝：{col.summary}"
                self._collision_pairs = col.colliding_pairs
                self._last_action_summary = arm.warning
                return ActionReceipt(request_id=req_id, ok=False, cmd=cmd.cmd, message=arm.warning, clamped=True)

            if self._motion_backend == "endpose":
                self.arms_hw.send_end_pose_target(side, pose, speed_ratio=0.45)
            else:
                self.arms_hw.send_joint_target(side, q_target.tolist(), speed_ratio=0.45)

            self._arm_q_cmd[side] = q_target.copy()
            self._arm_setpoints[side] = pose.model_copy()
            self._arm_twists[side] = (np.zeros(6, dtype=float), 0.0)
            arm.tcp_vel_base = [0.0] * 6
            arm.ik_status = "ok"
            arm.warning = guard.warning or None

        self._collision_pairs = []

        self._last_action_summary = f"真机执行机械臂预设: {cmd.arm} -> {cmd.preset}"
        return ActionReceipt(request_id=req_id, ok=True, cmd=cmd.cmd, message=self._last_action_summary)

    def _exec_lift(self, req_id: str, cmd: LiftCommand) -> ActionReceipt:
        if cmd.mode == "preset" and cmd.preset:
            target = float(self._lift_presets.get(cmd.preset, 0.25))
        elif cmd.mode == "target" and cmd.target_m is not None:
            target = float(cmd.target_m)
        else:
            target = self._lift.height_m + float(cmd.delta_m)

        clamped_target = round(max(self._lift.min_m, min(self._lift.max_m, target)), 3)
        clamped = abs(clamped_target - target) > 1e-5
        self.arms_hw.set_lift_height_m(clamped_target)
        self._lift.height_m = clamped_target
        self._last_action_summary = f"升降高度 -> {self._lift.height_m * 100:.1f} cm"
        return ActionReceipt(
            request_id=req_id,
            ok=True,
            cmd=cmd.cmd,
            message=self._last_action_summary,
            clamped=clamped,
        )

    def _exec_nav_goal(self, req_id: str, cmd: NavGoalCommand) -> ActionReceipt:
        self._robot_mode = "nav"
        self._vel_cmd_expire_mono = 0.0
        self._base_manual_active = False
        self.ros.publish_nav_goal(cmd.x, cmd.y, cmd.yaw)
        self._nav_goal_sent_mono = time.monotonic()
        self._nav = NavState(
            status="navigating",
            goal=Pose2D(x=round(cmd.x, 3), y=round(cmd.y, 3), yaw=round(cmd.yaw, 3)),
            goal_label=cmd.label,
            remaining_distance_m=round(math.hypot(cmd.x - self._base.pose.x, cmd.y - self._base.pose.y), 2),
            path_xy_map=[[self._base.pose.x, self._base.pose.y], [round(cmd.x, 3), round(cmd.y, 3)]],
        )
        self._last_action_summary = f"下发真机导航目标 {cmd.label or f'({cmd.x:.2f}, {cmd.y:.2f})'}"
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

            self_col_active = bool(self._collision_pairs)
            ik_err_active = any(
                self._arms[s].ik_status == "rejected_ik" for s in ("left", "right")
            )
            if self_col_active:
                warnings.append(f"自碰撞拦截: {self._collision_pairs[0]}")
            if ik_err_active:
                warnings.append("机械臂 IK 不可达/超限已拒绝")

            map_meta = self.ros.get_map_meta()
            action_state = "ESTOP" if self.safety.estop_active else "READY"
            return TelemetryFrame(
                timestamp_ms=int(time.time() * 1000),
                backend_mode="real",
                connected=self.ros.is_connected(),
                battery_pct=self.ros.get_battery_pct(),
                robot_mode=self._robot_mode,  # type: ignore[arg-type]
                map_version=map_meta.version,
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
                    collision_pairs=list(self._collision_pairs),
                    ik_error_active=ik_err_active,
                    active_warnings=warnings,
                ),
            )

    def get_camera_jpeg(self, camera_id: str, depth: bool = False) -> bytes:
        if camera_id not in CAMERA_IDS:
            camera_id = "scene"
        return self.ros.get_camera_jpeg(camera_id, depth=depth)

    def query_depth(self, camera_id: str, u: float, v: float) -> DepthQueryResponse:
        if camera_id not in CAMERA_IDS:
            return DepthQueryResponse(camera_id=camera_id, u=u, v=v, valid=False)
        return self.ros.query_depth(camera_id, u, v)

    def get_map_meta(self) -> OccupancyMapMeta:
        return self.ros.get_map_meta()

    def get_map_png(self) -> bytes:
        return self.ros.get_map_png()

    def engage_estop(self, reason: str = "operator") -> None:
        with self._lock:
            self.safety.engage_estop(reason)
            self._vel_cmd_expire_mono = 0.0
            self._base.vx = self._base.vy = self._base.wz = 0.0
            self._base.steering_mode = "idle"
            self._base_manual_active = False
            self._clear_arm_twists()
            self.ros.publish_cmd_vel(0.0, 0.0, 0.0)
            self._estop_zero_sent = True
            if self._nav.status == "navigating":
                self._nav.status = "canceled"
                self.ros.cancel_nav()
            self.arms_hw.stop_all()
            self._last_action_summary = f"真机紧急停止 ({reason})"

    def release_estop(self) -> None:
        with self._lock:
            self.safety.release_estop()
            self._estop_zero_sent = False
            self.arms_hw.enable_all()
            self._sync_from_hardware(reset_setpoints=True)
            self._last_action_summary = "真机急停已解除，系统就绪"
