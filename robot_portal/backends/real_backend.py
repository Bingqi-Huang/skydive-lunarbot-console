"""Real-robot backend sharing identical SafetyGuard, kinematics & protocol with MockRobotBackend."""

from __future__ import annotations

import math
import threading
import time
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation as R

from robot_portal.backends.base import RobotBackend
from robot_portal.backends.lift_adapter import Ids850ProLiftAdapter
from robot_portal.backends.navis_adapter import NavisAdapter
from robot_portal.backends.piperx_adapter import PiperXHardwareAdapter
from robot_portal.backends.ros_nav_adapter import RosNavAdapter
from robot_portal.backends.teleop_bridge import WifiTeleopBridge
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
    LiftCommand,
    LiftState,
    NavCancelCommand,
    NavGoalCommand,
    NavInitialPoseCommand,
    NavState,
    OccupancyMapMeta,
    Pose2D,
    Pose6D,
    RemoteMapInfo,
    RobotModeCommand,
    SafetyState,
    TeleopState,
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
        ros_adapter: RosNavAdapter | NavisAdapter | None = None,
        arm_adapter: PiperXHardwareAdapter | None = None,
        lift_adapter: Ids850ProLiftAdapter | None = None,
        camera_adapter: Any | None = None,
        teleop_bridge: Any | None = None,
    ) -> None:
        self.config = config
        self.safety = SafetyGuard(config)
        self.kin = PiperXKinematics.from_config(config)
        self.collision = WholeRobotCollisionChecker(config, self.kin)
        self._wheels = FourWheelSteeringKinematics()
        self._collision_pairs_by_side: dict[str, list[str]] = {"left": [], "right": []}
        self._control_epoch: int = 0
        self._nav_epoch: int = 0
        self._lift_epoch: int = 0
        self._arm_epoch: dict[str, int] = {"left": 0, "right": 0}
        self._estop_state: str = "READY"  # READY | STOPPING | ESTOP | RELEASING | FAULT
        self._estop_stopping_count: int = 0
        self._watchdog_stop_sent: bool = False
        self._arm_joints_feedback_ok: dict[str, bool] = {"left": True, "right": True}
        self._arm_gripper_feedback_ok: dict[str, bool] = {"left": True, "right": True}
        self._control_loop_fault: str | None = None
        self._last_estop_results: dict[str, Any] = {}
        nav_driver = str(config.get("backend", {}).get("nav_driver", "ros")).lower()
        if ros_adapter is not None:
            self.ros: Any = ros_adapter
        elif nav_driver == "navis":
            self.ros = NavisAdapter(config)
        elif nav_driver == "ros":
            self.ros = RosNavAdapter(config)
        else:
            raise ValueError(f"Unsupported backend.nav_driver: {nav_driver!r} (expected 'ros' or 'navis')")
        self.arms_hw = arm_adapter or PiperXHardwareAdapter(config, ros_adapter=self.ros)
        self.lift_hw: Any = lift_adapter or Ids850ProLiftAdapter(config, ros_adapter=self.ros)
        self.teleop_bridge: Any = teleop_bridge if teleop_bridge is not None else WifiTeleopBridge(config)
        self._teleop_sides: set[str] = set()
        self.camera_hw: Any | None = camera_adapter
        if self.camera_hw is None:
            cam_driver = str(config.get("backend", {}).get("camera_driver", "auto")).lower()
            if cam_driver == "ros_realsense" or (cam_driver == "auto" and nav_driver == "navis" and ros_adapter is None):
                from robot_portal.backends.camera_adapter import RosCameraAdapter

                self.camera_hw = RosCameraAdapter(config)
        # Avoid duplicate ROS 2 camera topic subscriptions when dedicated RosCameraAdapter owns cameras
        if self.camera_hw is not None and isinstance(self.ros, RosNavAdapter):
            self.ros.subscribe_cameras = False
        self._lock = threading.RLock()

        lift_cfg = config.get("lift", {})
        arms_cfg = config.get("arms", {})
        base_cfg = config.get("base", {})
        ros_cfg = config.get("ros", {})
        self._odom_linear_deadband_mps = max(0.0, float(ros_cfg.get("odom_linear_deadband_mps", 0.025)))
        self._odom_angular_deadband_rps = max(0.0, float(ros_cfg.get("odom_angular_deadband_rps", 0.030)))
        self._base_max_lin_acc = max(0.0, float(base_cfg.get("max_lin_acc_mps2", 0.0)))
        self._base_max_lin_dec = max(0.0, float(base_cfg.get("max_lin_dec_mps2", self._base_max_lin_acc)))
        self._base_max_lin_jerk = max(0.0, float(base_cfg.get("max_lin_jerk_mps3", 0.0)))
        self._base_max_lin_dec_jerk = max(
            0.0, float(base_cfg.get("max_lin_dec_jerk_mps3", self._base_max_lin_jerk))
        )
        self._base_max_lat_acc = max(0.0, float(base_cfg.get("max_lat_acc_mps2", self._base_max_lin_acc)))
        self._base_max_lat_dec = max(0.0, float(base_cfg.get("max_lat_dec_mps2", self._base_max_lat_acc)))
        self._base_max_lat_jerk = max(0.0, float(base_cfg.get("max_lat_jerk_mps3", self._base_max_lin_jerk)))
        self._base_max_lat_dec_jerk = max(
            0.0, float(base_cfg.get("max_lat_dec_jerk_mps3", self._base_max_lat_jerk))
        )
        self._base_max_ang_acc = max(0.0, float(base_cfg.get("max_ang_acc_rps2", 0.0)))
        self._base_max_ang_dec = max(0.0, float(base_cfg.get("max_ang_dec_rps2", self._base_max_ang_acc)))
        self._base_max_ang_jerk = max(0.0, float(base_cfg.get("max_ang_jerk_rps3", 0.0)))
        self._base_max_ang_dec_jerk = max(
            0.0, float(base_cfg.get("max_ang_dec_jerk_rps3", self._base_max_ang_jerk))
        )
        self._base_reverse_brake_mult = max(1.0, float(base_cfg.get("reverse_brake_multiplier", 1.55)))
        self._base_steering_align_s = max(0.0, float(base_cfg.get("steering_align_s", 0.0)))
        self._base_steering_spin_align_s = max(
            0.0, float(base_cfg.get("steering_spin_align_s", self._base_steering_align_s))
        )
        self._base_steering_settle_s = max(0.0, float(base_cfg.get("steering_settle_s", 0.0)))
        self._base_ackermann_min_radius_m = max(0.0, float(base_cfg.get("ackermann_min_turn_radius_m", 0.0)))
        self._base_target_vel: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._base_cmd_vel: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._base_cmd_acc: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._base_ranger_mode: str = "ackermann"
        self._base_align_target_mode: str = ""
        self._base_align_hint: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._base_align_remaining_s: float = 0.0
        self._base_settle_hint: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._base_settle_remaining_s: float = 0.0
        self._base_ramp_last_mono: float = 0.0
        self._lift_presets = lift_cfg.get("presets", {"travel": 0.0, "table": 0.30, "high": 0.60})
        self._lift: LiftState = self.lift_hw.get_lift_state()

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
        self._ori_flex_rad = math.radians(float(arms_cfg.get("ori_flex_deg", 15.0)))
        self._motion_backend = str(arms_cfg.get("motion_backend", "joint_stream")).lower()
        self._preset_vel_rad_s = float(arms_cfg.get("preset_max_joint_vel_rad_s", 0.45))
        self._preset_acc_rad_s2 = float(arms_cfg.get("preset_max_joint_acc_rad_s2", 1.0))
        self._max_lin_acc_mps2 = max(0.15, float(arms_cfg.get("max_lin_acc_mps2", 1.35)))
        self._max_rot_acc_rps2 = max(0.50, float(arms_cfg.get("max_rot_acc_rps2", 4.20)))
        self._hard_singularity_smin = float(arms_cfg.get("hard_singularity_s_min", 0.025))
        raw_tlim = arms_cfg.get("max_joint_torque_nm")
        self._arm_max_torque_nm: list[float] = (
            [float(v) for v in raw_tlim[:6]]
            if isinstance(raw_tlim, (list, tuple)) and len(raw_tlim) >= 6
            else []
        )
        self._arm_torque_trip_s: float = max(0.05, float(arms_cfg.get("torque_trip_duration_s", 0.15)))
        self._arm_stall_err_rad: float = max(0.0, float(arms_cfg.get("stall_tracking_error_rad", 0.0)))
        self._arm_overtorque_s: dict[str, float] = {"left": 0.0, "right": 0.0}
        self._arm_stall_s: dict[str, float] = {"left": 0.0, "right": 0.0}
        self._arm_last_torques: dict[str, list[float]] = {"left": [0.0] * 6, "right": [0.0] * 6}
        self._arm_driver_fault: dict[str, str] = {"left": "", "right": ""}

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
        self._arm_twists: dict[str, tuple[np.ndarray, str, float]] = {
            "left": (np.zeros(6, dtype=float), "base", 0.0),
            "right": (np.zeros(6, dtype=float), "base", 0.0),
        }
        self._arm_twist_filt: dict[str, np.ndarray] = {
            "left": np.zeros(6, dtype=float),
            "right": np.zeros(6, dtype=float),
        }
        self._lift_baseline_clearance_m: float | None = None
        self._lift_baseline_pairs: set[str] = set()
        self._arm_trajectories: dict[str, list[np.ndarray]] = {
            "left": [],
            "right": [],
        }

        self._last_action_summary = "真机后端待连接"

    def _make_default_arm(self, side: str) -> ArmState:
        q0 = self.kin.get_preset_joints(side, "fold")
        pos, rot = self.kin.fk(q0)
        pose = _pose_from_fk(pos, rot)
        manip = self.kin.manipulability(q0)
        return ArmState(
            side=side,  # type: ignore[arg-type]
            enabled=False,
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

    def _lift_dispatch_allowed(self, ctrl_epoch: int, lift_epoch: int) -> bool:
        with self._lock:
            return (
                not self.safety.estop_active
                and not self.safety.watchdog_tripped
                and self._control_loop_fault is None
                and self._control_epoch == ctrl_epoch
                and self._lift_epoch == lift_epoch
            )

    def _update_arm_kin_metrics(self, side: str, q_arr: np.ndarray) -> None:
        arm = self._arms[side]
        manip = self.kin.manipulability(q_arr)
        arm.manipulability = round(manip.w_pos, 5)
        arm.min_singular_value = round(manip.s_min, 4)
        arm.posture_state = self.kin.classify_posture(
            q_arr, transitioning=bool(self._arm_trajectories[side])
        )

    def start(self) -> None:
        with self._lock:
            self.ros.connect()
            self.arms_hw.connect()
            self.lift_hw.connect()
            if self.camera_hw is not None:
                self.camera_hw.connect()
            self._sync_from_hardware(reset_setpoints=True)
            self._last_action_summary = "真机后端已连接就绪"
        try:
            self.teleop_bridge.start_monitor()
        except Exception:
            pass

    def close(self) -> None:
        try:
            self.teleop_bridge.close()
        except Exception:
            pass
        with self._lock:
            self._teleop_sides.clear()
            self._vel_cmd_expire_mono = 0.0
            self._reset_base_motion_state()
            self._base.vx = self._base.vy = self._base.wz = 0.0
            self._base.steering_mode = "idle"
            self._base_manual_active = False
            self._clear_arm_twists()
            try:
                self.ros.publish_cmd_vel(0.0, 0.0, 0.0)
            except Exception:
                pass
            self.arms_hw.close()
        try:
            self.lift_hw.stop_all()
        except Exception:
            pass
        try:
            self.lift_hw.close()
        except Exception:
            pass
        if self.camera_hw is not None:
            try:
                self.camera_hw.close()
            except Exception:
                pass
        with self._lock:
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
        self._lift = self.lift_hw.get_lift_state()

        if hasattr(self.ros, "get_base_status"):
            bstat = self.ros.get_base_status()
            self._base.online = bool(bstat.get("online", True))
            self._base.control_mode = str(bstat.get("control_mode", "can"))
            self._base.fault_code = int(bstat.get("fault_code", 0))
            self._base.battery_voltage_v = float(bstat.get("battery_voltage_v", 48.0))

        if hasattr(self.ros, "get_nav_runtime_status"):
            nstat = self.ros.get_nav_runtime_status()
            self._nav.active_map_name = nstat.get("active_map_name")
            self._nav.localization_lost = bool(nstat.get("localization_lost", False))
            self._nav.mapping_active = bool(nstat.get("mapping_active", False))
            self._nav.map_progress_pct = int(nstat.get("map_progress_pct", 0))
            self._nav.navis_status_text = str(nstat.get("status_text", "") or "")
            remote_status = nstat.get("status")
            if remote_status in ("idle", "navigating", "arrived", "stuck", "canceled"):
                if not (
                    self._nav.status == "navigating"
                    and remote_status == "idle"
                    and (time.monotonic() - self._nav_goal_sent_mono) < 1.5
                ):
                    self._nav.status = remote_status  # type: ignore[assignment]
            path = self.ros.get_nav_path()
            if path:
                self._nav.path_xy_map = path

        for side in ("left", "right"):
            snap = self.arms_hw.read_arm_state(side)
            arm = self._arms[side]
            q_arr = np.asarray(snap.joints_rad[:6], dtype=float)
            j_ok = bool(getattr(snap, "joints_feedback_ok", True))
            g_ok = bool(getattr(snap, "gripper_feedback_ok", True))
            self._arm_joints_feedback_ok[side] = j_ok
            self._arm_gripper_feedback_ok[side] = g_ok

            arm.enabled = snap.enabled
            torques = getattr(snap, "joint_torques_nm", None)
            if isinstance(torques, (list, tuple)) and len(torques) >= 6:
                self._arm_last_torques[side] = [float(v) for v in torques[:6]]
            drv_fault = str(getattr(snap, "driver_fault", "") or "").strip()
            self._arm_driver_fault[side] = drv_fault
            arm.joints_rad = [round(float(v), 4) for v in q_arr]
            # Always compute fingertip TCP pose via PiperXKinematics.fk(q) for <0.3 mm Real/Mock parity
            pos, rot = self.kin.fk(q_arr)
            pose = _pose_from_fk(pos, rot)
            arm.end_pose = pose
            arm.deg_from_down = _pose_deg_from_down(pose)
            arm.gripper_width_m = round(max(0.0, min(self._gripper_max_m, snap.gripper_width_m)), 4)
            arm.gripper_pct = round(arm.gripper_width_m / max(1e-6, self._gripper_max_m) * 100.0, 1)
            arm.gripper_force_n = round(abs(float(getattr(snap, "gripper_force_n", 0.0))), 3)

            fault_txt = str(getattr(snap, "gripper_fault", "") or "").strip()
            gctrl = self._gripper_ctrl[side]
            if not g_ok:
                gctrl.halt_on_feedback_loss(arm.gripper_width_m)
                if "反馈丢失" not in fault_txt:
                    fault_txt = f"{fault_txt}；夹爪反馈丢失" if fault_txt else "夹爪反馈丢失"
            arm.gripper_fault = fault_txt or None

            if not j_ok:
                self._arm_trajectories[side].clear()
                self._arm_twists[side] = (np.zeros(6, dtype=float), "base", 0.0)
                arm.tcp_vel_base = [0.0] * 6
                arm.ik_status = "feedback_lost"
                arm.warning = "机械臂关节反馈丢失/过期，已停止推进运动"
            elif arm.ik_status == "feedback_lost":
                arm.ik_status = "ok"
                arm.warning = None
            if arm.enabled and arm.warning and ("未使能" in arm.warning or "待机" in arm.warning or "硬件急停" in arm.warning):
                arm.warning = None
            elif not arm.enabled and drv_fault:
                arm.warning = f"机械臂未使能（{drv_fault}），请扶稳后点击「清错并恢复使能」"

            if reset_setpoints and g_ok:
                gctrl.sync_passive(arm.gripper_width_m)
            arm.gripper_state = gctrl.state
            arm.gripper_force_threshold_n = gctrl.force_threshold_n
            self._update_arm_kin_metrics(side, q_arr)
            if reset_setpoints:
                self._arm_q_cmd[side] = q_arr.copy()
                self._arm_setpoints[side] = pose.model_copy()

    def _send_gripper_hw(self, side: str, width_m: float, force_n: float) -> None:
        eff_force = float(force_n)
        if is_gripper_thermal_or_overcurrent_fault(self._arms[side].gripper_fault):
            eff_force = min(eff_force, 0.5)
        try:
            self.arms_hw.set_gripper(side, width_m, force_n=eff_force)
        except TypeError:
            self.arms_hw.set_gripper(side, width_m)

    @staticmethod
    def _format_collision_pairs(violations: list[str], worst_pair: tuple[str, str], fallback: str = "") -> list[str]:
        if violations:
            return list(dict.fromkeys(violations[:3]))
        if worst_pair[0] and worst_pair[1]:
            return [f"{worst_pair[0]} ↔ {worst_pair[1]}"]
        return [fallback] if fallback else []

    def _base_ramp_enabled(self) -> bool:
        return (
            self._base_max_lin_acc > 0.0
            or self._base_max_lat_acc > 0.0
            or self._base_max_ang_acc > 0.0
        )

    def _reset_base_motion_state(self) -> None:
        self._base_target_vel = (0.0, 0.0, 0.0)
        self._base_cmd_vel = (0.0, 0.0, 0.0)
        self._base_cmd_acc = (0.0, 0.0, 0.0)
        self._base_ranger_mode = "ackermann"
        self._base_align_target_mode = ""
        self._base_align_hint = (0.0, 0.0, 0.0)
        self._base_align_remaining_s = 0.0
        self._base_settle_hint = (0.0, 0.0, 0.0)
        self._base_settle_remaining_s = 0.0

    @staticmethod
    def _clean_zero(val: float) -> float:
        return 0.0 if abs(val) < 1e-6 else float(val)

    @staticmethod
    def _classify_ranger_mode(vx: float, vy: float, wz: float) -> str:
        """Classify 4WIS steering posture: W+Q/W+E (vx+wz) always uses Ackermann turning; pure wz uses spin."""
        if abs(vx) < 1e-4 and abs(vy) < 1e-4 and abs(wz) < 1e-4:
            return "idle"
        if abs(vy) > 1e-4:
            if abs(vx) <= 1e-4:
                return "lateral_pos" if vy > 0.0 else "lateral_neg"
            return "parallel"
        if abs(vx) <= 1e-4 and abs(wz) > 1e-4:
            return "spin"
        return "ackermann"

    @staticmethod
    def _steering_hint_for(mode: str, vx: float, vy: float, wz: float) -> tuple[float, float, float]:
        """Return a sub-LSB Twist (0.0005 -> int16(v*1000) == 0 on CAN) that aligns steering pods at 0 speed."""
        eps = 0.0005
        if mode == "spin":
            return (0.0, 0.0, eps if wz >= 0.0 else -eps)
        if mode == "lateral_pos":
            return (0.0, eps, 0.0)
        if mode == "lateral_neg":
            return (0.0, -eps, 0.0)
        if mode == "parallel":
            mag = math.hypot(vx, vy)
            if mag > 1e-6:
                return (vx * eps / mag, vy * eps / mag, 0.0)
            return (0.0, eps, 0.0)
        return (0.0, 0.0, 0.0)

    def _steering_align_duration(self, from_mode: str, to_mode: str) -> float:
        if from_mode == to_mode or self._base_steering_align_s <= 0.0:
            return 0.0
        if to_mode == "spin" and from_mode == "ackermann":
            return self._base_steering_spin_align_s
        if {from_mode, to_mode} == {"lateral_pos", "lateral_neg"}:
            return self._base_steering_align_s * 1.55
        return self._base_steering_align_s

    @staticmethod
    def _step_axis_scurve(
        cur_v: float,
        cur_a: float,
        tgt_v: float,
        max_acc: float,
        max_dec: float,
        acc_jerk: float,
        dt: float,
        dec_jerk: float = 0.0,
        reverse_brake_mult: float = 1.0,
        brake_boost: bool = False,
    ) -> tuple[float, float]:
        """Advance one velocity axis with a zero-overshoot discrete jerk-limited S-curve.

        When the operator actively presses the opposite direction (``reversing`` or ``brake_boost``),
        apply ``reverse_brake_mult`` stronger smooth braking toward zero and feather smoothly at 0.0
        before any reverse acceleration begins.
        """
        dt = max(dt, 1e-3)
        if max_acc <= 0.0:
            return tgt_v, 0.0
        reversing = abs(cur_v) > 1e-4 and abs(tgt_v) > 1e-4 and ((cur_v > 0.0) != (tgt_v > 0.0))
        eff_tgt = 0.0 if reversing else tgt_v
        err = eff_tgt - cur_v
        decel = (abs(eff_tgt) < abs(cur_v)) or reversing or brake_boost
        if decel:
            mult = max(1.0, reverse_brake_mult) if (reversing or brake_boost) else 1.0
            a_lim = (max_dec if max_dec > 0.0 else max_acc) * mult
            max_jerk = (dec_jerk if dec_jerk > 0.0 else acc_jerk) * mult
        else:
            a_lim = max_acc
            max_jerk = acc_jerk

        if max_jerk <= 0.0:
            dv = a_lim * dt
            if abs(err) <= dv:
                return eff_tgt, 0.0
            return cur_v + math.copysign(dv, err), math.copysign(a_lim, err)

        jdt = max_jerk * dt
        if abs(err) <= 1e-4 and abs(cur_a) <= jdt * 1.1:
            return eff_tgt, 0.0

        # Exact discrete braking bound with 1.5*dt margin -> zero overshoot / zero sign flip
        a_brake = math.sqrt(2.0 * max_jerk * abs(err) + (1.5 * jdt) ** 2) - 1.5 * jdt
        a_mag = min(a_lim, max(0.0, a_brake), abs(err) / dt)
        a_des = math.copysign(a_mag, err) if abs(err) > 1e-6 else 0.0

        # Unwind wrong-way acceleration faster (e.g. key released or opposite key pressed mid-accel)
        # while keeping full gentle jerk when ramping into braking or feathering to zero
        wrong_way = abs(cur_a) > 1e-4 and ((err == 0.0) or ((cur_a > 0.0) != (err > 0.0)))
        max_da = (2.5 * jdt) if wrong_way else jdt
        da = a_des - cur_a
        if abs(da) <= max_da:
            next_a = a_des
        else:
            next_a = cur_a + math.copysign(max_da, da)

        next_v = cur_v + 0.5 * (cur_a + next_a) * dt
        if (eff_tgt - cur_v) * (eff_tgt - next_v) <= 0.0:
            if abs(next_a) <= jdt * 2.0 or abs(eff_tgt) < 1e-4:
                return eff_tgt, 0.0
        return next_v, next_a

    def _advance_base_ramp(
        self, tgt_vx: float, tgt_vy: float, tgt_wz: float, dt: float, *, brake_boost: bool = False
    ) -> tuple[float, float, float]:
        cvx, cvy, cwz = self._base_cmd_vel
        cax, cay, caz = self._base_cmd_acc

        # Preserve constant crab steering angle when decelerating a diagonal (vx+vy) motion to zero
        lin_dec = self._base_max_lin_dec
        lat_dec = self._base_max_lat_dec
        lin_dec_jerk = self._base_max_lin_dec_jerk
        lat_dec_jerk = self._base_max_lat_dec_jerk
        if (
            abs(tgt_vx) < 1e-4
            and abs(tgt_vy) < 1e-4
            and abs(cvx) > 1e-4
            and abs(cvy) > 1e-4
        ):
            mag = math.hypot(cvx, cvy)
            shared_dec = min(lin_dec, lat_dec) if (lin_dec > 0.0 and lat_dec > 0.0) else max(lin_dec, lat_dec)
            shared_jerk = (
                min(lin_dec_jerk, lat_dec_jerk)
                if (lin_dec_jerk > 0.0 and lat_dec_jerk > 0.0)
                else max(lin_dec_jerk, lat_dec_jerk)
            )
            lin_dec = shared_dec * abs(cvx) / mag
            lat_dec = shared_dec * abs(cvy) / mag
            lin_dec_jerk = shared_jerk * abs(cvx) / mag
            lat_dec_jerk = shared_jerk * abs(cvy) / mag

        rm = self._base_reverse_brake_mult
        nvx, nax = self._step_axis_scurve(
            cvx, cax, tgt_vx, self._base_max_lin_acc, lin_dec, self._base_max_lin_jerk, dt,
            dec_jerk=lin_dec_jerk, reverse_brake_mult=rm, brake_boost=brake_boost,
        )
        nvy, nay = self._step_axis_scurve(
            cvy, cay, tgt_vy, self._base_max_lat_acc, lat_dec, self._base_max_lat_jerk, dt,
            dec_jerk=lat_dec_jerk, reverse_brake_mult=rm, brake_boost=brake_boost,
        )
        nwz, naz = self._step_axis_scurve(
            cwz, caz, tgt_wz, self._base_max_ang_acc, self._base_max_ang_dec, self._base_max_ang_jerk, dt,
            dec_jerk=self._base_max_ang_dec_jerk, reverse_brake_mult=rm, brake_boost=brake_boost,
        )
        if abs(nvx) < 1e-4 and abs(nax) < 1e-3:
            nvx, nax = 0.0, 0.0
        if abs(nvy) < 1e-4 and abs(nay) < 1e-3:
            nvy, nay = 0.0, 0.0
        if abs(nwz) < 1e-4 and abs(naz) < 1e-3:
            nwz, naz = 0.0, 0.0
        self._base_cmd_vel = (self._clean_zero(nvx), self._clean_zero(nvy), self._clean_zero(nwz))
        self._base_cmd_acc = (self._clean_zero(nax), self._clean_zero(nay), self._clean_zero(naz))
        return self._base_cmd_vel

    def _apply_lidar_and_publish_base(self, rvx: float, rvy: float, rwz: float, now: float) -> tuple[float, float, float]:
        filt = self.safety.filter_base_velocity(rvx, rvy, rwz, self._lidar.sectors_m)
        fvx, fvy, fwz = self._clean_zero(filt.vx), self._clean_zero(filt.vy), self._clean_zero(filt.wz)
        # Keep Ackermann turning radius >= ackermann_min_turn_radius_m so ranger_base never
        # misclassifies W+Q/W+E/S+Q/S+E as in-place SPINNING mode (dropping linear vx).
        if (
            self._base_ackermann_min_radius_m > 0.0
            and self._base_ranger_mode == "ackermann"
            and abs(fvy) <= 1e-4
            and abs(fwz) > 1e-4
        ):
            if abs(fvx) <= 1e-4:
                fwz = 0.0
            else:
                max_ack_wz = abs(fvx) / self._base_ackermann_min_radius_m
                if abs(fwz) > max_ack_wz:
                    fwz = math.copysign(max_ack_wz, fwz)
        # Zero stored acceleration on any axis that was hard-clamped so it never surges afterward
        ax, ay, az = self._base_cmd_acc
        if abs(fvx - rvx) > 1e-4:
            ax = 0.0
        if abs(fvy - rvy) > 1e-4:
            ay = 0.0
        if abs(fwz - rwz) > 1e-4:
            az = 0.0
        self._base_cmd_vel = (fvx, fvy, fwz)
        self._base_cmd_acc = (ax, ay, az)
        self._base.vx, self._base.vy, self._base.wz = fvx, fvy, fwz
        self._base.steering_mode = self._classify_steering_mode(fvx, fvy, fwz)
        self._base_ramp_last_mono = now
        self.ros.publish_cmd_vel(fvx, fvy, fwz)
        return fvx, fvy, fwz

    def _step_base_motion(self, dt: float, now: float, target_active: bool) -> None:
        """Advance smooth S-curve base motion with 4WIS steering pod pre-align and standstill settle."""
        if not self._base_ramp_enabled():
            if target_active:
                tvx, tvy, twz = self._base_target_vel
                self._apply_lidar_and_publish_base(tvx, tvy, twz, now)
                self._base_manual_active = True
            else:
                self._reset_base_motion_state()
                self._base.vx = self._base.vy = self._base.wz = 0.0
                self._base.steering_mode = "idle"
                self.ros.publish_cmd_vel(0.0, 0.0, 0.0)
                self._base_manual_active = False
            return

        if target_active:
            tvx, tvy, twz = self._base_target_vel
            desired_mode = self._classify_ranger_mode(tvx, tvy, twz)
            moving_now = any(abs(v) > 1e-3 for v in self._base_cmd_vel)

            # 1) Switching 4WIS steering posture while moving -> actively smooth-brake to 0 first
            if desired_mode != self._base_ranger_mode and moving_now:
                self._base_align_remaining_s = 0.0
                self._base_align_target_mode = ""
                rvx, rvy, rwz = self._advance_base_ramp(0.0, 0.0, 0.0, dt, brake_boost=True)
                self._apply_lidar_and_publish_base(rvx, rvy, rwz, now)
                self._base_manual_active = True
                return

            # 2) Stopped & need steering pod pre-alignment before lateral / crab / spin acceleration
            if desired_mode != self._base_ranger_mode or self._base_align_remaining_s > 0.0:
                if self._base_align_target_mode != desired_mode:
                    dur = self._steering_align_duration(self._base_ranger_mode, desired_mode)
                    if dur <= 0.0:
                        self._base_ranger_mode = desired_mode
                        self._base_align_target_mode = ""
                        self._base_align_remaining_s = 0.0
                    else:
                        self._base_align_target_mode = desired_mode
                        self._base_align_remaining_s = dur
                        self._base_align_hint = self._steering_hint_for(desired_mode, tvx, tvy, twz)

                if self._base_align_remaining_s > 0.0:
                    self._base_align_remaining_s = max(0.0, self._base_align_remaining_s - dt)
                    self._base_settle_remaining_s = 0.0
                    self._base_cmd_vel = (0.0, 0.0, 0.0)
                    self._base_cmd_acc = (0.0, 0.0, 0.0)
                    self._base.vx = self._base.vy = self._base.wz = 0.0
                    self._base.steering_mode = (
                        "spin"
                        if desired_mode == "spin"
                        else ("omni" if desired_mode in ("lateral_pos", "lateral_neg", "parallel") else "idle")
                    )
                    self._base_ramp_last_mono = now
                    hx, hy, hz = self._base_align_hint
                    self.ros.publish_cmd_vel(hx, hy, hz)
                    self._base_manual_active = True
                    if self._base_align_remaining_s <= 1e-6:
                        self._base_ranger_mode = desired_mode
                        self._base_align_target_mode = ""
                        self._base_settle_hint = self._base_align_hint
                    return

            # 3) Aligned -> smooth jerk-limited S-curve acceleration / tracking
            self._base_settle_remaining_s = 0.0
            self._base_settle_hint = self._steering_hint_for(desired_mode, tvx, tvy, twz)
            rvx, rvy, rwz = self._advance_base_ramp(tvx, tvy, twz, dt)
            self._apply_lidar_and_publish_base(rvx, rvy, rwz, now)
            self._base_manual_active = True
            return

        # Target inactive (key released / stop / expired) -> smooth S-curve decel + standstill settle
        self._base_target_vel = (0.0, 0.0, 0.0)
        self._base_align_remaining_s = 0.0
        self._base_align_target_mode = ""
        moving_now = any(abs(v) > 1e-3 for v in self._base_cmd_vel) or any(abs(a) > 1e-3 for a in self._base_cmd_acc)

        if moving_now:
            rvx, rvy, rwz = self._advance_base_ramp(0.0, 0.0, 0.0, dt)
            if abs(rvx) <= 1e-4 and abs(rvy) <= 1e-4 and abs(rwz) <= 1e-4:
                self._base_cmd_vel = (0.0, 0.0, 0.0)
                self._base_cmd_acc = (0.0, 0.0, 0.0)
                self._base.vx = self._base.vy = self._base.wz = 0.0
                self._base_ramp_last_mono = now
                if self._base_ranger_mode != "ackermann" and self._base_steering_settle_s > 0.0:
                    self._base_settle_remaining_s = self._base_steering_settle_s
                    hx, hy, hz = self._base_settle_hint
                    self.ros.publish_cmd_vel(hx, hy, hz)
                else:
                    self._reset_base_motion_state()
                    self._base.steering_mode = "idle"
                    self.ros.publish_cmd_vel(0.0, 0.0, 0.0)
                    self._base_manual_active = False
            else:
                self._apply_lidar_and_publish_base(rvx, rvy, rwz, now)
            return

        if self._base_settle_remaining_s > 0.0:
            self._base_settle_remaining_s = max(0.0, self._base_settle_remaining_s - dt)
            self._base.vx = self._base.vy = self._base.wz = 0.0
            self._base_ramp_last_mono = now
            if self._base_settle_remaining_s > 1e-6:
                hx, hy, hz = self._base_settle_hint
                self.ros.publish_cmd_vel(hx, hy, hz)
                return

        self._reset_base_motion_state()
        self._base.vx = self._base.vy = self._base.wz = 0.0
        self._base.steering_mode = "idle"
        self.ros.publish_cmd_vel(0.0, 0.0, 0.0)
        self._base_manual_active = False

    def _sync_wheel_kinematics(self, dt: float) -> None:
        wstate = self._wheels.step(self._base.vx, self._base.vy, self._base.wz, dt)
        self._base.wheel_steering_rad = wstate.steering_rad
        self._base.wheel_spin_rad = wstate.spin_rad

    def _clear_arm_twists(self) -> None:
        for side in ("left", "right"):
            self._arm_epoch[side] += 1
            self._arm_twists[side] = (np.zeros(6, dtype=float), "base", 0.0)
            self._arm_twist_filt[side] = np.zeros(6, dtype=float)
            self._arm_trajectories[side].clear()
            self._arms[side].tcp_vel_base = [0.0] * 6
            self._arms[side].posture_state = self.kin.classify_posture(
                self._arms[side].joints_rad, transitioning=False
            )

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

    def _step_arm_trajectory(self, side: str) -> bool:
        """Advance an active smooth cosine joint trajectory by one 20 Hz tick."""
        traj = self._arm_trajectories[side]
        if not traj:
            return False

        arm = self._arms[side]

        if not self._arm_joints_feedback_ok[side]:
            traj.clear()
            arm.ik_status = "feedback_lost"
            arm.tcp_vel_base = [0.0] * 6
            arm.warning = "机械臂关节反馈丢失/过期，已中止轨迹"
            return True

        # Closed-loop divergence check: abort & resync if real encoders stopped following the trajectory
        diverged, err_m = self.safety.check_pose_divergence(self._arm_setpoints[side], arm.end_pose)
        if diverged:
            traj.clear()
            q_meas = np.asarray(arm.joints_rad, dtype=float)
            self._arm_q_cmd[side] = q_meas.copy()
            self._arm_setpoints[side] = arm.end_pose.model_copy()
            try:
                self.arms_hw.send_joint_target(side, q_meas.tolist(), speed_ratio=0.2)
            except Exception:
                pass
            arm.ik_status = "diverged"
            arm.tcp_vel_base = [0.0] * 6
            arm.warning = f"机械臂轨迹跟踪偏差过大 ({err_m * 100:.1f} cm)，已中止轨迹并同步当前位姿"
            self._update_arm_kin_metrics(side, q_meas)
            return True

        other_side = "right" if side == "left" else "left"
        q_next = traj.pop(0)
        ll, lr = self._current_lift_heights()
        gl = self._arms["left"].gripper_width_m
        gr = self._arms["right"].gripper_width_m
        q_other = self._arm_q_cmd[other_side]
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
            self._update_arm_kin_metrics(side, self._arm_q_cmd[side])
            return True

        pos, rot = self.kin.fk(q_next)
        next_pose = _pose_from_fk(pos, rot)
        bounds = self.safety.arm_bounds[side]
        z_floor = float(bounds["z_floor_m"])
        if next_pose.z < z_floor - 1e-4 and next_pose.z < arm.end_pose.z - 1e-4:
            traj.clear()
            arm.ik_status = "limit"
            arm.tcp_vel_base = [0.0] * 6
            arm.warning = f"平滑轨迹触及安全底面 z_floor ({z_floor * 100:.1f} cm)，已中止"
            self._update_arm_kin_metrics(side, self._arm_q_cmd[side])
            return True

        speed_ratio = min(0.55, max(0.20, self._preset_vel_rad_s / 1.5))
        if self._motion_backend == "endpose":
            self.arms_hw.send_end_pose_target(side, next_pose, speed_ratio=speed_ratio)
        else:
            self.arms_hw.send_joint_target(side, q_next.tolist(), speed_ratio=speed_ratio)

        self._arm_q_cmd[side] = q_next.copy()
        self._arm_setpoints[side] = next_pose.model_copy()
        arm.collision_blocked = False
        arm.ik_status = "ok"
        arm.warning = None
        arm.tcp_vel_base = [0.0] * 6
        self._collision_pairs_by_side[side] = []
        self._update_arm_kin_metrics(side, q_next)
        return True

    def _step_arm_differential(self, side: str, dt: float, now: float) -> None:
        arm = self._arms[side]
        twist_cmd, frame, expire_mono = self._arm_twists[side]
        q_cur = self._arm_q_cmd[side]
        _, rot_cur = self.kin.fk(q_cur)

        if now >= expire_mono or float(np.linalg.norm(twist_cmd)) <= 1e-6:
            des_twist = np.zeros(6, dtype=float)
        else:
            des_twist = self.kin.twist_to_base(twist_cmd, rot_cur, frame)  # type: ignore[arg-type]

        # Acceleration-limited soft-start / soft-stop velocity filter to prevent mast sway & braking shock
        prev_v = self._arm_twist_filt[side]
        stopping = float(np.linalg.norm(des_twist)) <= 1e-6
        lin_step = (self._max_lin_acc_mps2 * (2.0 if stopping else 1.0)) * dt
        rot_step = (self._max_rot_acc_rps2 * (2.0 if stopping else 1.0)) * dt

        dv_lin = des_twist[:3] - prev_v[:3]
        dv_lin_norm = float(np.linalg.norm(dv_lin))
        if dv_lin_norm > lin_step and dv_lin_norm > 1e-9:
            new_lin = prev_v[:3] + dv_lin * (lin_step / dv_lin_norm)
        else:
            new_lin = des_twist[:3].copy()

        dv_rot = des_twist[3:] - prev_v[3:]
        dv_rot_norm = float(np.linalg.norm(dv_rot))
        if dv_rot_norm > rot_step and dv_rot_norm > 1e-9:
            new_rot = prev_v[3:] + dv_rot * (rot_step / dv_rot_norm)
        else:
            new_rot = des_twist[3:].copy()

        twist = np.concatenate([new_lin, new_rot])
        self._arm_twist_filt[side] = twist

        if float(np.linalg.norm(twist)) <= 1e-5:
            self._arm_twist_filt[side] = np.zeros(6, dtype=float)
            arm.tcp_vel_base = [0.0] * 6
            return

        if not self._arm_joints_feedback_ok[side]:
            self._arm_twists[side] = (np.zeros(6, dtype=float), "base", 0.0)
            self._arm_twist_filt[side] = np.zeros(6, dtype=float)
            arm.tcp_vel_base = [0.0] * 6
            arm.ik_status = "feedback_lost"
            arm.warning = "机械臂关节反馈丢失/过期，已中止微分运动"
            return

        diverged, _ = self.safety.check_pose_divergence(self._arm_setpoints[side], arm.end_pose)
        if diverged:
            self._arm_setpoints[side] = arm.end_pose.model_copy()
            self._arm_q_cmd[side] = np.asarray(arm.joints_rad, dtype=float)
            q_cur = self._arm_q_cmd[side]

        other_side = "right" if side == "left" else "left"
        other = self._arms[other_side]
        ll, lr = self._current_lift_heights()
        cur = self._arm_setpoints[side]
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
            self._arm_twist_filt[side] = np.zeros(6, dtype=float)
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

        # Hard singularity guard: refuse stepping into or deeper into s_min < 0.025
        if (m_cur.s_min < self._hard_singularity_smin and m_next.s_min <= m_cur.s_min) or (
            m_next.s_min < self._hard_singularity_smin and m_next.s_min < m_cur.s_min
        ):
            self._arm_twist_filt[side] = np.zeros(6, dtype=float)
            arm.tcp_vel_base = [0.0] * 6
            arm.ik_status = "singularity"
            arm.warning = f"接近硬奇异位形 (σ_min={m_next.s_min:.3f})，已暂停运动"
            return

        # Whole-robot CAD self-collision & dual-arm clearance guard
        q_other = self._arm_q_cmd[other_side]
        gl = self._arms["left"].gripper_width_m
        gr = self._arms["right"].gripper_width_m
        ql_cur, qr_cur = (q_cur, q_other) if side == "left" else (q_other, q_cur)
        ql_nxt, qr_nxt = (diff.joints_rad, q_other) if side == "left" else (q_other, diff.joints_rad)
        col_cur = self.collision.check_configuration(ql_cur, qr_cur, ll, lr, gl, gr, active_side=side)
        col_nxt = self.collision.check_configuration(ql_nxt, qr_nxt, ll, lr, gl, gr, active_side=side)
        if col_nxt.colliding and col_nxt.min_clearance_m <= col_cur.min_clearance_m + 1e-4:
            self._arm_twist_filt[side] = np.zeros(6, dtype=float)
            arm.tcp_vel_base = [0.0] * 6
            arm.collision_blocked = True
            arm.ik_status = "rejected_collision"
            arm.warning = f"自碰撞防护拦截: {col_nxt.reason}"
            self._collision_pairs_by_side[side] = self._format_collision_pairs(
                col_nxt.violations, col_nxt.worst_pair, col_nxt.reason
            )
            return

        next_pose = _pose_from_fk(diff.pos_achieved, diff.rot_achieved)
        post_guard = self.safety.guard_arm_target(
            side, cur, next_pose, other.end_pose, lift_left_m=ll, lift_right_m=lr
        )

        warnings = [w for w in (guard.warning, post_guard.warning) if w]
        if diverged:
            warnings.append("位姿偏差过大，已重新同步")
        if diff.singularity_damped:
            warnings.append("接近奇异位形，已启用阻尼减速")
        if diff.limit_clamped:
            warnings.append("已达关节限位")

        if post_guard.clamped:
            self._arm_twist_filt[side] = np.zeros(6, dtype=float)
            arm.tcp_vel_base = [0.0] * 6
            arm.collision_blocked = post_guard.gap_warn
            arm.ik_status = "rejected_collision" if post_guard.gap_warn else "limit"
            if post_guard.gap_warn:
                self._collision_pairs_by_side[side] = [post_guard.warning or "双臂间距过近"]
            arm.warning = "；".join(dict.fromkeys(warnings)) or None
            return

        speed_ratio = min(1.0, max(0.25, float(np.max(np.abs(diff.dq_rad_s))) / 1.5))
        if self._motion_backend == "endpose":
            self.arms_hw.send_end_pose_target(side, next_pose, speed_ratio=speed_ratio)
        else:
            self.arms_hw.send_joint_target(side, diff.joints_rad.tolist(), speed_ratio=speed_ratio)

        self._arm_q_cmd[side] = diff.joints_rad.copy()
        self._arm_setpoints[side] = next_pose.model_copy()
        arm.collision_blocked = False
        arm.ik_status = (
            "singularity"
            if diff.singularity_damped
            else ("limit" if diff.limit_clamped else "ok")
        )
        self._collision_pairs_by_side[side] = []
        arm.tcp_vel_base = [round(float(v), 4) for v in eff_twist]
        arm.warning = "；".join(dict.fromkeys(warnings)) or None
        self._update_arm_kin_metrics(side, diff.joints_rad)
        arm.last_delta = ArmDeltaFeedback(
            dx_mm=round((next_pose.x - cur.x) * 1000.0, 1),
            dy_mm=round((next_pose.y - cur.y) * 1000.0, 1),
            dz_mm=round((next_pose.z - cur.z) * 1000.0, 1),
            dyaw_deg=round(math.degrees(_wrap_angle(next_pose.yaw - cur.yaw)), 1),
            note=arm.warning or ("真机指尖系微分跟踪" if frame == "tool" else "真机微分跟踪"),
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

    def _check_arm_contact_hold(self, side: str, dt: float, now: float) -> bool:
        """Detect unexpected physical contact/over-torque/stall and lock arm IN PLACE with holding torque."""
        arm = self._arms[side]
        if not arm.enabled or not self._arm_joints_feedback_ok[side]:
            self._arm_overtorque_s[side] = 0.0
            self._arm_stall_s[side] = 0.0
            return False

        trip_reason = ""
        drv_fault = self._arm_driver_fault[side]
        if any(k in drv_fault for k in ("碰撞", "堵转", "过流")):
            trip_reason = drv_fault

        if not trip_reason and self._arm_max_torque_nm:
            torques = self._arm_last_torques[side]
            exceeded = [
                f"J{i + 1}={abs(torques[i]):.1f}Nm"
                for i in range(6)
                if abs(torques[i]) > self._arm_max_torque_nm[i]
            ]
            if exceeded:
                self._arm_overtorque_s[side] += dt
                if self._arm_overtorque_s[side] >= self._arm_torque_trip_s:
                    trip_reason = f"力矩超限 {' '.join(exceeded[:2])}"
            else:
                self._arm_overtorque_s[side] = 0.0

        twist_vec, _, twist_exp = self._arm_twists[side]
        actively_moving = bool(self._arm_trajectories[side]) or (
            now < twist_exp and float(np.linalg.norm(twist_vec)) > 1e-4
        )
        if not trip_reason and self._arm_stall_err_rad > 0.0 and actively_moving:
            q_meas = np.asarray(arm.joints_rad, dtype=float)
            diffs = np.abs(self._arm_q_cmd[side] - q_meas)
            worst_j = int(np.argmax(diffs))
            if float(diffs[worst_j]) > self._arm_stall_err_rad:
                self._arm_stall_s[side] += dt
                if self._arm_stall_s[side] >= 0.25:
                    trip_reason = f"J{worst_j + 1} 受阻滞后({math.degrees(float(diffs[worst_j])):.0f}°)"
            else:
                self._arm_stall_s[side] = 0.0
        else:
            self._arm_stall_s[side] = 0.0

        if not trip_reason:
            return False

        # Hold IN PLACE with motors energized — NEVER drop power on a brakeless arm!
        self._arm_overtorque_s[side] = 0.0
        self._arm_stall_s[side] = 0.0
        self._arm_epoch[side] += 1
        self._arm_trajectories[side].clear()
        self._arm_twists[side] = (np.zeros(6, dtype=float), "base", 0.0)
        self._arm_twist_filt[side] = np.zeros(6, dtype=float)
        arm.tcp_vel_base = [0.0] * 6
        q_hold = np.asarray(arm.joints_rad, dtype=float)
        self._arm_q_cmd[side] = q_hold.copy()
        self._arm_setpoints[side] = arm.end_pose.model_copy()
        if hasattr(self.arms_hw, "hold_all"):
            self.arms_hw.hold_all(side)
        else:
            self.arms_hw.send_joint_target(side, q_hold.tolist(), speed_ratio=0.3)
        side_cn = "左臂" if side == "left" else "右臂"
        arm.warning = f"检测到外力碰撞/阻力过大（{trip_reason}），已原地锁止保持力矩"
        arm.posture_state = self.kin.classify_posture(arm.joints_rad, transitioning=False)
        self._last_action_summary = f"{side_cn}: {arm.warning}"
        return True

    def step(self, dt: float) -> None:
        watchdog_fired = False
        watchdog_cancel_nav = False
        lift_collision_stop = False
        teleop_active_before = False
        with self._lock:
            now = time.monotonic()
            teleop_active_before = bool(self._teleop_sides)
            self._sync_from_hardware(reset_setpoints=False)

            if self.safety.check_watchdog(now):
                self._vel_cmd_expire_mono = 0.0
                self._reset_base_motion_state()
                self._base.vx = self._base.vy = self._base.wz = 0.0
                self._base.steering_mode = "idle"
                self._base_manual_active = False
                self._clear_arm_twists()
                for side in ("left", "right"):
                    self._gripper_ctrl[side].halt_on_estop(self._arms[side].gripper_width_m)
                    self._arms[side].gripper_state = self._gripper_ctrl[side].state
                if not self._watchdog_stop_sent:
                    self._watchdog_stop_sent = True
                    watchdog_fired = True
                    self._control_epoch += 1
                    self._nav_epoch += 1
                    self._lift_epoch += 1
                    if self._nav.status == "navigating":
                        self._nav.status = "canceled"
                        self._nav.path_xy_map = []
                        watchdog_cancel_nav = True
                    self._last_action_summary = "看门狗超时，真机已自动急停"
            else:
                self._watchdog_stop_sent = False

            if not self.safety.estop_active and not self.safety.watchdog_tripped:
                self._estop_zero_sent = False

                # 1. Holonomic continuous base velocity (4WIS) — never spam zero when Nav stack owns cmd_vel
                tvx, tvy, twz = self._base_target_vel
                target_active = now < self._vel_cmd_expire_mono and (
                    abs(tvx) > 1e-4 or abs(tvy) > 1e-4 or abs(twz) > 1e-4
                )
                if target_active or self._base_manual_active:
                    self._step_base_motion(dt, now, target_active=target_active)
                else:
                    ovx, ovy, owz = self.ros.get_base_odom_vel()
                    if abs(ovx) < self._odom_linear_deadband_mps:
                        ovx = 0.0
                    if abs(ovy) < self._odom_linear_deadband_mps:
                        ovy = 0.0
                    if abs(owz) < self._odom_angular_deadband_rps:
                        owz = 0.0
                    self._base.vx = round(ovx, 3)
                    self._base.vy = round(ovy, 3)
                    self._base.wz = round(owz, 3)
                    self._base.steering_mode = self._classify_steering_mode(ovx, ovy, owz)

                self._sync_wheel_kinematics(dt)
                self._update_nav_progress(now)

                # 2. Concurrent dual-arm smooth trajectories or differential kinematics + force gripper loop
                for side in ("left", "right"):
                    arm = self._arms[side]
                    if side in self._teleop_sides:
                        # Leader teleop owns CAN TX for this arm; stay read-only and mirror measured pose
                        self._arm_trajectories[side].clear()
                        self._arm_twists[side] = (np.zeros(6, dtype=float), "base", 0.0)
                        self._arm_twist_filt[side] = np.zeros(6, dtype=float)
                        arm.tcp_vel_base = [0.0] * 6
                        self._arm_overtorque_s[side] = 0.0
                        self._arm_stall_s[side] = 0.0
                        self._arm_q_cmd[side] = np.asarray(arm.joints_rad[:6], dtype=float)
                        self._arm_setpoints[side] = arm.end_pose.model_copy()
                        if self._arm_gripper_feedback_ok[side]:
                            self._gripper_ctrl[side].sync_passive(arm.gripper_width_m)
                            arm.gripper_state = self._gripper_ctrl[side].state
                        continue
                    if not self._check_arm_contact_hold(side, dt, now):
                        if not self._step_arm_trajectory(side):
                            self._step_arm_differential(side, dt, now)
                    if not self._arm_gripper_feedback_ok[side]:
                        self._gripper_ctrl[side].halt_on_feedback_loss(arm.gripper_width_m)
                        arm.gripper_state = self._gripper_ctrl[side].state
                        continue
                    gout = self._gripper_ctrl[side].step(
                        dt,
                        arm.gripper_width_m,
                        arm.gripper_force_n,
                        arm.gripper_fault or "",
                    )
                    if gout.should_send:
                        self._send_gripper_hw(side, gout.cmd_width_m, gout.cmd_force_n)
                    arm.gripper_state = gout.state
                    arm.gripper_force_threshold_n = gout.force_threshold_n
                    if gout.note:
                        side_cn = "左爪" if side == "left" else "右爪"
                        self._last_action_summary = f"{side_cn}: {gout.note}"

                # 3. Runtime whole-robot collision guard while lift columns are moving
                if self._lift.moving:
                    ll, lr = self._current_lift_heights()
                    col_lift = self.collision.check_configuration(
                        self._arms["left"].joints_rad,
                        self._arms["right"].joints_rad,
                        lift_left_m=ll,
                        lift_right_m=lr,
                        gripper_left_m=self._arms["left"].gripper_width_m,
                        gripper_right_m=self._arms["right"].gripper_width_m,
                    )
                    if col_lift.colliding:
                        cur_pairs = {v.split("(", 1)[0] for v in col_lift.violations}
                        base_cl = self._lift_baseline_clearance_m
                        is_preexisting_unchanged = (
                            base_cl is not None
                            and base_cl >= 0.0
                            and col_lift.min_clearance_m >= 0.0
                            and col_lift.min_clearance_m >= base_cl - 1e-3
                            and cur_pairs.issubset(self._lift_baseline_pairs)
                        )
                        if not is_preexisting_unchanged:
                            lift_collision_stop = True
                            pairs = self._format_collision_pairs(
                                col_lift.violations, col_lift.worst_pair, col_lift.reason
                            )
                            self._collision_pairs_by_side["left"] = list(pairs)
                            self._collision_pairs_by_side["right"] = list(pairs)
                            self._lift.warning = f"升降运动中检测到碰撞风险，已急停升降柱: {col_lift.reason}"
                            self._last_action_summary = self._lift.warning
                else:
                    self._lift_baseline_clearance_m = None
                    self._lift_baseline_pairs = set()
            else:
                self._base.vx = self._base.vy = self._base.wz = 0.0
                self._base.steering_mode = "idle"
                self._sync_wheel_kinematics(dt)
                self._clear_arm_twists()
                if self.safety.estop_active and not self._estop_zero_sent:
                    self.ros.publish_cmd_vel(0.0, 0.0, 0.0)
                    self._estop_zero_sent = True

        if watchdog_fired:
            if teleop_active_before or self.teleop_bridge.is_active():
                try:
                    self.teleop_bridge.stop(record_error="看门狗超时，已自动停止主臂遥操")
                except Exception:
                    pass
                with self._lock:
                    self._teleop_sides.clear()
            try:
                self.ros.publish_cmd_vel(0.0, 0.0, 0.0)
            except Exception:
                pass
            if watchdog_cancel_nav:
                try:
                    self.ros.cancel_nav()
                except Exception:
                    pass
            try:
                self.arms_hw.stop_all()
            except Exception:
                pass
            try:
                self.lift_hw.stop_all()
            except Exception:
                pass
            with self._lock:
                self._lift = self.lift_hw.get_lift_state()
        elif lift_collision_stop:
            try:
                self.lift_hw.stop_all()
            except Exception:
                pass
            with self._lock:
                self._lift = self.lift_hw.get_lift_state()
        elif teleop_active_before:
            unexpected = self.teleop_bridge.poll_unexpected_exit()
            if unexpected is not None:
                self._exit_teleop_to_console(reason=unexpected, hold_current=True, is_error=True)

    def handle_command(self, envelope: CommandEnvelope) -> ActionReceipt:
        p = envelope.payload
        req_id = envelope.request_id

        # E-Stop runs actuator stops outside self._lock so slow/failing stop RPCs never deadlock
        if isinstance(p, EStopCommand):
            if p.engage:
                res = self.engage_estop(p.reason)
                ok_stop = bool(res.get("ok", True))
                errs = res.get("errors", [])
                msg = "急停已生效" if ok_stop else f"急停已触发，但部分机构停机失败: {'；'.join(errs)}"
                return ActionReceipt(request_id=req_id, ok=ok_stop, cmd=p.cmd, message=msg, details=res)
            if not self.release_estop():
                with self._lock:
                    deny_msg = self._last_action_summary or "无法解除急停"
                return ActionReceipt(
                    request_id=req_id,
                    ok=False,
                    cmd=p.cmd,
                    message=deny_msg,
                )
            return ActionReceipt(request_id=req_id, ok=True, cmd=p.cmd, message="急停已解除")

        # Nav cancellation is always allowed (even under E-Stop, watchdog, or fault) and invalidates in-flight nav_goal
        if isinstance(p, NavCancelCommand):
            with self._lock:
                self._nav_epoch += 1
                self._nav.status = "canceled"
                self._nav.path_xy_map = []
                self._last_action_summary = "已取消自主导航"
            try:
                self.ros.cancel_nav()
            except Exception as exc:
                msg = f"取消自主导航失败: {exc}"
                with self._lock:
                    self._last_action_summary = msg
                return ActionReceipt(request_id=req_id, ok=False, cmd=p.cmd, message=msg)

            cancel_ok = True
            cancel_level = "confirmed"
            cancel_msg = "已取消自主导航"
            if hasattr(self.ros, "get_last_nav_cancel_detail"):
                cancel_ok, cancel_level, cancel_msg = self.ros.get_last_nav_cancel_detail()
            elif hasattr(self.ros, "get_last_nav_cancel_status"):
                cancel_ok, cancel_msg = self.ros.get_last_nav_cancel_status()
                cancel_level = "confirmed" if cancel_ok else "failed"

            if not cancel_ok:
                msg = f"取消自主导航未确认: {cancel_msg}"
                with self._lock:
                    self._last_action_summary = msg
                return ActionReceipt(
                    request_id=req_id,
                    ok=False,
                    cmd=p.cmd,
                    message=msg,
                    details={"status": cancel_level, "cancel_message": cancel_msg},
                )
            return ActionReceipt(
                request_id=req_id,
                ok=True,
                cmd=p.cmd,
                message="已取消自主导航",
                details={"status": cancel_level, "cancel_message": cancel_msg},
            )

        # Non-blocking HTTP commands run adapter I/O outside self._lock so 20 Hz step() never stalls
        if isinstance(p, RobotModeCommand):
            with self._lock:
                self.safety.register_client_activity()
            return self._exec_robot_mode(req_id, p)

        if isinstance(p, NavInitialPoseCommand):
            with self._lock:
                self.safety.register_client_activity()
            return self._exec_nav_initial_pose(req_id, p)

        if isinstance(p, NavGoalCommand):
            with self._lock:
                self.safety.register_client_activity()
                ok, reason = self._can_move_locked()
                if not ok:
                    return ActionReceipt(request_id=req_id, ok=False, cmd=p.cmd, message=reason)
            return self._exec_nav_goal(req_id, p)

        # Lift RPC calls also run outside self._lock so 20 Hz step() never blocks on ROS services
        if isinstance(p, LiftCommand):
            with self._lock:
                self.safety.register_client_activity()
                if p.mode != "stop":
                    ok, reason = self._can_move_locked()
                    if not ok:
                        return ActionReceipt(request_id=req_id, ok=False, cmd=p.cmd, message=reason)
            return self._exec_lift(req_id, p)

        # Arm preset, base-yaw, and Wi-Fi teleop mode switches run off-lock so 20 Hz step() never stalls
        if isinstance(p, ArmTeleopCommand):
            return self._exec_arm_teleop(req_id, p)
        if isinstance(p, ArmPresetCommand):
            return self._exec_arm_preset(req_id, p)
        if isinstance(p, ArmBaseYawCommand):
            return self._exec_arm_base_yaw(req_id, p)

        with self._lock:
            if isinstance(p, HeartbeatPing):
                self.safety.register_client_activity()
                return ActionReceipt(request_id=req_id, ok=True, cmd=p.cmd, message="pong")

            self.safety.register_client_activity()

            ok, reason = self._can_move_locked()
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

            return ActionReceipt(request_id=req_id, ok=False, cmd="unknown", message="未知指令")

    def _exec_robot_mode(self, req_id: str, cmd: RobotModeCommand) -> ActionReceipt:
        details: dict[str, Any] = {}
        ok = True
        msg = f"切换机器人模式 -> {cmd.mode}"
        if hasattr(self.ros, "set_robot_mode"):
            try:
                res = self.ros.set_robot_mode(cmd.mode, map_name=cmd.map_name)
                ok = bool(res.get("ok", True))
                msg = str(res.get("message") or msg)
                details = res
            except Exception as exc:
                ok = False
                msg = f"切换模式失败: {exc}"
        with self._lock:
            if ok:
                self._robot_mode = cmd.mode
                if cmd.map_name:
                    self._nav.active_map_name = cmd.map_name
            self._last_action_summary = msg
        return ActionReceipt(request_id=req_id, ok=ok, cmd=cmd.cmd, message=msg, details=details)

    def _exec_nav_initial_pose(self, req_id: str, cmd: NavInitialPoseCommand) -> ActionReceipt:
        details: dict[str, Any] = {}
        ok = True
        msg = f"已设置初始位姿 ({cmd.x:.2f}, {cmd.y:.2f})"
        if hasattr(self.ros, "set_initial_pose"):
            try:
                res = self.ros.set_initial_pose(cmd.x, cmd.y, cmd.yaw)
                ok = bool(res.get("ok", True))
                msg = str(res.get("message") or msg)
                details = res
            except Exception as exc:
                ok = False
                msg = f"设置初始位姿失败: {exc}"
        else:
            ok = False
            msg = "当前底层导航驱动不支持远程设置初始位姿"
        with self._lock:
            self._last_action_summary = msg
        return ActionReceipt(request_id=req_id, ok=ok, cmd=cmd.cmd, message=msg, details=details)

    def _exec_base_move(self, req_id: str, cmd: BaseMoveCommand) -> ActionReceipt:
        is_zero = abs(cmd.vx) < 1e-4 and abs(cmd.vy) < 1e-4 and abs(cmd.wz) < 1e-4
        now = time.monotonic()
        if is_zero:
            self._base_target_vel = (0.0, 0.0, 0.0)
            self._vel_cmd_expire_mono = 0.0
            has_motion = (
                any(abs(v) > 1e-3 for v in self._base_cmd_vel)
                or any(abs(a) > 1e-3 for a in self._base_cmd_acc)
                or self._base_settle_remaining_s > 0.0
            )
            if self._base_ramp_enabled() and self._base_manual_active and has_motion:
                # Smooth S-curve soft-stop & standstill settle handled solely by 20 Hz step()
                return ActionReceipt(request_id=req_id, ok=True, cmd=cmd.cmd, message="底盘平滑减速停止")
            self._reset_base_motion_state()
            self._base.vx = self._base.vy = self._base.wz = 0.0
            self._base.steering_mode = "idle"
            self._base_manual_active = False
            self.ros.publish_cmd_vel(0.0, 0.0, 0.0)
            return ActionReceipt(request_id=req_id, ok=True, cmd=cmd.cmd, message="底盘已停止")

        self._nav_epoch += 1
        if self._nav.status == "navigating":
            self.ros.cancel_nav()
            self._nav.status = "canceled"
            self._nav.path_xy_map = []

        self._sync_lidar_from_ros()
        filt_tgt = self.safety.filter_base_velocity(cmd.vx, cmd.vy, cmd.wz, self._lidar.sectors_m)
        self._base_target_vel = (
            self._clean_zero(filt_tgt.vx),
            self._clean_zero(filt_tgt.vy),
            self._clean_zero(filt_tgt.wz),
        )
        self._vel_cmd_expire_mono = now + cmd.duration_s
        if self._base_ramp_enabled():
            # Perform one initial tick when starting from idle; while already streaming at 20 Hz,
            # let step(dt) be the sole S-curve clock so acceleration is never double-counted.
            if not self._base_manual_active:
                self._step_base_motion(0.05, now, target_active=True)
            out_vx, out_vy, out_wz = self._base_cmd_vel
        else:
            out_vx, out_vy, out_wz = self._apply_lidar_and_publish_base(
                filt_tgt.vx, filt_tgt.vy, filt_tgt.wz, now
            )
            self._base_manual_active = True
        msg = filt_tgt.warning or f"底盘速度 vx={out_vx:+.2f} vy={out_vy:+.2f} wz={out_wz:+.2f}"
        self._last_action_summary = msg
        return ActionReceipt(request_id=req_id, ok=True, cmd=cmd.cmd, message=msg, clamped=filt_tgt.clamped)

    def _requires_hw_arm_enable(self) -> bool:
        return str(getattr(self.arms_hw, "driver", "noop")).lower() in ("pyagxarm", "piper_sdk")

    def _check_console_arm_allowed_locked(self, sides: tuple[str, ...]) -> tuple[bool, str]:
        owned = [s for s in sides if s in self._teleop_sides]
        if owned:
            return False, "当前为主臂遥操控制模式，请先切回控制台再操作网页端机械臂"
        return True, ""

    def _exit_teleop_to_console(
        self,
        *,
        reason: str = "operator",
        hold_current: bool = True,
        is_error: bool = False,
    ) -> tuple[bool, str]:
        was_active = bool(self._teleop_sides) or self.teleop_bridge.is_active()
        ok_stop, stop_msg = self.teleop_bridge.stop(record_error=(reason if is_error else None))
        if was_active and hold_current:
            time.sleep(0.04)
        ok_hold, hold_msg = self.arms_hw.exit_teleop_passthrough(("left", "right"), hold_current=hold_current)
        with self._lock:
            self._teleop_sides.clear()
            for side in ("left", "right"):
                self._arm_epoch[side] += 1
                self._arm_trajectories[side].clear()
                self._arm_twists[side] = (np.zeros(6, dtype=float), "base", 0.0)
                self._arm_twist_filt[side] = np.zeros(6, dtype=float)
                self._arm_overtorque_s[side] = 0.0
                self._arm_stall_s[side] = 0.0
                self._arms[side].tcp_vel_base = [0.0] * 6
            self._sync_from_hardware(reset_setpoints=True)
            if is_error:
                summary = f"主臂遥操已中断并安全切回控制台（双臂原地保持）: {reason}"
            elif not ok_stop or not ok_hold:
                summary = f"已切回控制台模式（注意：{stop_msg if not ok_stop else hold_msg}）"
            else:
                summary = "已切回控制台模式（双臂原地保持，零掉臂）"
            self._last_action_summary = summary
        return (ok_stop and ok_hold), summary

    def _exec_arm_teleop(self, req_id: str, cmd: ArmTeleopCommand) -> ActionReceipt:
        with self._lock:
            self.safety.register_client_activity()
            if cmd.enable:
                ok_move, reason = self._can_move_locked()
                if not ok_move:
                    return ActionReceipt(request_id=req_id, ok=False, cmd=cmd.cmd, message=reason)

        if not cmd.enable:
            ok, msg = self._exit_teleop_to_console(reason="operator", hold_current=True, is_error=False)
            return ActionReceipt(
                request_id=req_id,
                ok=ok,
                cmd=cmd.cmd,
                message=msg,
                details={"teleop": self.teleop_bridge.get_state().model_dump()},
            )

        sides: tuple[str, ...] = ("left", "right") if cmd.arms == "both" else (cmd.arms,)
        with self._lock:
            for s in sides:
                self._arm_epoch[s] += 1
                self._arm_trajectories[s].clear()
                self._arm_twists[s] = (np.zeros(6, dtype=float), "base", 0.0)
                self._arm_twist_filt[s] = np.zeros(6, dtype=float)
                self._arm_overtorque_s[s] = 0.0
                self._arm_stall_s[s] = 0.0
                self._arms[s].tcp_vel_base = [0.0] * 6
                self._gripper_ctrl[s].sync_passive(self._arms[s].gripper_width_m)
            self._teleop_sides = set(sides)

        # Strict single-writer handoff: silence portal CAN TX BEFORE starting piper_arm_trial.py
        self.arms_hw.enter_teleop_passthrough(sides)
        ok, msg = self.teleop_bridge.start(
            sides=sides,
            high_follow=cmd.high_follow,
            slow_align=cmd.slow_align,
            leader_host=cmd.leader_host,
        )
        if not ok:
            self._exit_teleop_to_console(reason=msg, hold_current=True, is_error=True)
            return ActionReceipt(
                request_id=req_id,
                ok=False,
                cmd=cmd.cmd,
                message=msg,
                details={"teleop": self.teleop_bridge.get_state().model_dump()},
            )

        with self._lock:
            self._last_action_summary = msg
        return ActionReceipt(
            request_id=req_id,
            ok=True,
            cmd=cmd.cmd,
            message=msg,
            details={"teleop": self.teleop_bridge.get_state().model_dump()},
        )

    def _exec_arm_twist(self, req_id: str, cmd: ArmTwistCommand) -> ActionReceipt:
        ok_arm, teleop_msg = self._check_console_arm_allowed_locked((cmd.arm,))
        if not ok_arm:
            return ActionReceipt(request_id=req_id, ok=False, cmd=cmd.cmd, message=teleop_msg, clamped=True)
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
            self._update_arm_kin_metrics(cmd.arm, self._arm_q_cmd[cmd.arm])
            return ActionReceipt(request_id=req_id, ok=True, cmd=cmd.cmd, message=f"{side_cn}已停止")

        if not self._arm_joints_feedback_ok[cmd.arm]:
            msg = f"{side_cn}关节反馈丢失/过期，拒绝执行微分运动"
            arm.ik_status = "feedback_lost"
            arm.warning = msg
            self._last_action_summary = msg
            return ActionReceipt(request_id=req_id, ok=False, cmd=cmd.cmd, message=msg, clamped=True)

        if self._requires_hw_arm_enable() and not arm.enabled:
            msg = f"{side_cn}未使能（可能触发过急停或看门狗保护），请确认安全后点击重新使能"
            arm.warning = msg
            self._last_action_summary = msg
            return ActionReceipt(request_id=req_id, ok=False, cmd=cmd.cmd, message=msg, clamped=True)

        self._arm_twists[cmd.arm] = (twist, cmd.frame, time.monotonic() + cmd.duration_s)
        frame_tag = "Tool" if cmd.frame == "tool" else "Base"
        msg = (
            f"{side_cn}[{frame_tag}]微分 v=({twist[0]*1000:+.0f},{twist[1]*1000:+.0f},{twist[2]*1000:+.0f})mm/s "
            f"w=({twist[3]:+.2f},{twist[4]:+.2f},{twist[5]:+.2f})rad/s"
        )
        self._last_action_summary = msg
        return ActionReceipt(request_id=req_id, ok=True, cmd=cmd.cmd, message=msg)

    def _exec_arm_delta(self, req_id: str, cmd: ArmDeltaCommand) -> ActionReceipt:
        ok_arm, teleop_msg = self._check_console_arm_allowed_locked((cmd.arm,))
        if not ok_arm:
            return ActionReceipt(request_id=req_id, ok=False, cmd=cmd.cmd, message=teleop_msg, clamped=True)
        arm = self._arms[cmd.arm]
        other_side = "right" if cmd.arm == "left" else "left"
        other = self._arms[other_side]
        self._arm_epoch[cmd.arm] += 1
        self._arm_trajectories[cmd.arm].clear()
        self._arm_twists[cmd.arm] = (np.zeros(6, dtype=float), "base", 0.0)
        self._arm_twist_filt[cmd.arm] = np.zeros(6, dtype=float)
        arm.tcp_vel_base = [0.0] * 6

        if not self._arm_joints_feedback_ok[cmd.arm]:
            side_cn = "左臂" if cmd.arm == "left" else "右臂"
            msg = f"{side_cn}关节反馈丢失/过期，拒绝执行点按运动"
            arm.ik_status = "feedback_lost"
            arm.warning = msg
            self._last_action_summary = msg
            return ActionReceipt(request_id=req_id, ok=False, cmd=cmd.cmd, message=msg, clamped=True)

        if self._requires_hw_arm_enable() and not arm.enabled:
            side_cn = "左臂" if cmd.arm == "left" else "右臂"
            msg = f"{side_cn}未使能（可能触发过急停或看门狗保护），请确认安全后点击重新使能"
            arm.warning = msg
            self._last_action_summary = msg
            return ActionReceipt(request_id=req_id, ok=False, cmd=cmd.cmd, message=msg, clamped=True)

        diverged, div_err = self.safety.check_pose_divergence(self._arm_setpoints[cmd.arm], arm.end_pose)
        if diverged:
            self._arm_setpoints[cmd.arm] = arm.end_pose.model_copy()
            self._arm_q_cmd[cmd.arm] = np.asarray(arm.joints_rad, dtype=float)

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

        # Reject targets blatantly outside physical Piper-X reach before soft-clamping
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
            self._arm_q_cmd[cmd.arm],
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

        # Whole-robot CAD self-collision & dual-arm check
        q_other = self._arm_q_cmd[other_side]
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
        achieved_pose = _pose_from_fk(p_fk, r_fk)

        if self._motion_backend == "endpose":
            self.arms_hw.send_end_pose_target(cmd.arm, achieved_pose, speed_ratio=cmd.speed_ratio)
        else:
            self.arms_hw.send_joint_target(cmd.arm, ik.joints_rad.tolist(), speed_ratio=cmd.speed_ratio)

        prev = arm.end_pose.model_copy()
        self._arm_q_cmd[cmd.arm] = ik.joints_rad.copy()
        self._arm_setpoints[cmd.arm] = achieved_pose.model_copy()
        arm.collision_blocked = False
        arm.ik_status = "relaxed" if ik.relaxed else "ok"
        self._collision_pairs_by_side[cmd.arm] = []
        arm.warning = guard.warning or ("姿态已按有界松弛求解" if ik.relaxed else None)
        self._update_arm_kin_metrics(cmd.arm, ik.joints_rad)
        arm.last_delta = ArmDeltaFeedback(
            dx_mm=round((achieved_pose.x - prev.x) * 1000.0, 1),
            dy_mm=round((achieved_pose.y - prev.y) * 1000.0, 1),
            dz_mm=round((achieved_pose.z - prev.z) * 1000.0, 1),
            dyaw_deg=round(math.degrees(_wrap_angle(achieved_pose.yaw - prev.yaw)), 1),
            note=arm.warning or ("发散重同步" if diverged else "已下发真机"),
        )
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
        ok_arm, teleop_msg = self._check_console_arm_allowed_locked((cmd.arm,))
        if not ok_arm:
            return ActionReceipt(request_id=req_id, ok=False, cmd=cmd.cmd, message=teleop_msg, clamped=True)
        arm = self._arms[cmd.arm]
        ctrl = self._gripper_ctrl[cmd.arm]
        side_cn = "左爪" if cmd.arm == "left" else "右爪"
        if self._requires_hw_arm_enable() and not arm.enabled:
            arm_cn = "左臂" if cmd.arm == "left" else "右臂"
            msg = f"{arm_cn}未使能，拒绝操作{side_cn}，请确认安全后点击重新使能"
            arm.warning = msg
            self._last_action_summary = msg
            return ActionReceipt(request_id=req_id, ok=False, cmd=cmd.cmd, message=msg, clamped=True)
        fault_txt = str(arm.gripper_fault or "")
        thermal_fault = is_gripper_thermal_or_overcurrent_fault(fault_txt)

        if cmd.action == "open":
            out = ctrl.command_open(force_n=cmd.force_n)
            self._send_gripper_hw(cmd.arm, out.cmd_width_m, out.cmd_force_n)
            if self._arm_gripper_feedback_ok[cmd.arm]:
                arm.gripper_width_m = round(out.cmd_width_m, 4)
                arm.gripper_pct = round(out.cmd_width_m / max(1e-6, self._gripper_max_m) * 100.0, 1)
            arm.gripper_state = out.state
            arm.gripper_force_threshold_n = out.force_threshold_n
            self._last_action_summary = f"{side_cn}已张开 ({out.cmd_width_m * 1000:.0f}mm)"
            return ActionReceipt(
                request_id=req_id,
                ok=True,
                cmd=cmd.cmd,
                message=self._last_action_summary,
                details={"gripper_state": out.state, "force_threshold_n": out.force_threshold_n},
            )

        if cmd.action == "close":
            if not self._arm_gripper_feedback_ok[cmd.arm]:
                ctrl.halt_on_feedback_loss(arm.gripper_width_m)
                arm.gripper_state = ctrl.state
                arm.gripper_fault = arm.gripper_fault or "夹爪反馈丢失"
                msg = f"{side_cn}反馈丢失，已拒绝力反馈闭合"
                self._last_action_summary = msg
                return ActionReceipt(
                    request_id=req_id,
                    ok=False,
                    cmd=cmd.cmd,
                    message=msg,
                    clamped=True,
                    details={"gripper_state": ctrl.state, "gripper_fault": arm.gripper_fault},
                )

            out = ctrl.command_close(
                measured_width_m=arm.gripper_width_m,
                measured_force_n=arm.gripper_force_n,
                force_n=cmd.force_n,
                fault_text=fault_txt,
            )
            if out.should_send:
                self._send_gripper_hw(cmd.arm, out.cmd_width_m, out.cmd_force_n)
            arm.gripper_state = out.state
            arm.gripper_force_threshold_n = out.force_threshold_n
            if thermal_fault:
                msg = f"{side_cn}硬件保护告警({fault_txt})，已拒绝高力度闭合并降力保持"
                self._last_action_summary = msg
                return ActionReceipt(
                    request_id=req_id,
                    ok=False,
                    cmd=cmd.cmd,
                    message=msg,
                    clamped=True,
                    details={
                        "gripper_state": out.state,
                        "force_threshold_n": out.force_threshold_n,
                        "cmd_width_m": out.cmd_width_m,
                        "cmd_force_n": out.cmd_force_n,
                        "gripper_fault": fault_txt,
                    },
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
        out = ctrl.command_set_width(
            target_w,
            force_n=cmd.force_n,
            measured_width_m=arm.gripper_width_m,
            fault_text=fault_txt,
        )
        if out.should_send:
            self._send_gripper_hw(cmd.arm, out.cmd_width_m, out.cmd_force_n)
        if thermal_fault and target_w < self._gripper_max_m - 0.003:
            arm.gripper_state = out.state
            arm.gripper_force_threshold_n = out.force_threshold_n
            msg = f"{side_cn}硬件保护告警({fault_txt})，已拒绝高力度设定并降力保持"
            self._last_action_summary = msg
            return ActionReceipt(
                request_id=req_id,
                ok=False,
                cmd=cmd.cmd,
                message=msg,
                clamped=True,
                details={
                    "gripper_state": out.state,
                    "force_threshold_n": out.force_threshold_n,
                    "cmd_width_m": out.cmd_width_m,
                    "cmd_force_n": out.cmd_force_n,
                    "gripper_fault": fault_txt,
                },
            )
        if self._arm_gripper_feedback_ok[cmd.arm]:
            arm.gripper_width_m = round(out.cmd_width_m, 4)
            arm.gripper_pct = round(out.cmd_width_m / max(1e-6, self._gripper_max_m) * 100.0, 1)
        arm.gripper_state = out.state
        arm.gripper_force_threshold_n = out.force_threshold_n
        self._last_action_summary = f"{side_cn}宽度 -> {out.cmd_width_m * 1000:.0f}mm ({arm.gripper_pct:.0f}%)"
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
            ok_arm, teleop_msg = self._check_console_arm_allowed_locked(sides)
            if not ok_arm:
                return ActionReceipt(request_id=req_id, ok=False, cmd=cmd.cmd, message=teleop_msg, clamped=True)
            missing_fb = [s for s in sides if not self._arm_joints_feedback_ok[s]]
            if missing_fb:
                msg = f"机械臂关节反馈丢失/过期 ({', '.join(missing_fb)})，拒绝执行预设运动"
                for s in missing_fb:
                    self._arms[s].ik_status = "feedback_lost"
                    self._arms[s].warning = msg
                self._last_action_summary = msg
                return ActionReceipt(request_id=req_id, ok=False, cmd=cmd.cmd, message=msg, clamped=True)
            disabled_arms = [
                ("左臂" if s == "left" else "右臂")
                for s in sides
                if self._requires_hw_arm_enable() and not self._arms[s].enabled
            ]
            if disabled_arms:
                msg = f"{'、'.join(disabled_arms)}未使能（可能触发过急停或看门狗保护），请确认安全后点击重新使能"
                for s in sides:
                    if not self._arms[s].enabled:
                        self._arms[s].warning = msg
                self._last_action_summary = msg
                return ActionReceipt(request_id=req_id, ok=False, cmd=cmd.cmd, message=msg, clamped=True)
            epoch = self._control_epoch
            for s in sides:
                self._arm_epoch[s] += 1
            arm_epochs = {s: self._arm_epoch[s] for s in sides}
            ll, lr = self._current_lift_heights()
            gl = float(self._arms["left"].gripper_width_m)
            gr = float(self._arms["right"].gripper_width_m)
            q_snap = {
                "left": self._arm_q_cmd["left"].copy(),
                "right": self._arm_q_cmd["right"].copy(),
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
            preset_acc_rad_s2 = self._preset_acc_rad_s2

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
                # 2-stage safe fold when rotated sideways/rearward: swing J1 forward first to clear LiDAR, then fold
                q_mid = q_cur.copy()
                q_mid[0] = float(self.kin.get_preset_joints(side, "ready")[0])
                seg1 = self.kin.plan_joint_trajectory(
                    q_cur,
                    q_mid,
                    max_joint_vel_rad_s=preset_vel_rad_s,
                    dt=0.05,
                    max_joint_acc_rad_s2=preset_acc_rad_s2,
                )
                seg2 = self.kin.plan_joint_trajectory(
                    q_mid,
                    q_target,
                    max_joint_vel_rad_s=preset_vel_rad_s,
                    dt=0.05,
                    max_joint_acc_rad_s2=preset_acc_rad_s2,
                )
                trajs[side] = seg1 + seg2
            else:
                trajs[side] = self.kin.plan_joint_trajectory(
                    q_cur,
                    q_target,
                    max_joint_vel_rad_s=preset_vel_rad_s,
                    dt=0.05,
                    max_joint_acc_rad_s2=preset_acc_rad_s2,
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
                # Allow upward escape from below z_floor, but strictly block any target/step dipping below z_floor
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

        # Validate EVERY waypoint for whole-robot CAD self-collision before accepting execution (escape-safe)
        if len(sides) == 2:
            col = self.collision.check_dual_trajectory(
                trajs["left"],
                trajs["right"],
                ll,
                lr,
                gl,
                gr,
                q_start_left=q_snap["left"],
                q_start_right=q_snap["right"],
            )
        else:
            s = sides[0]
            other_s = "right" if s == "left" else "left"
            col = self.collision.check_trajectory(
                s,
                trajs[s],
                q_snap[other_s],
                ll,
                lr,
                gl,
                gr,
                q_start=q_snap[s],
            )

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

        # Phase 3: re-acquire lock, re-verify safety/arm epochs & kinematic state consistency, then commit
        with self._lock:
            if (
                self.safety.estop_active
                or self.safety.watchdog_tripped
                or self._control_loop_fault is not None
                or self._control_epoch != epoch
                or any(self._arm_epoch[s] != arm_epochs[s] for s in sides)
                or any(not self._arm_joints_feedback_ok[s] for s in sides)
            ):
                msg = "机械臂预设规划期间触发急停/停止/新指令或反馈失效，已取消旧规划"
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
                float(np.max(np.abs(self._arm_q_cmd[s] - q_snap[s]))) >= 0.08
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
                self._arm_twist_filt[side] = np.zeros(6, dtype=float)
                self._arm_trajectories[side] = list(trajs[side])
                arm.tcp_vel_base = [0.0] * 6
                arm.collision_blocked = False
                arm.ik_status = "ok"
                arm.warning = None
                self._collision_pairs_by_side[side] = []
                if len(self._arm_trajectories[side]) <= 1:
                    self._step_arm_trajectory(side)
                else:
                    arm.posture_state = "transitioning"

            self._last_action_summary = f"真机平滑执行机械臂预设: {cmd.arm} -> {cmd.preset}"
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
            ok_arm, teleop_msg = self._check_console_arm_allowed_locked((side,))
            if not ok_arm:
                return ActionReceipt(request_id=req_id, ok=False, cmd=cmd.cmd, message=teleop_msg, clamped=True)
            if not self._arm_joints_feedback_ok[side]:
                msg = f"{side_cn}关节反馈丢失/过期，拒绝旋转基座"
                self._arms[side].ik_status = "feedback_lost"
                self._arms[side].warning = msg
                self._last_action_summary = msg
                return ActionReceipt(request_id=req_id, ok=False, cmd=cmd.cmd, message=msg, clamped=True)
            if self._requires_hw_arm_enable() and not self._arms[side].enabled:
                msg = f"{side_cn}未使能（可能触发过急停或看门狗保护），请确认安全后点击重新使能"
                self._arms[side].warning = msg
                self._last_action_summary = msg
                return ActionReceipt(request_id=req_id, ok=False, cmd=cmd.cmd, message=msg, clamped=True)
            epoch = self._control_epoch
            self._arm_epoch[side] += 1
            arm_epoch = self._arm_epoch[side]
            ll, lr = self._current_lift_heights()
            gl = float(self._arms["left"].gripper_width_m)
            gr = float(self._arms["right"].gripper_width_m)
            q_cur = self._arm_q_cmd[side].copy()
            q_other = self._arm_q_cmd[other_side].copy()
            was_folded = self._arms[side].posture_state == "folded"
            preset_vel_rad_s = self._preset_vel_rad_s
            preset_acc_rad_s2 = self._preset_acc_rad_s2

        raw_j1 = (
            math.radians(float(cmd.target_deg))
            if cmd.target_deg is not None
            else float(q_cur[0]) + math.radians(float(cmd.delta_deg))
        )
        q_target = q_cur.copy()
        q_target[0] = raw_j1
        q_target = self.kin.clamp_joints(q_target)
        clamped_j1 = abs(float(q_target[0]) - raw_j1) > 1e-4

        traj = self.kin.plan_joint_trajectory(
            q_cur,
            q_target,
            max_joint_vel_rad_s=preset_vel_rad_s,
            dt=0.05,
            max_joint_acc_rad_s2=preset_acc_rad_s2,
        )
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
            if (
                self.safety.estop_active
                or self.safety.watchdog_tripped
                or self._control_loop_fault is not None
                or self._control_epoch != epoch
                or self._arm_epoch[side] != arm_epoch
                or not self._arm_joints_feedback_ok[side]
            ):
                msg = "基座旋转规划期间触发急停/新指令或反馈失效，已取消"
                self._last_action_summary = msg
                return ActionReceipt(request_id=req_id, ok=False, cmd=cmd.cmd, message=msg, clamped=True)

            arm = self._arms[side]
            self._arm_twists[side] = (np.zeros(6, dtype=float), "base", 0.0)
            self._arm_twist_filt[side] = np.zeros(6, dtype=float)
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
        if cmd.mode == "stop":
            with self._lock:
                self._lift_epoch += 1
            ok, msg = self.lift_hw.stop_all(side=cmd.side)
            with self._lock:
                self._lift = self.lift_hw.get_lift_state()
                self._last_action_summary = msg
            return ActionReceipt(request_id=req_id, ok=ok, cmd=cmd.cmd, message=msg)

        cur_lift = self.lift_hw.get_lift_state()
        sides = ("left", "right") if cmd.side == "both" else (cmd.side,)
        with self._lock:
            ok_move, reason = self._can_move_locked()
            if not ok_move:
                return ActionReceipt(request_id=req_id, ok=False, cmd=cmd.cmd, message=reason)
            self._lift = cur_lift
            epoch = self._control_epoch
            lift_epoch = self._lift_epoch
            ll, lr = self._current_lift_heights()
            ql = self._arm_q_cmd["left"].copy()
            qr = self._arm_q_cmd["right"].copy()
            gl = float(self._arms["left"].gripper_width_m)
            gr = float(self._arms["right"].gripper_width_m)
            min_m = float(cur_lift.min_m)
            max_m = float(cur_lift.max_m)

        # Compute per-column target heights independently (never average left/right on dual step!)
        if cmd.mode == "rezero":
            raw_l = min_m if "left" in sides else ll
            raw_r = min_m if "right" in sides else lr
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

        target_l = round(max(min_m, min(max_m, raw_l)), 4)
        target_r = round(max(min_m, min(max_m, raw_r)), 4)
        clamped_pre = abs(target_l - raw_l) > 1e-5 or abs(target_r - raw_r) > 1e-5

        # Whole-robot CAD collision pre-check across the full lift sweep (including async column speeds)
        col = self.collision.check_lift_trajectory(ql, qr, ll, target_l, lr, target_r, gl, gr)
        if col.colliding:
            msg = f"升降路径碰撞拦截: {col.reason}"
            pairs = self._format_collision_pairs(col.violations, col.worst_pair, col.reason)
            with self._lock:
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

        def _compensate_lift_abort(abort_msg: str) -> ActionReceipt:
            try:
                self.lift_hw.stop_all(side=cmd.side)
            except Exception:
                pass
            with self._lock:
                self._lift = self.lift_hw.get_lift_state()
                self._last_action_summary = abort_msg
            return ActionReceipt(
                request_id=req_id,
                ok=False,
                cmd=cmd.cmd,
                message=abort_msg,
                clamped=True,
            )

        if not self._lift_dispatch_allowed(epoch, lift_epoch):
            cancel_msg = "升降下发前已触发急停/看门狗/停止，已取消执行"
            with self._lock:
                self._last_action_summary = cancel_msg
            return ActionReceipt(
                request_id=req_id,
                ok=False,
                cmd=cmd.cmd,
                message=cancel_msg,
                clamped=True,
            )

        # Record pre-lift baseline clearance so runtime guard never false-stops on unchanged static margins
        pre_lift_res = self.collision.check_configuration(ql, qr, ll, lr, gl, gr)
        with self._lock:
            self._lift_baseline_clearance_m = (
                pre_lift_res.min_clearance_m if pre_lift_res.colliding else None
            )
            self._lift_baseline_pairs = (
                {v.split("(", 1)[0] for v in pre_lift_res.violations} if pre_lift_res.colliding else set()
            )

        if cmd.mode == "rezero":
            ok, msg = self.lift_hw.rezero(side=cmd.side)
            clamped = False
        elif cmd.side == "both" and abs(target_l - target_r) >= 1e-4:
            # Independent targets (e.g. unequal starting heights + step):
            # Re-verify safety epoch AND column acceptance immediately before EACH column's move_to() RPC!
            ok_l, msg_l, cl_l = self.lift_hw.move_to(target_l, side="left")
            if not self._lift_dispatch_allowed(epoch, lift_epoch):
                return _compensate_lift_abort("升降执行期间触发急停/看门狗/停止，已取消右柱下发并执行补偿停柱")
            if not ok_l:
                return _compensate_lift_abort(f"左柱下发失败，已中止双柱协同运动: {msg_l}")
            ok_r, msg_r, cl_r = self.lift_hw.move_to(target_r, side="right")
            if not self._lift_dispatch_allowed(epoch, lift_epoch):
                return _compensate_lift_abort("升降执行期间触发急停/看门狗/停止，已执行补偿停柱")
            if not ok_r:
                return _compensate_lift_abort(f"右柱下发失败，已执行双柱补偿停柱: {msg_r}")
            ok = True
            clamped = bool(clamped_pre or cl_l or cl_r)
            msg = f"左柱->{target_l * 100:.1f}cm / 右柱->{target_r * 100:.1f}cm"
        else:
            single_target = target_l if cmd.side in ("left", "both") else target_r
            ok, msg, cl_hw = self.lift_hw.move_to(single_target, side=cmd.side)
            clamped = bool(clamped_pre or cl_hw)

        # Post-RPC safety epoch check: compensate immediately if E-Stop/watchdog/stop occurred while RPC was in flight
        if not self._lift_dispatch_allowed(epoch, lift_epoch):
            return _compensate_lift_abort("升降执行期间触发急停/看门狗/停止，已执行补偿停柱")

        with self._lock:
            self._lift = self.lift_hw.get_lift_state()
            self._collision_pairs_by_side["left"] = []
            self._collision_pairs_by_side["right"] = []
            self._last_action_summary = msg
        return ActionReceipt(
            request_id=req_id,
            ok=ok,
            cmd=cmd.cmd,
            message=msg,
            clamped=clamped,
        )

    def _exec_nav_goal(self, req_id: str, cmd: NavGoalCommand) -> ActionReceipt:
        with self._lock:
            ctrl_epoch = self._control_epoch
            nav_epoch = self._nav_epoch
            ok_move, reason = self._can_move_locked()
            if not ok_move:
                return ActionReceipt(request_id=req_id, ok=False, cmd=cmd.cmd, message=reason)
            self._vel_cmd_expire_mono = 0.0
            self._base_manual_active = False
            pose = self._base.pose.model_copy()

        try:
            self.ros.publish_nav_goal(cmd.x, cmd.y, cmd.yaw)
        except Exception as exc:
            msg = f"下发导航目标失败: {exc}"
            with self._lock:
                self._last_action_summary = msg
            return ActionReceipt(request_id=req_id, ok=False, cmd=cmd.cmd, message=msg)

        invalidated = False
        cancel_msg = "导航下发期间已触发取消/看门狗/急停，已执行补偿取消"
        summary = ""
        with self._lock:
            if (
                self.safety.estop_active
                or self.safety.watchdog_tripped
                or self._control_loop_fault is not None
                or self._control_epoch != ctrl_epoch
                or self._nav_epoch != nav_epoch
            ):
                invalidated = True
                self._nav.status = "canceled"
                self._nav.path_xy_map = []
                self._last_action_summary = cancel_msg
            else:
                self._robot_mode = "nav"
                self._nav_goal_sent_mono = time.monotonic()
                self._nav = NavState(
                    status="navigating",
                    goal=Pose2D(x=round(cmd.x, 3), y=round(cmd.y, 3), yaw=round(cmd.yaw, 3)),
                    goal_label=cmd.label,
                    remaining_distance_m=round(math.hypot(cmd.x - pose.x, cmd.y - pose.y), 2),
                    path_xy_map=[[pose.x, pose.y], [round(cmd.x, 3), round(cmd.y, 3)]],
                    active_map_name=self._nav.active_map_name,
                    localization_lost=self._nav.localization_lost,
                    mapping_active=False,
                    map_progress_pct=self._nav.map_progress_pct,
                    navis_status_text=self._nav.navis_status_text,
                )
                summary = f"下发真机导航目标 {cmd.label or f'({cmd.x:.2f}, {cmd.y:.2f})'}"
                self._last_action_summary = summary

        if invalidated:
            try:
                self.ros.cancel_nav()
            except Exception:
                pass
            try:
                self.ros.publish_cmd_vel(0.0, 0.0, 0.0)
            except Exception:
                pass
            return ActionReceipt(
                request_id=req_id,
                ok=False,
                cmd=cmd.cmd,
                message=cancel_msg,
            )

        return ActionReceipt(request_id=req_id, ok=True, cmd=cmd.cmd, message=summary)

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
                if not self._arm_joints_feedback_ok[side]:
                    warnings.append(f"{label}关节反馈丢失/过期")
                if self._arms[side].collision_blocked and self._arms[side].warning:
                    warnings.append(f"{label}: {self._arms[side].warning}")
                if self._arms[side].gripper_fault:
                    warnings.append(f"{label}夹爪告警: {self._arms[side].gripper_fault}")
            if self._lidar.blocked_directions:
                warnings.append(f"近距障碍: {','.join(self._lidar.blocked_directions)}")
            if not self._base.online:
                warnings.append("底盘未在线")
            if self._base.fault_code != 0:
                warnings.append(f"底盘故障码: {self._base.fault_code}")
            if self._nav.localization_lost:
                warnings.append("导航定位丢失，请重设初始位姿")
            if self._lift.warning:
                warnings.append(self._lift.warning)
            if self._requires_hw_arm_enable():
                for s, label in (("left", "左臂"), ("right", "右臂")):
                    if not self._arms[s].enabled:
                        warnings.append(f"{label}未使能（请确认安全后点击重新使能）")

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

            map_meta = self.ros.get_map_meta()
            teleop_state: TeleopState = self.teleop_bridge.get_state()
            if teleop_state.last_error:
                warnings.append(teleop_state.last_error)
            any_traj = bool(self._arm_trajectories["left"] or self._arm_trajectories["right"])
            action_state = "ESTOP" if self.safety.estop_active else ("BUSY" if any_traj else "READY")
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
                    collision_pairs=collision_pairs,
                    ik_error_active=ik_err_active,
                    active_warnings=warnings,
                ),
                teleop=teleop_state,
            )

    def get_camera_jpeg(self, camera_id: str, depth: bool = False) -> bytes:
        if camera_id not in CAMERA_IDS:
            camera_id = "scene"
        if self.camera_hw is not None:
            return self.camera_hw.get_camera_jpeg(camera_id, depth=depth)
        return self.ros.get_camera_jpeg(camera_id, depth=depth)

    def query_depth(self, camera_id: str, u: float, v: float) -> DepthQueryResponse:
        if camera_id not in CAMERA_IDS:
            return DepthQueryResponse(camera_id=camera_id, u=u, v=v, valid=False)
        if self.camera_hw is not None:
            return self.camera_hw.query_depth(camera_id, u, v)
        return self.ros.query_depth(camera_id, u, v)

    def get_map_meta(self) -> OccupancyMapMeta:
        return self.ros.get_map_meta()

    def get_map_png(self) -> bytes:
        return self.ros.get_map_png()

    def engage_estop(self, reason: str = "operator") -> dict[str, Any]:
        stop_results: dict[str, dict[str, Any]] = {}
        with self._lock:
            self._estop_stopping_count += 1
            self._estop_state = "STOPPING"
            self._control_epoch += 1
            self._nav_epoch += 1
            self._lift_epoch += 1
            self.safety.engage_estop(reason)
            self._vel_cmd_expire_mono = 0.0
            self._reset_base_motion_state()
            self._base.vx = self._base.vy = self._base.wz = 0.0
            self._base.steering_mode = "idle"
            self._base_manual_active = False
            self._clear_arm_twists()
            for side in ("left", "right"):
                self._gripper_ctrl[side].halt_on_estop(self._arms[side].gripper_width_m)
                self._arms[side].gripper_state = self._gripper_ctrl[side].state
            self._estop_zero_sent = True
            if self._nav.status == "navigating":
                self._nav.status = "canceled"
                self._nav.path_xy_map = []

        # Stop every actuator outside self._lock so slow/failing stop RPCs never deadlock or hide errors
        try:
            # Always stop Wi-Fi teleop BEFORE arms_hw.stop_all() so piper_arm_trial never fights hold_all()
            if self._teleop_sides or self.teleop_bridge.is_active():
                try:
                    t_ok, t_msg = self.teleop_bridge.stop()
                    stop_results["teleop"] = {
                        "ok": bool(t_ok),
                        "status": "confirmed" if t_ok else "failed",
                        "message": str(t_msg),
                    }
                except Exception as exc:
                    stop_results["teleop"] = {"ok": False, "status": "failed", "message": str(exc)}
                with self._lock:
                    self._teleop_sides.clear()

            try:
                self.ros.publish_cmd_vel(0.0, 0.0, 0.0)
                if hasattr(self.ros, "get_last_base_stop_detail"):
                    b_ok, b_level, b_msg = self.ros.get_last_base_stop_detail()
                    stop_results["base"] = {"ok": bool(b_ok), "status": b_level, "message": str(b_msg)}
                elif hasattr(self.ros, "get_last_base_stop_status"):
                    b_ok, b_msg = self.ros.get_last_base_stop_status()
                    stop_results["base"] = {
                        "ok": bool(b_ok),
                        "status": "sent_unconfirmed" if b_ok else "failed",
                        "message": str(b_msg),
                    }
                else:
                    stop_results["base"] = {"ok": True, "status": "sent_unconfirmed", "message": "零速已下发"}
            except Exception as exc:
                stop_results["base"] = {"ok": False, "status": "failed", "message": str(exc)}

            try:
                self.ros.cancel_nav()
                if hasattr(self.ros, "get_last_nav_cancel_detail"):
                    n_ok, n_level, n_msg = self.ros.get_last_nav_cancel_detail()
                    stop_results["nav"] = {"ok": bool(n_ok), "status": n_level, "message": str(n_msg)}
                elif hasattr(self.ros, "get_last_nav_cancel_status"):
                    n_ok, n_msg = self.ros.get_last_nav_cancel_status()
                    stop_results["nav"] = {
                        "ok": bool(n_ok),
                        "status": "confirmed" if n_ok else "failed",
                        "message": str(n_msg or ("导航取消已确认" if n_ok else "导航取消失败")),
                    }
                else:
                    stop_results["nav"] = {"ok": True, "status": "sent_unconfirmed", "message": "导航取消已下发"}
            except Exception as exc:
                stop_results["nav"] = {"ok": False, "status": "failed", "message": str(exc)}

            try:
                arms_res = self.arms_hw.stop_all()
                if isinstance(arms_res, tuple) and len(arms_res) >= 2:
                    a_ok = bool(arms_res[0])
                    stop_results["arms"] = {
                        "ok": a_ok,
                        "status": "confirmed" if a_ok else "failed",
                        "message": str(arms_res[1]),
                    }
                else:
                    stop_results["arms"] = {"ok": True, "status": "confirmed", "message": "双臂已停机"}
            except Exception as exc:
                stop_results["arms"] = {"ok": False, "status": "failed", "message": str(exc)}

            try:
                lift_res = self.lift_hw.stop_all()
                if isinstance(lift_res, tuple) and len(lift_res) >= 2:
                    l_ok = bool(lift_res[0])
                    stop_results["lift"] = {
                        "ok": l_ok,
                        "status": "confirmed" if l_ok else "failed",
                        "message": str(lift_res[1]),
                    }
                else:
                    stop_results["lift"] = {"ok": True, "status": "confirmed", "message": "升降柱已停止"}
            except Exception as exc:
                stop_results["lift"] = {"ok": False, "status": "failed", "message": str(exc)}

            errors = [f"{name}: {res['message']}" for name, res in stop_results.items() if not res["ok"]]
            all_ok = len(errors) == 0
            report = {
                "ok": all_ok,
                "estop_active": True,
                "estop_state": "FAULT" if self._control_loop_fault is not None else "ESTOP",
                "stop_results": stop_results,
                "errors": errors,
            }
        finally:
            with self._lock:
                self._estop_stopping_count = max(0, self._estop_stopping_count - 1)
                if self._estop_stopping_count == 0:
                    self._estop_state = "FAULT" if self._control_loop_fault is not None else "ESTOP"
                self._lift = self.lift_hw.get_lift_state()
                if "report" in locals():
                    self._last_estop_results = report
                    if report["ok"]:
                        self._last_action_summary = f"真机紧急停止 ({reason})"
                    else:
                        self._last_action_summary = (
                            f"真机急停部分失败 ({reason}): {'；'.join(report['errors'])}"
                        )
        return report

    def release_estop(self) -> bool:
        with self._lock:
            if self._control_loop_fault is not None:
                self._estop_state = "FAULT"
                self._last_action_summary = (
                    f"控制循环故障锁定，无法解除急停: {self._control_loop_fault}"
                )
                return False
            if self._estop_stopping_count > 0 or self._estop_state == "STOPPING":
                self._last_action_summary = "急停仍在执行中，暂不可解除急停"
                return False
            if self._estop_state == "RELEASING":
                self._last_action_summary = "急停解除正在执行中，请稍候"
                return False
            self._estop_state = "RELEASING"
            try:
                self._clear_arm_twists()
                self._arm_overtorque_s = {"left": 0.0, "right": 0.0}
                self._arm_stall_s = {"left": 0.0, "right": 0.0}
                self.safety.release_estop()
                self._estop_zero_sent = False
                self._watchdog_stop_sent = False
                self.arms_hw.enable_all()
                self._sync_from_hardware(reset_setpoints=True)
                self._estop_state = "FAULT" if self._control_loop_fault is not None else "READY"
                if self._estop_state == "FAULT":
                    self.safety.engage_estop(f"control_loop_fault: {self._control_loop_fault}")
                    return False
                disabled_sides = [
                    "左臂" if s == "left" else "右臂"
                    for s in ("left", "right")
                    if self._requires_hw_arm_enable() and not self._arms[s].enabled
                ]
                if disabled_sides:
                    self._last_action_summary = (
                        f"已清除急停，但{'、'.join(disabled_sides)}仍未使能（请扶稳至安全位置后重试「清错恢复」）"
                    )
                else:
                    self._last_action_summary = "已清错并恢复双臂使能，系统就绪"
                return True
            except Exception as exc:
                self.safety.engage_estop(f"release_failed: {exc}")
                self._estop_state = "ESTOP"
                self._last_action_summary = f"解除急停失败: {exc}"
                return False

    # --- Navis / remote map management ---

    def list_remote_maps(self) -> list[RemoteMapInfo]:
        if not hasattr(self.ros, "list_remote_maps"):
            return []
        raw_maps = self.ros.list_remote_maps()
        return [RemoteMapInfo.model_validate(item) for item in raw_maps]

    def select_remote_map(self, map_name: str, start_nav: bool = False) -> dict[str, Any]:
        if not hasattr(self.ros, "select_map"):
            return super().select_remote_map(map_name, start_nav=start_nav)
        res = self.ros.select_map(map_name, start_nav=start_nav)
        with self._lock:
            if res.get("ok"):
                self._nav.active_map_name = map_name
                if start_nav:
                    self._robot_mode = "nav"
                    self._nav.mapping_active = False
            self._last_action_summary = str(res.get("message") or f"选择地图 {map_name}")
        return res

    def finish_mapping(self, map_name: str) -> dict[str, Any]:
        if not hasattr(self.ros, "finish_and_save_mapping"):
            return super().finish_mapping(map_name)
        res = self.ros.finish_and_save_mapping(map_name)
        with self._lock:
            self._nav.mapping_active = False
            if res.get("loaded_remote"):
                self._nav.active_map_name = map_name
            self._last_action_summary = str(res.get("message") or f"保存建图 {map_name}")
        return res

    def reset_live_map(self) -> dict[str, Any]:
        if not hasattr(self.ros, "reset_live_map"):
            return super().reset_live_map()
        res = self.ros.reset_live_map()
        with self._lock:
            self._last_action_summary = str(res.get("message") or "已重置实时地图")
        return res
