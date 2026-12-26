"""Real-time telemetry schemas streamed from robot_portal -> mac_console -> browser."""

from __future__ import annotations

from typing import Literal, Optional

from pydantic import BaseModel, Field


class Pose2D(BaseModel):
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0


class Pose6D(BaseModel):
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0


class ArmDeltaFeedback(BaseModel):
    dx_mm: float = 0.0
    dy_mm: float = 0.0
    dz_mm: float = 0.0
    dyaw_deg: float = 0.0
    note: str = ""


class BaseState(BaseModel):
    pose: Pose2D = Field(default_factory=Pose2D)
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    steering_mode: Literal["idle", "holonomic", "omni", "spin"] = "idle"
    wheel_steering_rad: list[float] = Field(default_factory=lambda: [0.0, 0.0, 0.0, 0.0])
    wheel_spin_rad: list[float] = Field(default_factory=lambda: [0.0, 0.0, 0.0, 0.0])
    online: bool = True
    control_mode: str = "can"
    fault_code: int = 0
    battery_voltage_v: float = 48.0


class LidarState(BaseModel):
    # 8 directions matching SECTOR_LABELS: F, FL, L, BL, B, BR, R, FR
    sectors_m: list[float] = Field(default_factory=lambda: [5.0] * 8)
    blocked_directions: list[str] = Field(default_factory=list)
    # Downsampled 2D scan points in map frame [[x, y], ...] for map overlay
    scan_xy_map: list[list[float]] = Field(default_factory=list)


class ArmState(BaseModel):
    side: Literal["left", "right"]
    enabled: bool = True
    joints_rad: list[float] = Field(default_factory=lambda: [0.0] * 6)
    end_pose: Pose6D = Field(default_factory=Pose6D)
    tcp_vel_base: list[float] = Field(default_factory=lambda: [0.0] * 6)
    gripper_width_m: float = 0.07
    gripper_pct: float = 87.5
    gripper_force_n: float = 0.0
    gripper_force_threshold_n: float = 1.2
    gripper_state: Literal["open", "closing", "holding", "closed_empty", "positioning"] = "closed_empty"
    gripper_fault: Optional[str] = None
    deg_from_down: float = 0.0
    posture_state: Literal["folded", "transitioning", "ready"] = "folded"
    manipulability: float = 0.0
    min_singular_value: float = 0.0
    collision_blocked: bool = False
    ik_status: Literal[
        "ok",
        "relaxed",
        "singularity",
        "limit",
        "rejected_ik",
        "rejected_collision",
        "diverged",
        "feedback_lost",
    ] = "ok"
    warning: Optional[str] = None
    last_delta: ArmDeltaFeedback = Field(default_factory=ArmDeltaFeedback)


class LiftAxisState(BaseModel):
    online: bool = True
    initialized: bool = True
    height_m: float = 0.25
    target_m: float = 0.25
    moving: bool = False
    reached: bool = True
    fault: bool = False
    fault_text: str = ""


class LiftState(BaseModel):
    height_m: float = 0.25
    min_m: float = 0.0
    max_m: float = 0.5
    moving: bool = False
    online: bool = True
    initialized: bool = True
    left: Optional[LiftAxisState] = None
    right: Optional[LiftAxisState] = None
    warning: Optional[str] = None


class NavState(BaseModel):
    status: Literal["idle", "navigating", "arrived", "stuck", "canceled"] = "idle"
    goal: Optional[Pose2D] = None
    goal_label: Optional[str] = None
    remaining_distance_m: float = 0.0
    path_xy_map: list[list[float]] = Field(default_factory=list)
    active_map_name: Optional[str] = None
    localization_lost: bool = False
    mapping_active: bool = False
    map_progress_pct: int = 0
    navis_status_text: str = ""


class SafetyState(BaseModel):
    estop_active: bool = False
    watchdog_tripped: bool = False
    dual_arm_gap_m: float = 0.40
    gap_warn: bool = False
    self_collision_active: bool = False
    collision_pairs: list[str] = Field(default_factory=list)
    ik_error_active: bool = False
    active_warnings: list[str] = Field(default_factory=list)


class TeleopArmState(BaseModel):
    side: Literal["left", "right"]
    leader_online: bool = False
    leader_hz: float = 0.0
    phase: Literal[
        "idle",
        "starting",
        "ready",
        "arming",
        "aligning",
        "active",
        "high_follow",
        "hold",
        "error",
    ] = "idle"
    align_error_deg: Optional[float] = None
    gripper_forwarding: bool = False
    last_message: str = ""


class TeleopState(BaseModel):
    active: bool = False
    control_source: Literal["console", "teleop"] = "console"
    leader_host: str = "192.168.1.149"
    high_follow: bool = True
    slow_align: bool = True
    leader_online: bool = False
    left: TeleopArmState = Field(default_factory=lambda: TeleopArmState(side="left"))
    right: TeleopArmState = Field(default_factory=lambda: TeleopArmState(side="right"))
    last_error: Optional[str] = None
    summary: str = "控制台控制"


class TelemetryFrame(BaseModel):
    type: Literal["telemetry"] = "telemetry"
    timestamp_ms: int
    backend_mode: Literal["mock", "real"] = "mock"
    connected: bool = True
    battery_pct: float = 92.0
    robot_mode: Literal["mapping", "nav", "idle"] = "mapping"
    map_version: int = 1
    action_state: Literal["READY", "BUSY", "ESTOP", "ERROR"] = "READY"
    last_action_summary: str = "系统就绪"
    base: BaseState = Field(default_factory=BaseState)
    lidar: LidarState = Field(default_factory=LidarState)
    left_arm: ArmState = Field(default_factory=lambda: ArmState(side="left"))
    right_arm: ArmState = Field(default_factory=lambda: ArmState(side="right"))
    lift: LiftState = Field(default_factory=LiftState)
    nav: NavState = Field(default_factory=NavState)
    safety: SafetyState = Field(default_factory=SafetyState)
    teleop: TeleopState = Field(default_factory=TeleopState)
