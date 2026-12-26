"""Downstream control commands & structured action receipts."""

from __future__ import annotations

from typing import Literal, Optional, Union

from pydantic import BaseModel, Field


class HeartbeatPing(BaseModel):
    cmd: Literal["heartbeat"] = "heartbeat"
    client_ts_ms: int = 0


class EStopCommand(BaseModel):
    cmd: Literal["estop"] = "estop"
    engage: bool = True
    reason: str = "operator"


class RobotModeCommand(BaseModel):
    cmd: Literal["robot_mode"] = "robot_mode"
    mode: Literal["mapping", "nav", "idle"]
    map_name: Optional[str] = None


class BaseMoveCommand(BaseModel):
    cmd: Literal["base_move"] = "base_move"
    # Continuous holonomic velocity vector in robot body frame (m/s & rad/s)
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    duration_s: float = Field(default=0.22, ge=0.05, le=1.0)


class ArmTwistCommand(BaseModel):
    cmd: Literal["arm_twist"] = "arm_twist"
    arm: Literal["left", "right"]
    frame: Literal["base", "tool"] = "base"
    # Continuous 6-DoF fingertip TCP differential velocity in arm base or intuitive tool frame (m/s & rad/s)
    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0
    wx: float = 0.0
    wy: float = 0.0
    wz: float = 0.0
    duration_s: float = Field(default=0.22, ge=0.05, le=1.0)


class ArmDeltaCommand(BaseModel):
    cmd: Literal["arm_delta"] = "arm_delta"
    arm: Literal["left", "right"]
    frame: Literal["base", "tool"] = "base"
    dx: float = 0.0
    dy: float = 0.0
    dz: float = 0.0
    droll: float = 0.0
    dpitch: float = 0.0
    dyaw: float = 0.0
    speed_ratio: float = Field(default=0.5, ge=0.05, le=1.0)


class ArmGripperCommand(BaseModel):
    cmd: Literal["arm_gripper"] = "arm_gripper"
    arm: Literal["left", "right"]
    action: Literal["open", "close", "set_width"]
    width_m: Optional[float] = Field(default=None, ge=0.0, le=0.10)
    force_n: Optional[float] = Field(default=None, ge=0.5, le=3.0)


class ArmPresetCommand(BaseModel):
    cmd: Literal["arm_preset"] = "arm_preset"
    arm: Literal["left", "right", "both"] = "both"
    preset: Literal[
        "ready",
        "fold",
        "home",
        "stow",
        "top_down",
        "lift_test",
        "look_forward",
        "look_inward",
        "look_outward",
    ]


class ArmBaseYawCommand(BaseModel):
    """Smooth collision-checked rotation of arm base joint J1 (hardware range +-149.5 deg)."""

    cmd: Literal["arm_base_yaw"] = "arm_base_yaw"
    arm: Literal["left", "right"]
    delta_deg: float = Field(default=0.0, ge=-180.0, le=180.0)
    target_deg: Optional[float] = Field(default=None, ge=-150.0, le=150.0)


class ArmTeleopCommand(BaseModel):
    """Toggle dual-arm CAN control ownership between Web Console and Wi-Fi leader teleoperation."""

    cmd: Literal["arm_teleop"] = "arm_teleop"
    enable: bool
    arms: Literal["both", "left", "right"] = "both"
    high_follow: bool = True
    slow_align: bool = True
    leader_host: Optional[str] = None


class LiftCommand(BaseModel):
    cmd: Literal["lift"] = "lift"
    mode: Literal["step", "target", "preset", "rezero", "stop"] = "step"
    side: Literal["both", "left", "right"] = "both"
    delta_m: float = 0.0
    target_m: Optional[float] = None
    preset: Optional[Literal["travel", "table", "high"]] = None


class NavGoalCommand(BaseModel):
    cmd: Literal["nav_goal"] = "nav_goal"
    x: float
    y: float
    yaw: float = 0.0
    label: Optional[str] = None


class NavCancelCommand(BaseModel):
    cmd: Literal["nav_cancel"] = "nav_cancel"


class NavInitialPoseCommand(BaseModel):
    cmd: Literal["nav_initial_pose"] = "nav_initial_pose"
    x: float
    y: float
    yaw: float = 0.0


CommandPayload = Union[
    HeartbeatPing,
    EStopCommand,
    RobotModeCommand,
    BaseMoveCommand,
    ArmTwistCommand,
    ArmDeltaCommand,
    ArmGripperCommand,
    ArmPresetCommand,
    ArmBaseYawCommand,
    ArmTeleopCommand,
    LiftCommand,
    NavGoalCommand,
    NavCancelCommand,
    NavInitialPoseCommand,
]


class CommandEnvelope(BaseModel):
    request_id: str = Field(default="req")
    payload: CommandPayload = Field(discriminator="cmd")


class ActionReceipt(BaseModel):
    type: Literal["receipt"] = "receipt"
    request_id: str
    ok: bool
    cmd: str
    message: str = ""
    clamped: bool = False
    details: dict = Field(default_factory=dict)
