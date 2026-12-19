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
    # Continuous 6-DoF TCP differential velocity wrt arm base frame (m/s & rad/s)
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


class ArmPresetCommand(BaseModel):
    cmd: Literal["arm_preset"] = "arm_preset"
    arm: Literal["left", "right", "both"] = "both"
    preset: Literal["home", "stow", "top_down", "lift_test"]


class LiftCommand(BaseModel):
    cmd: Literal["lift"] = "lift"
    mode: Literal["step", "target", "preset"] = "step"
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


CommandPayload = Union[
    HeartbeatPing,
    EStopCommand,
    RobotModeCommand,
    BaseMoveCommand,
    ArmTwistCommand,
    ArmDeltaCommand,
    ArmGripperCommand,
    ArmPresetCommand,
    LiftCommand,
    NavGoalCommand,
    NavCancelCommand,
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
