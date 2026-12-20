"""Unit tests for shared Pydantic v2 protocol contracts."""

from __future__ import annotations

from shared.protocol import (
    ArmDeltaCommand,
    ArmTwistCommand,
    BaseMoveCommand,
    CommandEnvelope,
    EStopCommand,
    LiftAxisState,
    LiftCommand,
    LiftState,
    NavGoalCommand,
    NavInitialPoseCommand,
    RobotModeCommand,
    TelemetryFrame,
)


def test_telemetry_roundtrip() -> None:
    frame = TelemetryFrame(timestamp_ms=1700000000000)
    raw = frame.model_dump_json()
    restored = TelemetryFrame.model_validate_json(raw)
    assert restored.type == "telemetry"
    assert len(restored.lidar.sectors_m) == 8
    assert restored.left_arm.side == "left"
    assert restored.right_arm.side == "right"
    assert restored.lift.online is True
    assert restored.lift.initialized is True

    dual_lift = LiftState(
        height_m=0.32,
        min_m=0.0,
        max_m=0.69,
        moving=True,
        online=True,
        initialized=False,
        left=LiftAxisState(height_m=0.30, target_m=0.35, initialized=False, fault=False),
        right=LiftAxisState(height_m=0.34, target_m=0.35, initialized=True, fault=True, fault_text="过载"),
        warning="右升降柱故障: 过载",
    )
    frame_dual = TelemetryFrame(timestamp_ms=1700000000001, lift=dual_lift)
    restored_dual = TelemetryFrame.model_validate_json(frame_dual.model_dump_json())
    assert restored_dual.lift.left is not None and restored_dual.lift.left.height_m == 0.30
    assert restored_dual.lift.right is not None and restored_dual.lift.right.fault_text == "过载"
    assert restored_dual.lift.warning == "右升降柱故障: 过载"


def test_command_discriminator_parsing() -> None:
    samples = [
        {"request_id": "1", "payload": {"cmd": "base_move", "vx": 0.3, "vy": 0.15, "wz": -0.4}},
        {"request_id": "2", "payload": {"cmd": "arm_twist", "arm": "left", "vx": 0.05, "wz": 0.4}},
        {"request_id": "3", "payload": {"cmd": "arm_delta", "arm": "left", "frame": "base", "dz": -0.02}},
        {"request_id": "4", "payload": {"cmd": "nav_goal", "x": 1.2, "y": -0.5, "label": "茶水间"}},
        {"request_id": "5", "payload": {"cmd": "estop", "engage": True}},
        {"request_id": "6", "payload": {"cmd": "nav_initial_pose", "x": 0.3, "y": -0.4, "yaw": 1.57}},
        {"request_id": "7", "payload": {"cmd": "robot_mode", "mode": "nav", "map_name": "xbt"}},
        {"request_id": "8", "payload": {"cmd": "lift", "mode": "rezero", "side": "left"}},
        {"request_id": "9", "payload": {"cmd": "lift", "mode": "stop", "side": "both"}},
        {"request_id": "10", "payload": {"cmd": "lift", "mode": "step", "delta_m": 0.05}},
    ]
    parsed = [CommandEnvelope.model_validate(s) for s in samples]
    assert isinstance(parsed[0].payload, BaseMoveCommand)
    assert not hasattr(parsed[0].payload, "mode")
    assert isinstance(parsed[1].payload, ArmTwistCommand)
    assert isinstance(parsed[2].payload, ArmDeltaCommand)
    assert isinstance(parsed[3].payload, NavGoalCommand)
    assert isinstance(parsed[4].payload, EStopCommand)
    assert isinstance(parsed[5].payload, NavInitialPoseCommand)
    assert isinstance(parsed[6].payload, RobotModeCommand) and parsed[6].payload.map_name == "xbt"
    assert isinstance(parsed[7].payload, LiftCommand) and parsed[7].payload.mode == "rezero" and parsed[7].payload.side == "left"
    assert isinstance(parsed[8].payload, LiftCommand) and parsed[8].payload.mode == "stop" and parsed[8].payload.side == "both"
    assert isinstance(parsed[9].payload, LiftCommand) and parsed[9].payload.side == "both"
