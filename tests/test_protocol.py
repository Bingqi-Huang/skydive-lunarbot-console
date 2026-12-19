"""Unit tests for shared Pydantic v2 protocol contracts."""

from __future__ import annotations

from shared.protocol import (
    ArmDeltaCommand,
    ArmTwistCommand,
    BaseMoveCommand,
    CommandEnvelope,
    EStopCommand,
    NavGoalCommand,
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


def test_command_discriminator_parsing() -> None:
    samples = [
        {"request_id": "1", "payload": {"cmd": "base_move", "vx": 0.3, "vy": 0.15, "wz": -0.4}},
        {"request_id": "2", "payload": {"cmd": "arm_twist", "arm": "left", "vx": 0.05, "wz": 0.4}},
        {"request_id": "3", "payload": {"cmd": "arm_delta", "arm": "left", "frame": "base", "dz": -0.02}},
        {"request_id": "4", "payload": {"cmd": "nav_goal", "x": 1.2, "y": -0.5, "label": "茶水间"}},
        {"request_id": "5", "payload": {"cmd": "estop", "engage": True}},
    ]
    parsed = [CommandEnvelope.model_validate(s) for s in samples]
    assert isinstance(parsed[0].payload, BaseMoveCommand)
    assert not hasattr(parsed[0].payload, "mode")
    assert isinstance(parsed[1].payload, ArmTwistCommand)
    assert isinstance(parsed[2].payload, ArmDeltaCommand)
    assert isinstance(parsed[3].payload, NavGoalCommand)
    assert isinstance(parsed[4].payload, EStopCommand)
