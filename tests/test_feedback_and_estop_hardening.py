"""Permanent regression tests for Round 3 safety hardening:

- Strict commanded vs measured feedback separation + freshness timestamps (joints & gripper)
- Watchdog rising-edge single-shot stop RPCs + gripper freeze (Real & Mock)
- Thermal / overcurrent gripper protection before first command (close, set_width, retighten)
- E-Stop state machine (READY -> STOPPING -> ESTOP -> RELEASING -> READY / FAULT)
- Honest stop-confirmation reporting for offline Navis WS & failed ROS 2 Nav2 CancelGoal
- Per-arm epoch invalidation when ArmTwist stop/motion arrives during off-lock preset planning
- Dual-lift partial rejection abort & right-side compensation stop
- Preflight offline / faulted chassis rejection & stale RGB/depth JPEG placeholder fallback
- macOS Bash 3.2 set -u empty-array compatibility in scripts/install_all_services.sh
- Navis credential environment variable override
"""

from __future__ import annotations

import os
import subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from threading import Event
from types import SimpleNamespace

import numpy as np
import pytest
from fastapi.testclient import TestClient

from robot_portal.backends import MockRobotBackend, NavisAdapter, PiperXHardwareAdapter, RosCameraAdapter
from robot_portal.config import load_robot_config
from robot_portal.main import create_portal_app
from scripts.preflight_real_robot import (
    TestClientPortalProbeClient,
    is_placeholder_jpeg,
    run_preflight,
)
from shared.protocol import (
    ArmGripperCommand,
    ArmPresetCommand,
    ArmTwistCommand,
    CommandEnvelope,
    HeartbeatPing,
    LiftCommand,
    NavCancelCommand,
)
from tests.test_navis_adapter import FakeNavisHttp
from tests.test_real_deploy_artifacts import FakeRealPortalBackend
from tests.test_safety_hardening import _make_real_stack


def _send(backend, cmd):
    return backend.handle_command(CommandEnvelope(payload=cmd))


def test_joint_and_gripper_feedback_missing_never_fakes_measured_state() -> None:
    b, _ = _make_real_stack((300, 300))
    b.start()
    try:
        # 1. Missing joint feedback: send_joint_target must not overwrite measured _last_joints
        a_joint = PiperXHardwareAdapter(b.config)
        a_joint.driver = "pyagxarm"
        move_calls: list[list[float]] = []
        a_joint._handles["left"] = SimpleNamespace(
            get_joint_angles=lambda: None,
            move_j=lambda q: move_calls.append(list(q)),
        )
        a_joint._enabled["left"] = True
        b.arms_hw.read_arm_state = a_joint.read_arm_state
        b.arms_hw.send_joint_target = a_joint.send_joint_target

        b.step(0.05)
        t_lost = b.get_telemetry().left_arm
        assert t_lost.ik_status == "feedback_lost"
        rec = _send(b, ArmPresetCommand(arm="left", preset="ready"))
        assert rec.ok is False
        assert move_calls == []

        # 2. Missing gripper feedback: close is refused and never reaches closed_empty without samples
        a_grip = PiperXHardwareAdapter(b.config)
        a_grip.driver = "pyagxarm"
        grip_calls: list[dict] = []
        q_fold = [0.0, 0.0, 0.0, 0.64, 0.0, 0.0]
        a_grip._handles["left"] = SimpleNamespace(
            get_joint_angles=lambda: q_fold,
            move_gripper_m=lambda **kw: grip_calls.append(kw),
        )
        a_grip._effectors["left"] = SimpleNamespace(get_gripper_status=lambda: None)
        a_grip._enabled["left"] = True
        a_grip._last_gripper_m["left"] = 0.07
        b.arms_hw.read_arm_state = a_grip.read_arm_state
        b.arms_hw.set_gripper = a_grip.set_gripper

        b.step(0.05)
        rec_g = _send(b, ArmGripperCommand(arm="left", action="close", force_n=1.2))
        assert rec_g.ok is False
        for _ in range(10):
            b.safety.register_client_activity()
            b.step(0.05)
        t_g = b.get_telemetry().left_arm
        assert t_g.gripper_fault and "反馈丢失" in t_g.gripper_fault
        assert t_g.gripper_state != "closed_empty"
        assert grip_calls == []
    finally:
        b.close()


def test_mid_trajectory_joint_feedback_loss_aborts_motion() -> None:
    b, _ = _make_real_stack((300, 300))
    b.start()
    try:
        a = PiperXHardwareAdapter(b.config)
        a.driver = "pyagxarm"
        a.feedback_stale_timeout_s = 0.05
        state = {"q": [0.0, 0.0, 0.0, 0.64, 0.0, 0.0], "drop": False}
        move_calls: list[list[float]] = []

        def _get_q():
            return None if state["drop"] else list(state["q"])

        a._handles["left"] = SimpleNamespace(
            get_joint_angles=_get_q,
            move_j=lambda q: (move_calls.append(list(q)), state.__setitem__("q", list(q))),
        )
        a._effectors["left"] = SimpleNamespace(
            get_gripper_status=lambda: SimpleNamespace(
                msg=SimpleNamespace(value=0.07, force=0.0, mode="width", foc_status=None)
            )
        )
        a._enabled["left"] = True
        b.arms_hw.read_arm_state = a.read_arm_state
        b.arms_hw.send_joint_target = a.send_joint_target

        b.step(0.05)
        rec = _send(b, ArmPresetCommand(arm="left", preset="ready"))
        assert rec.ok is True
        b.step(0.05)
        assert len(move_calls) == 1

        # Drop encoder feedback & age timestamp beyond stale timeout
        state["drop"] = True
        a._joints_feedback_ts["left"] -= 1.0
        b.step(0.05)
        assert len(move_calls) == 1
        assert b._arm_trajectories["left"] == []
        assert b.get_telemetry().left_arm.ik_status == "feedback_lost"
    finally:
        b.close()


def test_watchdog_stops_gripper_and_fires_hardware_stop_once() -> None:
    b, tr = _make_real_stack((300, 300))
    b.start()
    try:
        a = b.arms_hw
        assert _send(b, ArmGripperCommand(arm="left", action="close", force_n=1.2)).ok is True
        n_before = len(a.gripper_force_cmds)
        b.safety._last_heartbeat_mono -= 1.0
        for _ in range(5):
            b.step(0.05)

        assert b.safety.watchdog_tripped is True
        # Rising-edge only: do not spam stop_all() every 20 Hz tick while timed out
        assert a.stop_calls == 1
        assert len(tr.stop_calls) == 1
        assert a.gripper_force_cmds[n_before:] == []
    finally:
        b.close()

    # Mock backend parity
    cfg = load_robot_config("configs/robot.example.yaml")
    cfg["mock"] = {"use_mujoco_cameras": False}
    mb = MockRobotBackend(cfg)
    try:
        assert _send(mb, ArmGripperCommand(arm="left", action="open")).ok is True
        assert _send(mb, ArmGripperCommand(arm="left", action="close", force_n=1.2)).ok is True
        w_before = mb.get_telemetry().left_arm.gripper_width_m
        mb.safety._last_heartbeat_mono -= 1.0
        for _ in range(5):
            mb.step(0.05)
        assert mb.safety.watchdog_tripped is True
        assert mb.get_telemetry().left_arm.gripper_state != "closing"
        assert abs(mb.get_telemetry().left_arm.gripper_width_m - w_before) < 1e-4
    finally:
        mb.close()


@pytest.mark.parametrize("action", ["close", "set_width"])
def test_thermal_guard_blocks_high_force_before_first_command(action: str) -> None:
    b, _ = _make_real_stack((300, 300))
    b.start()
    try:
        a = b.arms_hw
        a.sim_gripper_fault["left"] = "电机过温"
        b.step(0.05)
        assert b.get_telemetry().left_arm.gripper_fault == "电机过温"
        rec = _send(b, ArmGripperCommand(arm="left", action=action, force_n=3.0, width_m=0.01))
        b.step(0.05)
        assert rec.ok is False
        assert not any(force > 0.5 for _, _w, force in a.gripper_force_cmds), a.gripper_force_cmds
    finally:
        b.close()


def test_estop_state_machine_denies_release_while_stopping_direct_and_http() -> None:
    b, tr = _make_real_stack((300, 300))
    b.start()
    started, resume = Event(), Event()
    original_stop = tr.stop

    def delayed_stop(sides):
        started.set()
        assert resume.wait(3.0)
        return original_stop(sides)

    tr.stop = delayed_stop
    try:
        app = create_portal_app(b)
        with TestClient(app) as client, ThreadPoolExecutor(1) as pool:
            fut = pool.submit(b.engage_estop, "test_stopping")
            assert started.wait(2.0)

            assert b.release_estop() is False
            http_resp = client.post("/api/estop/release").json()
            assert http_resp["ok"] is False
            assert http_resp["estop_active"] is True
            assert "急停仍在执行" in http_resp["message"]

            resume.set()
            report = fut.result()
            assert report["estop_active"] is True
            assert b.safety.estop_active is True

            # After STOPPING finishes -> ESTOP -> release succeeds cleanly
            assert b.release_estop() is True
            assert b.safety.estop_active is False
    finally:
        b.close()


def test_navis_offline_and_nav2_cancel_failure_reported_honestly() -> None:
    b, _ = _make_real_stack((300, 300))
    b.start()
    try:
        # 1. ROS 2 Nav2 cancel service unavailable reaches both NavCancelCommand & engage_estop
        ros = b.ros
        client = SimpleNamespace(service_is_ready=lambda: False)
        ros._pub_nav_cancel = lambda: ros._call_nav2_cancel_client(client, object())
        b._nav.status = "navigating"
        rec = _send(b, NavCancelCommand())
        estop_res = b.engage_estop("nav2_fail")
        assert rec.ok is False
        assert estop_res["ok"] is False
        assert estop_res["stop_results"]["nav"]["ok"] is False
        assert estop_res["stop_results"]["nav"]["status"] == "failed"

        # 2. Navis WebSocket offline reports failed base & nav stop
        original_ros = b.ros
        nav = NavisAdapter(b.config, http_client=FakeNavisHttp().client())
        b.ros = nav
        try:
            assert nav.is_connected() is False
            nav_estop = b.engage_estop("navis_offline")
            assert nav_estop["ok"] is False
            assert nav_estop["stop_results"]["base"]["ok"] is False
            assert nav_estop["stop_results"]["base"]["status"] == "failed"
            assert nav_estop["stop_results"]["nav"]["ok"] is False
        finally:
            b.ros = original_ros
            nav.close()
    finally:
        b.close()


def test_arm_stop_during_offlock_preset_planning_invalidates_plan_real_and_mock() -> None:
    b, _ = _make_real_stack((300, 300))
    b.start()
    try:
        entered, resume = Event(), Event()
        orig = b.collision.check_trajectory

        def slow_check(*args, **kwargs):
            entered.set()
            assert resume.wait(3.0)
            return orig(*args, **kwargs)

        b.collision.check_trajectory = slow_check
        with ThreadPoolExecutor(1) as pool:
            fut = pool.submit(_send, b, ArmPresetCommand(arm="left", preset="ready"))
            assert entered.wait(2.0)
            stop_rec = _send(b, ArmTwistCommand(arm="left"))
            assert stop_rec.ok is True
            resume.set()
            preset_rec = fut.result()
        b.step(0.05)
        assert preset_rec.ok is False
        assert b._arm_trajectories["left"] == []
        assert b.arms_hw.joint_cmds == []
    finally:
        b.close()

    # Mock backend parity
    cfg = load_robot_config("configs/robot.example.yaml")
    cfg["mock"] = {"use_mujoco_cameras": False}
    mb = MockRobotBackend(cfg)
    try:
        entered_m, resume_m = Event(), Event()
        orig_m = mb.collision.check_trajectory

        def slow_check_m(*args, **kwargs):
            entered_m.set()
            assert resume_m.wait(3.0)
            return orig_m(*args, **kwargs)

        mb.collision.check_trajectory = slow_check_m
        with ThreadPoolExecutor(1) as pool:
            fut = pool.submit(_send, mb, ArmPresetCommand(arm="left", preset="ready"))
            assert entered_m.wait(2.0)
            _send(mb, ArmTwistCommand(arm="left"))
            resume_m.set()
            rec_m = fut.result()
        assert rec_m.ok is False
        assert mb._arm_trajectories["left"] == []
    finally:
        mb.close()


def test_dual_lift_partial_failure_aborts_second_column_or_compensates() -> None:
    # Left fails -> right is never dispatched
    b, tr = _make_real_stack((600, 150))
    b.start()
    try:
        tr.next_move_codes["left"] = (-9, "driver failure")
        rec = _send(b, LiftCommand(mode="step", side="both", delta_m=0.05))
        assert rec.ok is False
        assert not any("right" in sides for sides, _, _ in tr.move_calls), tr.move_calls
    finally:
        b.close()

    # Left succeeds, right fails -> compensating stop_all executed
    b2, tr2 = _make_real_stack((600, 150))
    b2.start()
    try:
        tr2.next_move_codes["right"] = (-9, "right motor fault")
        rec2 = _send(b2, LiftCommand(mode="step", side="both", delta_m=0.05))
        assert rec2.ok is False
        assert len(tr2.stop_calls) >= 1
    finally:
        b2.close()


def test_preflight_rejects_offline_or_faulted_chassis() -> None:
    class FaultedChassisBackend(FakeRealPortalBackend):
        def get_telemetry(self):
            t = super().get_telemetry()
            t.base.online = False
            t.base.fault_code = 42
            return t

    with TestClient(create_portal_app(FaultedChassisBackend())) as client:
        report = run_preflight(TestClientPortalProbeClient(client), portal_url="http://in-process", expected_mode="real")
    assert report.passed is False
    assert report.checks[1].passed is False
    assert "base.online=False" in report.checks[1].summary
    assert "fault_code=42" in report.checks[1].summary


def test_stale_rgb_and_depth_jpegs_return_placeholders() -> None:
    cam = RosCameraAdapter({"ros": {"camera_stale_timeout_s": 1.0}})
    rng = np.random.default_rng(7)
    cam.ingest_rgb("scene", rng.integers(0, 256, (240, 320, 3), dtype=np.uint8))
    cam.ingest_depth("scene", np.full((240, 320), 1.5, dtype=np.float32))

    live_rgb_ph, _ = is_placeholder_jpeg("scene", cam.get_camera_jpeg("scene", depth=False))
    assert live_rgb_ph is False

    cam._rgb_ts["scene"] -= 10.0
    cam._depth_ts["scene"] -= 10.0
    assert cam.has_live_frame("scene", depth=False) is False
    assert cam.has_live_frame("scene", depth=True) is False

    stale_rgb_ph, reason_rgb = is_placeholder_jpeg("scene", cam.get_camera_jpeg("scene", depth=False))
    stale_depth_ph, reason_depth = is_placeholder_jpeg("scene", cam.get_camera_jpeg("scene", depth=True))
    assert stale_rgb_ph is True, reason_rgb
    assert stale_depth_ph is True, reason_depth


def test_install_all_services_no_start_compatible_with_macos_bash_32(tmp_path: Path) -> None:
    bash = Path("/bin/bash")
    if not bash.is_file():
        pytest.skip("/bin/bash not present")
    for name in ("ssh", "rsync", "sudo", "systemctl", "install"):
        tool = tmp_path / name
        tool.write_text("#!/bin/sh\necho \"stub $0\"\nexit 93\n", encoding="utf-8")
        tool.chmod(0o700)
    env = {"PATH": f"{tmp_path}:/bin:/usr/bin", "ROBOT_SSH": "stub-host", "HOME": str(tmp_path)}
    proc = subprocess.run(
        [str(bash), "scripts/install_all_services.sh", "--no-start"],
        env=env,
        text=True,
        capture_output=True,
        check=False,
    )
    assert proc.returncode == 93 and "stub " in proc.stdout, (proc.returncode, proc.stderr)


def test_navis_credentials_support_env_override(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setenv("NAVIS_USERNAME", "custom_user")
    monkeypatch.setenv("NAVIS_PASSWORD_ENCODED", "CUSTOM_TOKEN_B64==")
    cfg = load_robot_config("configs/lunarbot-mini.real.yaml")
    nav = NavisAdapter(cfg, http_client=FakeNavisHttp().client())
    try:
        assert nav.username == "custom_user"
        assert nav.password_encoded == "CUSTOM_TOKEN_B64=="
    finally:
        nav.close()


def test_disabled_pyagxarm_warns_rejects_commands_and_recovers_via_release_estop() -> None:
    b, _ = _make_real_stack((300, 300))
    b.arms_hw.driver = "pyagxarm"
    b.start()
    try:
        # Establish client activity, then simulate watchdog timeout tripping hardware E-stop on pyagxarm
        b.handle_command(CommandEnvelope(payload=HeartbeatPing()))
        b.safety._last_heartbeat_mono -= 1.0
        b.step(0.05)
        assert b.safety.watchdog_tripped is True

        # Heartbeat resumes -> watchdog clears, but arms remain physically disabled until operator re-enables
        b.handle_command(CommandEnvelope(payload=HeartbeatPing()))
        b.step(0.05)
        tel = b.get_telemetry()
        assert tel.safety.watchdog_tripped is False
        assert tel.left_arm.enabled is False
        assert any("左臂未使能" in w for w in tel.safety.active_warnings)

        # Commands to disabled physical arm must be rejected honestly instead of returning ok=True
        rec_preset = _send(b, ArmPresetCommand(arm="left", preset="ready"))
        assert rec_preset.ok is False and "未使能" in rec_preset.message
        rec_twist = _send(b, ArmTwistCommand(arm="left", vx=0.05))
        assert rec_twist.ok is False and "未使能" in rec_twist.message
        rec_grip = _send(b, ArmGripperCommand(arm="left", action="open"))
        assert rec_grip.ok is False and "未使能" in rec_grip.message

        # Explicit release_estop / re-enable restores enabled=True cleanly
        assert b.release_estop() is True
        b.step(0.05)
        assert b.get_telemetry().left_arm.enabled is True
        assert _send(b, ArmGripperCommand(arm="left", action="open")).ok is True
    finally:
        b.close()
