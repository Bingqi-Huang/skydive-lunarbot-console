"""Tests for closed-loop force-threshold gripper control across unit, Real, and Mock backends."""

from __future__ import annotations

from types import SimpleNamespace

from robot_portal.backends import MockRobotBackend, PiperXHardwareAdapter, RealRobotBackend
from robot_portal.config import load_robot_config
from robot_portal.kinematics import ForceGripperController
from shared.protocol import ArmGripperCommand, CommandEnvelope
from tests.test_real_backend import FakePiperXAdapter, FakeRosAdapter


def test_force_gripper_state_machine_close_hold_retighten_and_empty() -> None:
    ctrl = ForceGripperController(max_width_m=0.10, default_force_n=1.2)
    ctrl.command_open()
    assert ctrl.state == "open"

    # 1. Start force-seeking close onto a 40 mm object (k = 300 N/m)
    obj_w = 0.040
    k = 300.0
    w = 0.10
    out0 = ctrl.command_close(measured_width_m=w, measured_force_n=0.0, force_n=1.2)
    assert out0.state == "closing"
    assert out0.cmd_force_n == 1.2

    for _ in range(40):
        # Simple elastic jaw physics capped by ctrl.cmd_force_n
        min_w = max(0.0, obj_w - ctrl.cmd_force_n / k)
        w = max(ctrl.cmd_width_m, min_w) if ctrl.cmd_width_m < obj_w else ctrl.cmd_width_m
        f = min(ctrl.cmd_force_n, k * max(0.0, obj_w - w))
        ctrl.step(0.05, w, f)
        if ctrl.state == "holding":
            break

    assert ctrl.state == "holding"
    assert 0.032 <= w <= 0.040
    # Locked at gentle preload (not slammed all the way to 0 mm!)
    assert ctrl.cmd_width_m >= 0.030

    # 2. Simulate soft object compressing/slipping (40 mm -> 30 mm): force drops -> auto-retighten -> re-lock
    obj_w = 0.030
    saw_retighten = False
    for _ in range(40):
        min_w = max(0.0, obj_w - ctrl.cmd_force_n / k)
        w = max(ctrl.cmd_width_m, min_w) if ctrl.cmd_width_m < obj_w else ctrl.cmd_width_m
        f = min(ctrl.cmd_force_n, k * max(0.0, obj_w - w))
        ctrl.step(0.05, w, f)
        if ctrl.state == "closing":
            saw_retighten = True
        if saw_retighten and ctrl.state == "holding":
            break

    assert saw_retighten is True
    assert ctrl.state == "holding"
    assert 0.022 <= w <= 0.030

    # 3. Empty close (no object) closes all the way to 0.0 mm and drops to standby 0.5 N
    ctrl.command_open()
    w = 0.10
    ctrl.command_close(measured_width_m=w, measured_force_n=0.0, force_n=1.8)
    for _ in range(60):
        w = ctrl.cmd_width_m
        ctrl.step(0.05, w, 0.0)
        if ctrl.state == "closed_empty":
            break
    assert ctrl.state == "closed_empty"
    assert ctrl.cmd_width_m == 0.0
    assert ctrl.cmd_force_n == 0.5


def test_force_gripper_thermal_fault_backs_off_to_standby_force() -> None:
    ctrl = ForceGripperController(max_width_m=0.10, default_force_n=2.2)
    ctrl.command_open()
    ctrl.command_close(measured_width_m=0.05, measured_force_n=0.4, force_n=2.2)
    out = ctrl.step(0.05, 0.045, 1.5, fault_text="电机过温")
    assert out.should_send is True
    assert out.cmd_width_m == 0.045
    assert out.cmd_force_n == 0.5
    assert out.state == "holding"


def test_real_backend_closed_loop_gripper_and_pyagxarm_force_readout() -> None:
    cfg = load_robot_config("configs/robot.example.yaml")
    cfg["backend"]["mode"] = "real"
    cfg["lift"]["driver"] = "noop"
    ros = FakeRosAdapter(cfg)
    arms = FakePiperXAdapter(cfg, ros)
    backend = RealRobotBackend(cfg, ros_adapter=ros, arm_adapter=arms)
    backend.start()
    try:
        # Open, then close with 1.5 N threshold onto a simulated 35 mm object
        backend.handle_command(CommandEnvelope(payload=ArmGripperCommand(arm="left", action="open")))
        rec = backend.handle_command(
            CommandEnvelope(payload=ArmGripperCommand(arm="left", action="close", force_n=1.5))
        )
        assert rec.ok is True
        assert backend.get_telemetry().left_arm.gripper_state == "closing"
        assert backend.get_telemetry().left_arm.gripper_force_threshold_n == 1.5

        obj_w = 0.035
        k = 300.0
        for _ in range(40):
            backend.safety.register_client_activity()
            # Simulate real hardware clamping against 35 mm object
            cmd_w = arms._last_gripper_m["left"]
            if cmd_w < obj_w:
                phys_w = max(cmd_w, obj_w - 1.5 / k)
                arms._last_gripper_m["left"] = phys_w
                arms.sim_gripper_force_n["left"] = min(1.5, k * max(0.0, obj_w - phys_w))
            else:
                arms.sim_gripper_force_n["left"] = 0.0
            backend.step(0.05)
            if backend.get_telemetry().left_arm.gripper_state == "holding":
                break

        t_hold = backend.get_telemetry()
        assert t_hold.left_arm.gripper_state == "holding"
        assert t_hold.left_arm.gripper_force_n >= 1.35
        assert 0.028 <= t_hold.left_arm.gripper_width_m <= 0.035

        # Hardware overtemp fault surfaces cleanly in telemetry & safety warnings
        arms.sim_gripper_fault["left"] = "电机过温"
        backend.safety.register_client_activity()
        backend.step(0.05)
        t_fault = backend.get_telemetry()
        assert t_fault.left_arm.gripper_fault == "电机过温"
        assert any("电机过温" in w for w in t_fault.safety.active_warnings)
    finally:
        backend.close()

    # Verify PiperXHardwareAdapter._read_pyagxarm parses force & foc_status from pyAgxArm messages
    adapter = PiperXHardwareAdapter(cfg)
    adapter.driver = "pyagxarm"
    fake_foc = SimpleNamespace(
        motor_overheating=False,
        driver_overheating=False,
        driver_overcurrent=True,
        voltage_too_low=False,
        sensor_status=False,
        driver_error_status=False,
    )
    fake_eff = SimpleNamespace(
        get_gripper_status=lambda: SimpleNamespace(
            msg=SimpleNamespace(value=0.042, force=-1.45, mode="width", foc_status=fake_foc)
        )
    )
    fake_arm = SimpleNamespace(get_joint_angles=lambda: SimpleNamespace(msg=[0.0, 0.0, 0.0, 0.64, 0.0, 0.0]))
    adapter._handles["left"] = fake_arm
    adapter._effectors["left"] = fake_eff
    adapter._enabled["left"] = True
    snap = adapter.read_arm_state("left")
    assert abs(snap.gripper_width_m - 0.042) < 1e-6
    assert abs(snap.gripper_force_n - 1.45) < 1e-6
    assert "驱动过流" in snap.gripper_fault


def test_mock_backend_force_threshold_grasp_and_slip_recovery() -> None:
    cfg = load_robot_config("configs/robot.example.yaml")
    cfg["mock"] = {"use_mujoco_cameras": False}
    mb = MockRobotBackend(cfg)
    try:
        mb.handle_command(CommandEnvelope(payload=ArmGripperCommand(arm="right", action="open")))
        mb.set_mock_grasp_object_width("right", 0.044)
        mb.handle_command(CommandEnvelope(payload=ArmGripperCommand(arm="right", action="close", force_n=1.2)))
        for _ in range(40):
            mb.safety.register_client_activity()
            mb.step(0.05)
            if mb.get_telemetry().right_arm.gripper_state == "holding":
                break
        t1 = mb.get_telemetry().right_arm
        assert t1.gripper_state == "holding"
        assert t1.gripper_force_n >= 1.05
        assert 0.036 <= t1.gripper_width_m <= 0.044

        # Object shrinks to 34 mm -> force drops -> auto-retighten -> re-locks holding
        mb.set_mock_grasp_object_width("right", 0.034)
        saw_closing = False
        for _ in range(40):
            mb.safety.register_client_activity()
            mb.step(0.05)
            st = mb.get_telemetry().right_arm.gripper_state
            if st == "closing":
                saw_closing = True
            if saw_closing and st == "holding":
                break
        t2 = mb.get_telemetry().right_arm
        assert saw_closing is True
        assert t2.gripper_state == "holding"
        assert 0.026 <= t2.gripper_width_m <= 0.034

        # Upgrade force tier while holding (1.2 N -> 2.2 N) -> tightens until force recovers to >= 2.0 N
        mb.handle_command(CommandEnvelope(payload=ArmGripperCommand(arm="right", action="close", force_n=2.2)))
        for _ in range(40):
            mb.safety.register_client_activity()
            mb.step(0.05)
            if mb.get_telemetry().right_arm.gripper_state == "holding":
                break
        t3 = mb.get_telemetry().right_arm
        assert t3.gripper_state == "holding"
        assert t3.gripper_force_n >= 1.95
    finally:
        mb.close()
