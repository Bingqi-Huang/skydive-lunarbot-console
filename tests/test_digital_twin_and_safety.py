"""Tests for 4WIS wheel rotation, strict IK rejection, whole-body self-collision, MuJoCo 3D & GLB serving."""

from __future__ import annotations

import math
from pathlib import Path

import cv2
import numpy as np
from fastapi.testclient import TestClient

from mac_console.main import create_console_app
from robot_portal.backends import MockRobotBackend, RealRobotBackend
from robot_portal.config import load_robot_config
from robot_portal.kinematics import (
    FourWheelSteeringKinematics,
    PiperXKinematics,
    WholeBodyCollisionChecker,
)
from shared.protocol import (
    ArmDeltaCommand,
    ArmPresetCommand,
    ArmTwistCommand,
    BaseMoveCommand,
    CommandEnvelope,
)
from tests.test_real_backend import FakePiperXAdapter, FakeRosAdapter


def test_4wis_wheel_steering_and_spin_for_wasdqe() -> None:
    wk = FourWheelSteeringKinematics()

    # W: pure forward -> 0 deg steer, all 4 wheels spin forward (+)
    for _ in range(8):
        st_w = wk.step(0.40, 0.0, 0.0, 0.05)
    assert all(abs(a) < 1e-3 for a in st_w.steering_rad)
    assert all(s > 0.5 for s in st_w.spin_rad)

    # S: pure reverse -> keeps 0 deg steer (shortest flip) and reverses wheel spin
    spin_before_s = list(st_w.spin_rad)
    for _ in range(8):
        st_s = wk.step(-0.40, 0.0, 0.0, 0.05)
    assert all(abs(a) < 1e-3 for a in st_s.steering_rad)
    assert all(s < prev for s, prev in zip(st_s.spin_rad, spin_before_s))

    # A: pure left strafe -> all 4 wheels turn to +90 deg
    wk.reset()
    for _ in range(10):
        st_a = wk.step(0.0, 0.30, 0.0, 0.05)
    assert all(abs(math.degrees(a) - 90.0) < 1.0 for a in st_a.steering_rad)
    assert all(abs(s) > 0.5 for s in st_a.spin_rad)

    # Q: in-place CCW spin -> front/rear wheels tangent to circle, left/right spin opposite
    wk.reset()
    for _ in range(10):
        st_q = wk.step(0.0, 0.0, 0.60, 0.05)
    assert st_q.steering_rad[0] < -0.5 and st_q.steering_rad[1] > 0.5
    assert st_q.steering_rad[2] > 0.5 and st_q.steering_rad[3] < -0.5
    assert st_q.spin_rad[0] < 0 and st_q.spin_rad[1] > 0


def test_mock_backend_updates_wheel_telemetry_on_wasdqe() -> None:
    cfg = load_robot_config()
    backend = MockRobotBackend(cfg)
    try:
        # Pure left strafe (A key)
        backend.handle_command(
            CommandEnvelope(request_id="a1", payload=BaseMoveCommand(vx=0.0, vy=0.28, wz=0.0, duration_s=0.6))
        )
        for _ in range(8):
            backend.step(0.05)
        telem = backend.get_telemetry()
        assert len(telem.base.wheel_steering_rad) == 4
        assert len(telem.base.wheel_spin_rad) == 4
        assert all(abs(math.degrees(a) - 90.0) < 2.0 for a in telem.base.wheel_steering_rad)
        assert all(abs(s) > 0.3 for s in telem.base.wheel_spin_rad)
    finally:
        backend.close()


def test_strict_ik_rejection_in_kinematics_and_mock_backend() -> None:
    kin = PiperXKinematics()
    q_seed = np.array([0.55, 1.45, -1.25, 0.0, 0.0, 0.0], dtype=float)

    # Target 1.8 m away is far outside PiperX's 0.67 m reach -> strictly rejected
    bad = kin.ik_bounded(np.array([1.8, 0.0, 0.4]), np.eye(3), q_seed)
    assert bad.converged is False
    assert bad.reject_reason != ""

    cfg = load_robot_config()
    # Relax workspace box so the IK solver itself (not workspace clamping) sees an unreachable target
    cfg["arms"]["left"]["workspace_max"] = [2.0, 2.0, 2.0]
    backend = MockRobotBackend(cfg)
    try:
        q_before = list(backend.get_telemetry().left_arm.joints_rad)
        res = backend.handle_command(
            CommandEnvelope(
                request_id="ik_fail",
                payload=ArmDeltaCommand(arm="left", dx=0.45, dy=0.45, dz=0.45),
            )
        )
        assert res.ok is False
        assert "IK" in res.message or "拒绝" in res.message
        t = backend.get_telemetry()
        assert t.left_arm.joints_rad == q_before
        assert t.left_arm.ik_status == "rejected_ik"
        assert t.safety.ik_error_active is True
    finally:
        backend.close()


def test_whole_body_self_collision_checker_and_backend_rejection() -> None:
    cc = WholeBodyCollisionChecker()
    assert cc.available is True

    # Safe presets must pass cleanly
    home_res = cc.check_configuration([0.55, 1.45, -1.25, 0, 0, 0], [-0.55, 1.45, -1.25, 0, 0, 0], 0.30)
    assert home_res.in_collision is False
    top_down_res = cc.check_configuration([0.12, 1.25, -1.25, 1.35, 0, 0], [-0.12, 1.25, -1.25, 1.35, 0, 0], 0.30)
    assert top_down_res.in_collision is False

    # Crossed arms & arm-into-lift/chassis must be flagged
    cross_res = cc.check_configuration([-0.55, 1.45, -1.25, 0, 0, 0], [0.55, 1.45, -1.25, 0, 0, 0], 0.30)
    assert cross_res.in_collision is True and len(cross_res.colliding_pairs) > 0
    lift_res = cc.check_configuration([0.0, 0.02, -0.02, 0, 0, 0], [-0.55, 1.45, -1.25, 0, 0, 0], 0.30)
    assert lift_res.in_collision is True
    chassis_res = cc.check_configuration([-1.5, 2.3, -0.8, 0.6, 0, 0], [-0.55, 1.45, -1.25, 0, 0, 0], 0.00)
    assert chassis_res.in_collision is True

    # MockRobotBackend: drive left arm directly into right arm across centerline -> rejected by 3D collision checker
    cfg = load_robot_config()
    cfg["arms"]["left"]["workspace_min"] = [-0.40, -0.60, -0.30]
    cfg["arms"]["left"]["workspace_max"] = [0.70, 0.60, 0.70]
    cfg["safety"]["dual_arm_min_gap_m"] = 0.001  # disable heuristic TCP gap to prove 3D mesh collision fires!

    mock = MockRobotBackend(cfg)
    try:
        # Place both arms near the front centerline facing inward
        mock._arms["left"].joints_rad = [-0.20, 1.45, -1.25, 0.0, 0.0, 0.0]
        mock._arms["right"].joints_rad = [0.20, 1.45, -1.25, 0.0, 0.0, 0.0]
        for s in ("left", "right"):
            p, r = mock.kin.fk(np.asarray(mock._arms[s].joints_rad))
            mock._arms[s].end_pose.x, mock._arms[s].end_pose.y, mock._arms[s].end_pose.z = float(p[0]), float(p[1]), float(p[2])
            mock._arm_setpoints[s] = mock._arms[s].end_pose.model_copy()

        q_safe = list(mock._arms["left"].joints_rad)
        res = mock.handle_command(
            CommandEnvelope(request_id="col1", payload=ArmDeltaCommand(arm="left", dy=-0.22))
        )
        assert res.ok is False
        assert "自碰撞" in res.message
        t = mock.get_telemetry()
        assert t.left_arm.joints_rad == q_safe
        assert t.left_arm.ik_status == "rejected_collision"
        assert t.safety.self_collision_active is True
        assert len(t.safety.collision_pairs) > 0

        # Valid preset recovers cleanly
        res_home = mock.handle_command(
            CommandEnvelope(request_id="home1", payload=ArmPresetCommand(arm="both", preset="home"))
        )
        assert res_home.ok is True
        assert mock.get_telemetry().safety.self_collision_active is False
    finally:
        mock.close()

    # RealRobotBackend must reject identical colliding command BEFORE sending any CAN joint target
    cfg["backend"]["mode"] = "real"
    ros = FakeRosAdapter(cfg)
    arms = FakePiperXAdapter(cfg, ros_adapter=ros)
    real = RealRobotBackend(cfg, ros_adapter=ros, arm_adapter=arms)
    real.start()
    try:
        arms._last_joints["left"] = [-0.20, 1.45, -1.25, 0.0, 0.0, 0.0]
        arms._last_joints["right"] = [0.20, 1.45, -1.25, 0.0, 0.0, 0.0]
        real._sync_from_hardware(reset_setpoints=True)
        cmds_before = len(arms.joint_cmds)
        res_r = real.handle_command(
            CommandEnvelope(request_id="col_real", payload=ArmDeltaCommand(arm="left", dy=-0.22))
        )
        assert res_r.ok is False
        assert "自碰撞" in res_r.message
        assert len(arms.joint_cmds) == cmds_before
        assert real.get_telemetry().left_arm.ik_status == "rejected_collision"
    finally:
        real.close()


def test_mujoco_3d_cameras_and_glb_model_serving(tmp_path: Path) -> None:
    cfg = load_robot_config()
    backend = MockRobotBackend(cfg)
    app = create_console_app(direct_backend=backend, data_dir=tmp_path)
    with TestClient(app) as client:
        # Real 3D camera renders are non-trivial textured images
        for cid in ("scene", "left_wrist", "right_wrist"):
            jpg = client.get(f"/api/cameras/{cid}/snapshot").content
            assert jpg.startswith(b"\xff\xd8")
            img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
            assert img is not None and img.shape == (480, 640, 3)
            assert float(img.std()) > 8.0

        # Depth query returns accurate metric distance on the workbench ahead
        dq = client.get("/api/cameras/scene/depth_at?u=0.5&v=0.55").json()
        assert dq["valid"] is True and 0.25 < dq["depth_m"] < 2.5

        # Compiled SPA serves lunarbot.glb + lunarbot_joints.json
        glb = client.get("/models/lunarbot.glb")
        assert glb.status_code == 200
        assert glb.content[:4] == b"glTF"

        meta = client.get("/models/lunarbot_joints.json")
        assert meta.status_code == 200
        jdata = meta.json()
        assert len(jdata["joints"]) == 26
        assert "fl_steering_joint" in jdata["joints"]
        assert "left_arm_joint4" in jdata["joints"]
