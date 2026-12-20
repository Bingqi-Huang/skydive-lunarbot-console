"""Comprehensive tests for 4WIS wheel kinematics, intuitive Base/Tool arm control,
digital-twin telemetry fields, independent dual-lift MuJoCo rendering, and /models serving.
"""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest
from fastapi.testclient import TestClient
from scipy.spatial.transform import Rotation as R

from mac_console.main import create_console_app
from robot_portal.backends import MockRobotBackend, MuJoCoCameraRenderer, RealRobotBackend
from robot_portal.backends.mujoco_sim import build_visual_state, is_mujoco_available
from robot_portal.config import load_robot_config
from robot_portal.kinematics import (
    FourWheelSteeringKinematics,
    PiperXKinematics,
    TCP_TO_TOOL_CONTROL,
)
from shared.protocol import (
    ArmDeltaCommand,
    ArmPresetCommand,
    ArmTwistCommand,
    BaseMoveCommand,
    CommandEnvelope,
)
from tests.test_real_backend import FakePiperXAdapter, FakeRosAdapter


def _make_backend(mode: str, *, use_mujoco_cameras: bool = False):
    cfg = load_robot_config()
    cfg.setdefault("mock", {})["use_mujoco_cameras"] = use_mujoco_cameras
    if mode == "mock":
        return MockRobotBackend(cfg), None
    cfg["backend"]["mode"] = "real"
    cfg["backend"]["ros_distro"] = "humble"
    cfg["lift"]["driver"] = "ros_topic"
    ros = FakeRosAdapter(cfg)
    arms = FakePiperXAdapter(cfg, ros_adapter=ros)
    backend = RealRobotBackend(cfg, ros_adapter=ros, arm_adapter=arms)
    backend.start()
    return backend, arms


def _step_until_settled(backend, max_steps: int = 160) -> None:
    for _ in range(max_steps):
        backend.step(0.05)
        t = backend.get_telemetry()
        if t.left_arm.posture_state != "transitioning" and t.right_arm.posture_state != "transitioning":
            backend.step(0.05)
            return


# ---------------------------------------------------------------------------
# 1. 4WIS Wheel Kinematics ([fl, fr, rl, rr])
# ---------------------------------------------------------------------------


def test_four_wheel_steering_kinematics_all_modes() -> None:
    kin = FourWheelSteeringKinematics()

    # Forward: steering stays 0 rad, all 4 wheels spin positively
    for _ in range(10):
        st = kin.step(0.40, 0.0, 0.0, 0.05)
    assert all(abs(a) < 1e-4 for a in st.steering_rad)
    assert all(s > 1.5 for s in st.spin_rad)

    # Pure lateral strafe (+Y): all 4 wheels steer to +pi/2 and spin
    kin.reset()
    for _ in range(20):
        st = kin.step(0.0, 0.30, 0.0, 0.05)
    assert all(abs(a - math.pi / 2) < 0.05 for a in st.steering_rad)
    assert all(abs(s) > 1.0 for s in st.spin_rad)

    # Diagonal holonomic (vx=0.3, vy=0.3): all 4 wheels steer to +pi/4
    kin.reset()
    for _ in range(20):
        st = kin.step(0.30, 0.30, 0.0, 0.05)
    assert all(abs(a - math.pi / 4) < 0.05 for a in st.steering_rad)
    assert all(s > 1.0 for s in st.spin_rad)

    # In-place spin (wz > 0): tangent vectors mirror cleanly across corners
    kin.reset()
    for _ in range(25):
        st = kin.step(0.0, 0.0, 0.80, 0.05)
    fl, fr, rl, rr = st.steering_rad
    # fl & rr share opposite tangent signs from fr & rl (X-pattern around chassis center)
    assert abs(fl - rr) < 0.05
    assert abs(fr - rl) < 0.05
    assert fl * fr < 0.0
    assert all(abs(w) > 0.5 for w in st.omega_rps)

    # Idle freezes steering/spin and zeroes wheel angular speed
    prev_steer = list(st.steering_rad)
    prev_spin = list(st.spin_rad)
    idle_st = kin.step(0.0, 0.0, 0.0, 0.05)
    assert idle_st.steering_rad == prev_steer
    assert idle_st.spin_rad == prev_spin
    assert idle_st.omega_rps == [0.0, 0.0, 0.0, 0.0]


# ---------------------------------------------------------------------------
# 2. Intuitive Tool Reference Frame Math + Real/Mock Parity
# ---------------------------------------------------------------------------


def test_tool_control_frame_is_proper_so3_and_matches_base_when_horizontal() -> None:
    kin = PiperXKinematics()
    assert abs(float(np.linalg.det(TCP_TO_TOOL_CONTROL)) - 1.0) < 1e-9
    assert np.allclose(TCP_TO_TOOL_CONTROL.T @ TCP_TO_TOOL_CONTROL, np.eye(3), atol=1e-9)

    # At horizontal zero-roll pose (J2+J3+J4 cancels the -4.99 deg MDH pitch offset -> +Z_tcp = +X_base),
    # R_tool_control must equal Identity so Base <-> Tool toggling has zero axis-flip surprise.
    q_horiz = np.array([0.0, 1.30, -1.35, 0.1371, 0.0, 0.0], dtype=float)
    _, rot_horiz = kin.fk(q_horiz)
    r_tool_horiz = kin.tool_control_frame(rot_horiz)
    assert np.allclose(r_tool_horiz, np.eye(3), atol=2e-3)

    # At top_down pose, col0 == +Z_tcp (downward along fingers), col1 == -X_tcp, col2 == -Y_tcp
    q_td = kin.get_preset_joints("left", "top_down")
    _, rot_td = kin.fk(q_td)
    r_tool_td = kin.tool_control_frame(rot_td)
    assert np.allclose(r_tool_td[:, 0], rot_td[:, 2], atol=1e-9)
    assert np.allclose(r_tool_td[:, 1], -rot_td[:, 0], atol=1e-9)
    assert np.allclose(r_tool_td[:, 2], -rot_td[:, 1], atol=1e-9)
    assert abs(float(np.linalg.det(r_tool_td)) - 1.0) < 1e-9
    assert r_tool_td[2, 0] < -0.85  # +vx in tool frame advances downward along fingers


@pytest.mark.parametrize("mode", ["mock", "real"])
def test_arm_twist_and_delta_tool_frame_axes_and_fingertip_pivot(mode: str) -> None:
    backend, _ = _make_backend(mode)
    kin = backend.kin
    try:
        # Move both arms to ready, then left arm to top_down so Base vs Tool axes differ by ~67 deg
        r_ready = backend.handle_command(
            CommandEnvelope(request_id="r0", payload=ArmPresetCommand(arm="both", preset="ready"))
        )
        assert r_ready.ok is True
        _step_until_settled(backend)

        r_td = backend.handle_command(
            CommandEnvelope(request_id="r_td", payload=ArmPresetCommand(arm="left", preset="top_down"))
        )
        assert r_td.ok is True
        _step_until_settled(backend)

        # --- Part A: Continuous ArmTwistCommand(frame="tool") linear axes ---
        for axis_idx, twist_kw in enumerate(
            [
                {"vx": 0.08},  # +X_tool = +Z_tcp (along fingers toward table)
                {"vy": 0.08},  # +Y_tool = -X_tcp (gripper left)
                {"vz": 0.08},  # +Z_tool = -Y_tcp (gripper up)
            ]
        ):
            t0 = backend.get_telemetry().left_arm
            p0, rot0 = kin.fk(t0.joints_rad)
            expected_dir = kin.tool_control_frame(rot0)[:, axis_idx]

            rec = backend.handle_command(
                CommandEnvelope(
                    request_id=f"tw_lin_{axis_idx}",
                    payload=ArmTwistCommand(arm="left", frame="tool", duration_s=0.30, **twist_kw),
                )
            )
            assert rec.ok is True
            backend.step(0.05)
            backend.step(0.05)
            # Stop cleanly before next axis
            backend.handle_command(
                CommandEnvelope(request_id=f"tw_stop_{axis_idx}", payload=ArmTwistCommand(arm="left", frame="tool"))
            )
            backend.step(0.05)

            t1 = backend.get_telemetry().left_arm
            p1, _ = kin.fk(t1.joints_rad)
            dp = p1 - p0
            dist = float(np.linalg.norm(dp))
            assert dist > 0.005, f"Expected tool-frame twist motion for {twist_kw}, got {dist*1000:.2f} mm"
            cos_align = float(np.dot(dp / dist, expected_dir))
            assert cos_align > 0.99, f"Tool twist {twist_kw} misaligned: cos={cos_align:.4f}"

        # --- Part B: Continuous ArmTwistCommand(frame="tool") rotation holds fingertip fixed ---
        for axis_idx, rot_kw in enumerate([{"wx": 0.60}, {"wy": -0.60}, {"wz": 0.60}]):
            t0 = backend.get_telemetry().left_arm
            p0, rot0 = kin.fk(t0.joints_rad)
            expected_axis = kin.tool_control_frame(rot0)[:, axis_idx]
            sign = 1.0 if next(iter(rot_kw.values())) > 0 else -1.0

            rec = backend.handle_command(
                CommandEnvelope(
                    request_id=f"tw_rot_{axis_idx}",
                    payload=ArmTwistCommand(arm="left", frame="tool", duration_s=0.25, **rot_kw),
                )
            )
            assert rec.ok is True
            backend.step(0.05)
            backend.step(0.05)
            backend.handle_command(
                CommandEnvelope(request_id=f"tw_rstop_{axis_idx}", payload=ArmTwistCommand(arm="left", frame="tool"))
            )
            backend.step(0.05)

            t1 = backend.get_telemetry().left_arm
            p1, rot1 = kin.fk(t1.joints_rad)
            drift_m = float(np.linalg.norm(p1 - p0))
            assert drift_m < 0.002, f"Tool twist rotation {rot_kw} drifted fingertip by {drift_m*1000:.2f} mm"

            rotvec = R.from_matrix(rot1 @ rot0.T).as_rotvec()
            ang = float(np.linalg.norm(rotvec))
            assert ang > 0.03
            cos_rot = float(np.dot(rotvec / ang, sign * expected_axis))
            assert cos_rot > 0.98, f"Tool twist rotation {rot_kw} wrong axis: cos={cos_rot:.4f}"

        # --- Part C: Discrete ArmDeltaCommand(frame="tool") translation & rotation ---
        # Reset to ready first so we have wide workspace margin
        backend.handle_command(CommandEnvelope(request_id="r_back", payload=ArmPresetCommand(arm="left", preset="ready")))
        _step_until_settled(backend)

        for axis_idx, delta_kw in enumerate([{"dx": 0.025}, {"dy": 0.025}, {"dz": 0.025}]):
            t0 = backend.get_telemetry().left_arm
            p0, rot0 = kin.fk(t0.joints_rad)
            expected_dir = kin.tool_control_frame(rot0)[:, axis_idx]

            rec = backend.handle_command(
                CommandEnvelope(
                    request_id=f"dl_lin_{axis_idx}",
                    payload=ArmDeltaCommand(arm="left", frame="tool", **delta_kw),
                )
            )
            assert rec.ok is True, f"Tool delta {delta_kw} failed: {rec}"
            backend.step(0.05)
            t1 = backend.get_telemetry().left_arm
            p1, _ = kin.fk(t1.joints_rad)
            dp = p1 - p0
            dist = float(np.linalg.norm(dp))
            assert abs(dist - 0.025) < 0.0025
            assert float(np.dot(dp / dist, expected_dir)) > 0.99

        for axis_idx, rot_kw in enumerate(
            [
                {"droll": math.radians(15.0)},
                {"dpitch": math.radians(-12.0)},
                {"dyaw": math.radians(12.0)},
            ]
        ):
            t0 = backend.get_telemetry().left_arm
            p0, rot0 = kin.fk(t0.joints_rad)
            expected_axis = kin.tool_control_frame(rot0)[:, axis_idx]
            val = next(iter(rot_kw.values()))

            rec = backend.handle_command(
                CommandEnvelope(
                    request_id=f"dl_rot_{axis_idx}",
                    payload=ArmDeltaCommand(arm="left", frame="tool", **rot_kw),
                )
            )
            assert rec.ok is True, f"Tool delta rot {rot_kw} failed: {rec}"
            backend.step(0.05)
            t1 = backend.get_telemetry().left_arm
            p1, rot1 = kin.fk(t1.joints_rad)
            drift_m = float(np.linalg.norm(p1 - p0))
            assert drift_m < 0.0015, f"Tool delta rotation drifted {drift_m*1000:.2f} mm"

            rotvec = R.from_matrix(rot1 @ rot0.T).as_rotvec()
            ang = float(np.linalg.norm(rotvec))
            assert abs(ang - abs(val)) < math.radians(2.0)
            assert float(np.dot(rotvec / ang, math.copysign(1.0, val) * expected_axis)) > 0.98
    finally:
        backend.close()


# ---------------------------------------------------------------------------
# 3. Telemetry Fields (4WIS Wheels, ik_status, self_collision_active, collision_pairs)
# ---------------------------------------------------------------------------


@pytest.mark.parametrize("mode", ["mock", "real"])
def test_telemetry_wheel_kinematics_and_ik_collision_status(mode: str) -> None:
    backend, _ = _make_backend(mode)
    try:
        t0 = backend.get_telemetry()
        assert len(t0.base.wheel_steering_rad) == 4
        assert len(t0.base.wheel_spin_rad) == 4
        assert t0.left_arm.ik_status == "ok"
        assert t0.safety.self_collision_active is False
        assert t0.safety.collision_pairs == []
        assert t0.safety.ik_error_active is False

        # Base holonomic motion drives wheel steering & rolling angles in telemetry
        rec_b = backend.handle_command(
            CommandEnvelope(
                request_id="w_move",
                payload=BaseMoveCommand(vx=0.25, vy=0.25, wz=0.0, duration_s=0.40),
            )
        )
        assert rec_b.ok is True
        for _ in range(5):
            backend.step(0.05)
        t_move = backend.get_telemetry()
        assert all(a > 0.2 for a in t_move.base.wheel_steering_rad)
        assert all(s > 0.3 for s in t_move.base.wheel_spin_rad)

        # Stop base
        backend.handle_command(
            CommandEnvelope(request_id="w_stop", payload=BaseMoveCommand(vx=0.0, vy=0.0, wz=0.0))
        )

        # Unfold arms to ready
        backend.handle_command(
            CommandEnvelope(request_id="unfold", payload=ArmPresetCommand(arm="both", preset="ready"))
        )
        _step_until_settled(backend)

        # Trigger unreachable IK rejection
        q_before = list(backend.get_telemetry().left_arm.joints_rad)
        rec_bad_ik = backend.handle_command(
            CommandEnvelope(request_id="bad_ik", payload=ArmDeltaCommand(arm="left", dx=0.85))
        )
        assert rec_bad_ik.ok is False
        t_ik = backend.get_telemetry()
        assert t_ik.left_arm.ik_status == "rejected_ik"
        assert t_ik.safety.ik_error_active is True
        assert t_ik.left_arm.joints_rad == q_before

        # Trigger self-collision rejection (move right inward, then crash left into right)
        assert backend.handle_command(
            CommandEnvelope(request_id="r_in", payload=ArmDeltaCommand(arm="right", dy=0.18))
        ).ok is True
        backend.step(0.05)

        rec_col = backend.handle_command(
            CommandEnvelope(request_id="l_col", payload=ArmDeltaCommand(arm="left", dy=-0.34))
        )
        assert rec_col.ok is False
        t_col = backend.get_telemetry()
        assert t_col.left_arm.ik_status == "rejected_collision"
        assert t_col.left_arm.collision_blocked is True
        assert t_col.safety.self_collision_active is True
        assert len(t_col.safety.collision_pairs) >= 1

        # Valid safe move clears both collision & IK error flags
        rec_ok = backend.handle_command(
            CommandEnvelope(request_id="l_ok", payload=ArmDeltaCommand(arm="left", dz=0.02))
        )
        assert rec_ok.ok is True
        backend.step(0.05)
        t_ok = backend.get_telemetry()
        assert t_ok.left_arm.ik_status in ("ok", "relaxed")
        assert t_ok.safety.self_collision_active is False
        assert t_ok.safety.collision_pairs == []
        assert t_ok.safety.ik_error_active is False
    finally:
        backend.close()


# ---------------------------------------------------------------------------
# 4. MuJoCo 3D Camera Rendering (Independent Dual Lift) & /models Serving
# ---------------------------------------------------------------------------


def test_mujoco_camera_renderer_independent_dual_lift_and_fallback() -> None:
    # 1. Explicit synthetic fallback when mock.use_mujoco_cameras is False
    cfg_syn = load_robot_config()
    cfg_syn["mock"] = {"use_mujoco_cameras": False}
    b_syn = MockRobotBackend(cfg_syn)
    try:
        jpg = b_syn.get_camera_jpeg("scene", depth=False)
        assert jpg.startswith(b"\xff\xd8")
        dq = b_syn.query_depth("scene", 0.5, 0.5)
        assert dq.valid is True and dq.depth_m is not None and dq.depth_m > 0.1
    finally:
        b_syn.close()

    # 2. Full MuJoCo 3D rendering when mujoco is installed
    if not is_mujoco_available():
        pytest.skip("mujoco is not installed in this environment")

    renderer = MuJoCoCameraRenderer(min_stream_interval_s=0.12)
    try:
        q_l = [0.15, 1.30, -1.35, 0.35, 0.0, 0.0]
        q_r = [-0.15, 1.30, -1.35, 0.35, 0.0, 0.0]
        s_a = build_visual_state(
            -1.25, 0.10, 0.0,
            [0.0, 0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 0.0],
            q_l, q_r, 0.07, 0.07,
            left_lift_m=0.10, right_lift_m=0.55,
        )
        s_b = build_visual_state(
            -1.25, 0.10, 0.0,
            [0.0, 0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 0.0],
            q_l, q_r, 0.07, 0.07,
            left_lift_m=0.55, right_lift_m=0.10,
        )
        assert s_a.left_lift_m == 0.10 and s_a.right_lift_m == 0.55

        for cam_id in ("scene", "left_wrist", "right_wrist"):
            res = renderer.render_camera_pair(cam_id, s_a)
            assert res is not None
            bgr, depth = res
            assert bgr.shape == (480, 640, 3) and bgr.dtype == np.uint8
            assert depth.shape == (480, 640) and depth.dtype == np.float32
            assert np.all(np.isfinite(depth))
            assert 0.05 < float(depth.min()) < float(depth.max()) <= 10.0

        res_a = renderer.render_camera_pair("scene", s_a)
        res_b = renderer.render_camera_pair("scene", s_b)
        assert res_a is not None and res_b is not None
        mean_diff = float(np.mean(np.abs(res_a[0].astype(float) - res_b[0].astype(float))))
        assert mean_diff > 0.5, f"Independent dual lift did not visibly change MuJoCo scene ({mean_diff:.3f})"

        # Streaming allow_stale returns cached frame immediately when within throttle window
        res_stale = renderer.render_camera_pair("scene", s_a, allow_stale=True)
        assert res_stale is not None and res_stale[0].shape == (480, 640, 3)
    finally:
        renderer.close()


def test_mac_console_serves_3d_model_assets(tmp_path: Path) -> None:
    cfg = load_robot_config()
    cfg["mock"] = {"use_mujoco_cameras": False}
    backend = MockRobotBackend(cfg)
    app = create_console_app(direct_backend=backend, data_dir=tmp_path)

    with TestClient(app) as client:
        r_glb = client.get("/models/lunarbot.glb")
        assert r_glb.status_code == 200
        assert r_glb.content[:4] == b"glTF"
        assert len(r_glb.content) > 1_000_000

        r_json = client.get("/models/lunarbot_joints.json")
        assert r_json.status_code == 200
        data = r_json.json()
        assert "joints" in data
        for jname in (
            "fl_steering_joint",
            "fl_wheel_joint",
            "fr_steering_joint",
            "rl_steering_joint",
            "rr_steering_joint",
            "left_lift_joint",
            "right_lift_joint",
            "left_arm_joint1",
            "right_arm_joint6",
        ):
            assert jname in data["joints"]
