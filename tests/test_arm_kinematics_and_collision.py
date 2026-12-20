"""Comprehensive tests for fingertip TCP kinematics, CAD self-collision guard,
smooth fold/ready trajectories, Real/Mock solver parity, and Wi-Fi teleop CAN mutual exclusion.
"""

from __future__ import annotations

import math
import time
from types import SimpleNamespace

import numpy as np
import pytest

from robot_portal.backends import MockRobotBackend, PiperXHardwareAdapter, RealRobotBackend
from robot_portal.config import load_robot_config
from robot_portal.kinematics import (
    PIPERX_DEFAULT_TCP_OFFSET_M,
    PiperXKinematics,
    WholeRobotCollisionChecker,
    plan_joint_trajectory,
)
from shared.protocol import (
    ArmBaseYawCommand,
    ArmDeltaCommand,
    ArmPresetCommand,
    ArmState,
    ArmTwistCommand,
    CommandEnvelope,
    LiftCommand,
)
from tests.test_real_backend import FakePiperXAdapter, FakeRosAdapter


def _make_backend(mode: str):
    cfg = load_robot_config()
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
        backend.safety.register_client_activity()
        backend.step(0.05)
        t = backend.get_telemetry()
        if t.left_arm.posture_state != "transitioning" and t.right_arm.posture_state != "transitioning":
            backend.safety.register_client_activity()
            backend.step(0.05)
            return


# ---------------------------------------------------------------------------
# 1. Fingertip TCP Kinematics, Link Transforms, Manipulability & Pivot Rotation
# ---------------------------------------------------------------------------


def test_fingertip_tcp_fk_vs_flange_and_link_transforms() -> None:
    cfg = load_robot_config()
    kin = PiperXKinematics.from_config(cfg)
    assert abs(kin.tcp_offset_z_m - PIPERX_DEFAULT_TCP_OFFSET_M) < 1e-9

    q_ready_l = kin.get_preset_joints("left", "ready")
    p_flange, r_flange = kin.fk_flange(q_ready_l)
    p_tcp, r_tcp = kin.fk(q_ready_l)

    assert np.allclose(r_tcp, r_flange, atol=1e-9)
    expected_tcp = p_flange + r_flange @ np.array([0.0, 0.0, 0.1425])
    assert float(np.linalg.norm(p_tcp - expected_tcp)) < 1e-9

    tr = kin.link_transforms(q_ready_l)
    for key in ("base", "link1", "link2", "link3", "link4", "link5", "link6", "flange", "gripper_base", "ee_tcp", "wrist_camera"):
        assert key in tr and tr[key].shape == (4, 4)

    # flange -> gripper_base has +0.0045 m Z offset and +pi/2 Z rotation
    T_fg = np.linalg.inv(tr["flange"]) @ tr["gripper_base"]
    assert np.allclose(T_fg[:3, 3], [0.0, 0.0, 0.0045], atol=1e-9)
    assert np.allclose(T_fg[:3, :3], [[0, -1, 0], [1, 0, 0], [0, 0, 1]], atol=1e-9)

    # Ready pose manipulability & wrist camera forward-down pointing angle (~25-35 deg)
    m = kin.manipulability(q_ready_l)
    assert m.s_min >= 0.13
    assert m.cond_number <= 14.0
    assert m.near_singularity is False
    assert m["s_min"] == m.s_min

    cam_fwd = tr["wrist_camera"][:3, :3] @ np.array([1.0, 0.0, 0.0])
    pitch_down_deg = math.degrees(math.asin(max(-1.0, min(1.0, -float(cam_fwd[2])))))
    assert 25.0 <= pitch_down_deg <= 36.0


@pytest.mark.parametrize("mode", ["mock", "real"])
def test_fingertip_centered_rotation_holds_xyz_within_1_5mm(mode: str) -> None:
    backend, _ = _make_backend(mode)
    try:
        # Unfold to ready pose first
        r = backend.handle_command(CommandEnvelope(request_id="r0", payload=ArmPresetCommand(arm="both", preset="ready")))
        assert r.ok is True
        _step_until_settled(backend)

        t0 = backend.get_telemetry()
        p0 = np.array([t0.left_arm.end_pose.x, t0.left_arm.end_pose.y, t0.left_arm.end_pose.z])

        # Pure pitch, yaw, and roll deltas should pivot around closed fingertip TCP (< 1.5 mm drift)
        for idx, kwargs in enumerate(
            [
                {"dpitch": math.radians(12.0)},
                {"dyaw": math.radians(-12.0)},
                {"droll": math.radians(15.0)},
            ]
        ):
            rec = backend.handle_command(
                CommandEnvelope(
                    request_id=f"rot_{idx}",
                    payload=ArmDeltaCommand(arm="left", frame="base", **kwargs),
                )
            )
            assert rec.ok is True, f"Rotation {kwargs} failed: {rec}"
            backend.step(0.05)
            t1 = backend.get_telemetry()
            p1 = np.array([t1.left_arm.end_pose.x, t1.left_arm.end_pose.y, t1.left_arm.end_pose.z])
            drift_m = float(np.linalg.norm(p1 - p0))
            assert drift_m < 0.0015, f"Fingertip drifted {drift_m*1000:.2f} mm on {kwargs}"
    finally:
        backend.close()


# ---------------------------------------------------------------------------
# 2. CAD-Exact WholeRobotCollisionChecker
# ---------------------------------------------------------------------------


def test_whole_robot_collision_presets_safe_and_fast() -> None:
    cfg = load_robot_config()
    kin = PiperXKinematics.from_config(cfg)
    checker = WholeRobotCollisionChecker(cfg, kin)

    for preset in ("fold", "ready", "top_down", "look_forward", "look_inward", "look_outward"):
        ql = kin.get_preset_joints("left", preset)
        qr = kin.get_preset_joints("right", preset)
        for ll, lr in ((0.0, 0.0), (0.30, 0.30), (0.69, 0.69), (0.0, 0.69)):
            res = checker.check_configuration(ql, qr, lift_left_m=ll, lift_right_m=lr)
            assert not res.colliding, f"{preset} collided at lift=({ll},{lr}): {res}"

    # Verify wrist camera look presets steer left & right inward/outward with proper signs
    tr_in_l = kin.link_transforms(kin.get_preset_joints("left", "look_inward"))["wrist_camera"]
    tr_out_l = kin.link_transforms(kin.get_preset_joints("left", "look_outward"))["wrist_camera"]
    tr_in_r = kin.link_transforms(kin.get_preset_joints("right", "look_inward"))["wrist_camera"]
    assert (tr_in_l[:3, :3] @ [1, 0, 0])[1] < -0.20   # Left arm looks inward (-Y)
    assert (tr_out_l[:3, :3] @ [1, 0, 0])[1] > 0.20   # Left arm looks outward (+Y)
    assert (tr_in_r[:3, :3] @ [1, 0, 0])[1] > 0.20    # Right arm looks inward (+Y)

    # Speed sanity check (must be fast, well below 1.0 ms avg)
    ql_r = kin.get_preset_joints("left", "ready")
    qr_r = kin.get_preset_joints("right", "ready")
    t0 = time.perf_counter()
    for _ in range(100):
        checker.check_configuration(ql_r, qr_r, 0.30, 0.30)
    avg_ms = (time.perf_counter() - t0) * 1000.0 / 100.0
    assert avg_ms < 1.0, f"Collision checker too slow: {avg_ms:.3f} ms"


def test_whole_robot_collision_detects_all_body_parts_and_dual_arm_with_lift() -> None:
    cfg = load_robot_config()
    kin = PiperXKinematics.from_config(cfg)
    checker = WholeRobotCollisionChecker(cfg, kin)
    q_fold_r = kin.get_preset_joints("right", "fold")

    # 1. Arm vs torso_box (left arm reaches backward into torso_box [-0.162, 0, 0.325])
    q_torso = np.array([2.609, 1.727, -0.929, 0.364, -1.371, 0.0])
    res_torso = checker.check_configuration(q_torso, q_fold_r, lift_left_m=0.10, lift_right_m=0.69, active_side="left")
    assert res_torso.colliding is True
    assert res_torso.worst_pair[1] == "torso_box"
    assert any("机身躯干" in v for v in res_torso.violations)

    # 2. Arm vs lift_tower (left arm wrist/fingers hit lift_tower [0.025, 0, 0.461])
    q_lift = np.array([-2.609, 1.397, -0.725, 0.531, 0.717, 0.0])
    res_lift = checker.check_configuration(q_lift, q_fold_r, lift_left_m=0.25, lift_right_m=0.69, active_side="left")
    assert res_lift.colliding is True
    assert res_lift.worst_pair[1] == "lift_tower"
    assert any("中央升降立柱" in v for v in res_lift.violations)

    # 3. Arm vs nav_tower (at lift=0.0, reach inward-down into nav_tower [0.298, 0, 0.181])
    q_nav = np.array([-2.193, 0.696, -0.522, 1.004, 0.0, 0.0])
    res_nav = checker.check_configuration(q_nav, q_fold_r, lift_left_m=0.0, lift_right_m=0.69, active_side="left")
    assert res_nav.colliding is True
    assert res_nav.worst_pair[1] == "nav_tower"
    assert any("前部导航塔" in v for v in res_nav.violations)

    # 4. Arm vs camera_pillar (reach across [0.232, 0.0, 0.386] at lift=0.25)
    q_pillar = np.array([-2.311, 1.052, -0.606, 0.738, 0.0, 0.0])
    res_pillar = checker.check_configuration(q_pillar, q_fold_r, lift_left_m=0.25, lift_right_m=0.69, active_side="left")
    assert res_pillar.colliding is True
    assert any("中央相机立柱" in v for v in res_pillar.violations)

    # 5. Left arm vs Right arm in base_link frame (both angled inward toward centerline at same lift)
    q_l_cross = np.array([-0.42, 1.35, -1.35, 0.35, 0.0, 0.0])
    q_r_cross = np.array([0.42, 1.35, -1.35, 0.35, 0.0, 0.0])
    res_lr_same = checker.check_configuration(q_l_cross, q_r_cross, lift_left_m=0.30, lift_right_m=0.30)
    assert res_lr_same.colliding is True
    assert res_lr_same.dual_arm_tcp_gap_m < 0.08
    assert any("左臂" in v and "右臂" in v for v in res_lr_same.violations)

    # Separating lift heights by 0.45 m clears the dual-arm collision cleanly!
    res_lr_sep = checker.check_configuration(q_l_cross, q_r_cross, lift_left_m=0.60, lift_right_m=0.15)
    assert res_lr_sep.colliding is False
    assert res_lr_sep.dual_arm_tcp_gap_m > 0.44

    # 6. Trajectory checker flags mid-trajectory collision index
    q_safe_l = kin.get_preset_joints("left", "ready")
    bad_traj = [q_safe_l, q_l_cross, q_safe_l]
    res_traj = checker.check_trajectory("left", bad_traj, q_r_cross, lift_left_m=0.30, lift_right_m=0.30)
    assert res_traj.colliding is True
    assert res_traj.failed_waypoint_idx == 1


# ---------------------------------------------------------------------------
# 3. Strict IK Rejection, Collision Rejection, and Real/Mock Parity
# ---------------------------------------------------------------------------


@pytest.mark.parametrize("mode", ["mock", "real"])
def test_strict_ik_and_collision_rejection_leaves_joints_untouched(mode: str) -> None:
    backend, arms = _make_backend(mode)
    try:
        r_unfold = backend.handle_command(CommandEnvelope(request_id="u1", payload=ArmPresetCommand(arm="both", preset="ready")))
        assert r_unfold.ok is True
        _step_until_settled(backend)

        before = backend.get_telemetry().left_arm
        cmds_before = len(arms.joint_cmds) if arms is not None else 0

        # 1. Unreachable delta (+0.85 m forward) must be strictly rejected with ok=False
        r_unreach = backend.handle_command(
            CommandEnvelope(request_id="bad_ik", payload=ArmDeltaCommand(arm="left", dx=0.85))
        )
        assert r_unreach.ok is False
        assert "IK" in r_unreach.message
        after_unreach = backend.get_telemetry().left_arm
        assert after_unreach.joints_rad == before.joints_rad
        if arms is not None:
            assert len(arms.joint_cmds) == cmds_before

        # 2. Drive right arm inward first, then ask left arm to jump straight into right arm -> rejected
        r_move_r = backend.handle_command(
            CommandEnvelope(request_id="r_in", payload=ArmDeltaCommand(arm="right", dy=0.18))
        )
        assert r_move_r.ok is True
        backend.step(0.05)

        left_before_col = backend.get_telemetry().left_arm
        cmds_before_col = len(arms.joint_cmds) if arms is not None else 0
        r_col = backend.handle_command(
            CommandEnvelope(request_id="l_crash", payload=ArmDeltaCommand(arm="left", dy=-0.34))
        )
        assert r_col.ok is False
        assert backend.get_telemetry().left_arm.collision_blocked is True
        assert backend.get_telemetry().left_arm.joints_rad == left_before_col.joints_rad
        if arms is not None:
            assert len(arms.joint_cmds) == cmds_before_col

        # 3. Continuous twist driving left arm into right arm must halt cleanly before collision
        backend.handle_command(
            CommandEnvelope(request_id="tw_crash", payload=ArmTwistCommand(arm="left", vy=-0.20, duration_s=1.0))
        )
        for _ in range(30):
            backend.step(0.05)
        t_tw = backend.get_telemetry()
        assert t_tw.left_arm.collision_blocked is True
        assert t_tw.safety.dual_arm_gap_m >= 0.08
    finally:
        backend.close()


def test_mock_and_real_backend_solver_parity() -> None:
    mock_b, _ = _make_backend("mock")
    real_b, _ = _make_backend("real")
    try:
        for b in (mock_b, real_b):
            b.handle_command(CommandEnvelope(request_id="p_r", payload=ArmPresetCommand(arm="both", preset="ready")))
            _step_until_settled(b)
            rec = b.handle_command(
                CommandEnvelope(request_id="p_d", payload=ArmDeltaCommand(arm="left", dx=0.03, dz=-0.02, dpitch=0.12))
            )
            assert rec.ok is True
            b.step(0.05)

        tm = mock_b.get_telemetry()
        tr = real_b.get_telemetry()
        assert abs(tm.left_arm.end_pose.x - tr.left_arm.end_pose.x) < 3e-4
        assert abs(tm.left_arm.end_pose.y - tr.left_arm.end_pose.y) < 3e-4
        assert abs(tm.left_arm.end_pose.z - tr.left_arm.end_pose.z) < 3e-4
        assert abs(tm.safety.dual_arm_gap_m - tr.safety.dual_arm_gap_m) < 1e-3
    finally:
        mock_b.close()
        real_b.close()


# ---------------------------------------------------------------------------
# 4. Smooth Cosine Fold <-> Ready Trajectory & Velocity Cap
# ---------------------------------------------------------------------------


def test_cosine_trajectory_velocity_cap_and_smooth_profile() -> None:
    kin = PiperXKinematics()
    q0 = kin.get_preset_joints("left", "fold")
    q1 = kin.get_preset_joints("left", "ready")
    dt = 0.05
    vmax = 0.45

    traj = plan_joint_trajectory(q0, q1, max_joint_vel_rad_s=vmax, dt=dt)
    assert len(traj) > 10
    assert np.allclose(traj[-1], q1, atol=1e-9)

    pts = [q0] + traj
    step_vels = [float(np.max(np.abs(pts[i] - pts[i - 1])) / dt) for i in range(1, len(pts))]
    assert max(step_vels) <= vmax + 1e-6
    # Start & end velocities ramp smoothly from/to zero (< 20% of peak velocity)
    assert step_vels[0] < 0.2 * max(step_vels)
    assert step_vels[-1] < 0.2 * max(step_vels)


@pytest.mark.parametrize("mode", ["mock", "real"])
def test_smooth_fold_ready_fold_transition_and_speed_limit(mode: str) -> None:
    backend, _ = _make_backend(mode)
    try:
        t0 = backend.get_telemetry()
        assert t0.left_arm.posture_state == "folded"
        assert t0.right_arm.posture_state == "folded"

        # Unfold both arms smoothly
        rec = backend.handle_command(CommandEnvelope(request_id="unfold", payload=ArmPresetCommand(arm="both", preset="ready")))
        assert rec.ok is True
        assert backend.get_telemetry().left_arm.posture_state == "transitioning"
        assert backend.get_telemetry().action_state == "BUSY"

        prev_q = np.array(t0.left_arm.joints_rad, dtype=float)
        max_observed_vel = 0.0
        steps = 0
        while steps < 150:
            backend.step(0.05)
            steps += 1
            t = backend.get_telemetry()
            cur_q = np.array(t.left_arm.joints_rad, dtype=float)
            max_observed_vel = max(max_observed_vel, float(np.max(np.abs(cur_q - prev_q)) / 0.05))
            prev_q = cur_q
            if t.left_arm.posture_state == "ready" and t.right_arm.posture_state == "ready":
                break

        backend.step(0.05)
        t_ready = backend.get_telemetry()
        assert t_ready.left_arm.posture_state == "ready"
        assert t_ready.right_arm.posture_state == "ready"
        assert t_ready.action_state == "READY"
        assert max_observed_vel <= 0.50

        # Wrist camera look_inward & look_outward preserve ready posture cleanly
        for look in ("look_inward", "look_outward", "look_forward", "top_down"):
            r_look = backend.handle_command(
                CommandEnvelope(request_id=f"p_{look}", payload=ArmPresetCommand(arm="left", preset=look))
            )
            assert r_look.ok is True
            _step_until_settled(backend)
            assert backend.get_telemetry().left_arm.posture_state == "ready"

        # Fold both arms back smoothly
        r_fold = backend.handle_command(CommandEnvelope(request_id="fold", payload=ArmPresetCommand(arm="both", preset="fold")))
        assert r_fold.ok is True
        _step_until_settled(backend)
        t_folded = backend.get_telemetry()
        assert t_folded.left_arm.posture_state == "folded"
        assert t_folded.right_arm.posture_state == "folded"
    finally:
        backend.close()


# ---------------------------------------------------------------------------
# 5. Wi-Fi Teleop & CAN Mutual Exclusion Guard in PiperXHardwareAdapter
# ---------------------------------------------------------------------------


def test_piperx_adapter_can_mutual_exclusion_auto_stop_and_refuse() -> None:
    cfg = load_robot_config()

    # Case A: active piper-left-follower + auto_stop=True -> stops unit cleanly
    state = {"left_active": True, "right_active": False}
    history: list[list[str]] = []

    def runner_auto_stop(cmd: list[str]) -> tuple[int, str, str]:
        history.append(list(cmd))
        if cmd[:3] == ["systemctl", "--user", "is-active"]:
            unit = cmd[3]
            active = state["left_active"] if unit == "piper-left-follower" else state["right_active"]
            return (0, "active\n", "") if active else (3, "inactive\n", "")
        if cmd[:3] == ["systemctl", "--user", "stop"]:
            for u in cmd[3:]:
                if u == "piper-left-follower":
                    state["left_active"] = False
                if u == "piper-right-follower":
                    state["right_active"] = False
            return (0, "", "")
        if cmd[:2] == ["pgrep", "-af"]:
            return (1, "", "")
        return (0, "", "")

    cfg["arms"]["auto_stop_conflicting_teleop"] = True
    adapter_ok = PiperXHardwareAdapter(cfg, cmd_runner=runner_auto_stop)
    stopped = adapter_ok.ensure_can_exclusive()
    assert stopped == ["piper-left-follower"]
    assert ["systemctl", "--user", "stop", "piper-left-follower"] in history

    # Case B: active unit + auto_stop=False -> raises RuntimeError without stopping
    state["right_active"] = True
    cfg["arms"]["auto_stop_conflicting_teleop"] = False
    adapter_refuse = PiperXHardwareAdapter(cfg, cmd_runner=runner_auto_stop)
    with pytest.raises(RuntimeError, match="piper-right-follower"):
        adapter_refuse.ensure_can_exclusive()

    # Case C: stray piper_arm_trial.py process outside systemd -> raises RuntimeError even with auto_stop=True
    def runner_stray_proc(cmd: list[str]) -> tuple[int, str, str]:
        if cmd[:3] == ["systemctl", "--user", "is-active"]:
            return (3, "inactive\n", "")
        if cmd[:2] == ["pgrep", "-af"] and cmd[2] == "piper_arm_trial.py":
            return (0, "99999 python3 /home/agilex/piper_wifi_bridge/piper_arm_trial.py\n", "")
        return (1, "", "")

    cfg["arms"]["auto_stop_conflicting_teleop"] = True
    adapter_stray = PiperXHardwareAdapter(cfg, cmd_runner=runner_stray_proc)
    with pytest.raises(RuntimeError, match="piper_arm_trial.py"):
        adapter_stray.ensure_can_exclusive()


# ---------------------------------------------------------------------------
# 6. Protocol & Config CAD Alignment Verification
# ---------------------------------------------------------------------------


def test_protocol_extensions_and_cad_config_alignment() -> None:
    # All 9 preset literals parse cleanly
    for p in ("ready", "fold", "home", "stow", "top_down", "lift_test", "look_forward", "look_inward", "look_outward"):
        env = CommandEnvelope.model_validate({"request_id": f"p_{p}", "payload": {"cmd": "arm_preset", "arm": "both", "preset": p}})
        assert isinstance(env.payload, ArmPresetCommand) and env.payload.preset == p

    # ArmState backward-compatible defaults
    arm = ArmState.model_validate({"side": "left"})
    assert arm.posture_state == "folded"
    assert arm.manipulability == 0.0
    assert arm.min_singular_value == 0.0
    assert arm.collision_blocked is False

    # Config CAD alignment
    cfg = load_robot_config()
    assert abs(cfg["arms"]["tcp_offset_z_m"] - 0.1425) < 1e-9
    assert cfg["arms"]["auto_stop_conflicting_teleop"] is True
    assert cfg["arms"]["mount_left_in_base_link"] == [0.4155, 0.201, 0.111998]
    assert cfg["arms"]["mount_right_in_base_link"] == [0.4155, -0.201, 0.111998]
    assert cfg["cameras"]["scene"]["rgb_topic"] == "/camera_f/color/image_raw"
    assert cfg["cameras"]["scene"]["depth_topic"] == "/camera_f/aligned_depth_to_color/image_raw"
    assert cfg["cameras"]["left_wrist"]["depth_topic"] == "/camera_l/aligned_depth_to_color/image_raw"
    assert cfg["cameras"]["right_wrist"]["depth_topic"] == "/camera_r/aligned_depth_to_color/image_raw"
    assert abs(cfg["cameras"]["scene"]["mount_x_m"] - 0.3093) < 1e-4
    assert abs(cfg["cameras"]["scene"]["mount_y_m"] - 0.032) < 1e-4
    assert abs(cfg["cameras"]["scene"]["mount_z_m"] - 0.8935) < 1e-4
    assert abs(cfg["cameras"]["scene"]["pitch_down_deg"] - 13.65) < 1e-2


def test_minimum_jerk_acc_cap_no_mode_spam_and_soft_twist_ramp() -> None:
    kin = PiperXKinematics()
    q0 = kin.get_preset_joints("left", "fold")
    q1 = kin.get_preset_joints("left", "ready")
    dt = 0.05
    amax = 0.90
    traj = plan_joint_trajectory(q0, q1, max_joint_vel_rad_s=0.45, dt=dt, max_joint_acc_rad_s2=amax)
    pts = [q0] + traj
    vels = [(pts[i] - pts[i - 1]) / dt for i in range(1, len(pts))]
    accs = [float(np.max(np.abs(vels[i] - vels[i - 1])) / dt) for i in range(1, len(vels))]
    assert max(accs) <= amax + 0.05
    # Minimum-jerk quintic starts and ends smoothly with near-zero boundary acceleration
    assert accs[0] < 0.25 * max(accs)
    assert accs[-1] < 0.25 * max(accs)

    # Verify PiperXHardwareAdapter configures smooth firmware limits ONCE and never spams set_speed_percent/set_motion_mode
    calls: list[tuple[str, object]] = []

    class RecordingArm:
        def set_auto_set_motion_mode_enabled(self, flag: bool) -> None:
            calls.append(("auto_mode", flag))

        def set_payload(self, p: str) -> bool:
            calls.append(("payload", p))
            return True

        def set_joint_acc_limits(self, idx: int, acc: float) -> bool:
            calls.append(("acc_limit", (idx, acc)))
            return True

        def set_speed_percent(self, pct: int) -> None:
            calls.append(("speed_pct", pct))

        def set_motion_mode(self, mode: str) -> None:
            calls.append(("motion_mode", mode))

        def move_j(self, q: list[float]) -> None:
            calls.append(("move_j", list(q)))

    cfg = load_robot_config("configs/lunarbot-mini.real.yaml")
    adapter = PiperXHardwareAdapter(cfg)
    handle = RecordingArm()
    adapter._handles["left"] = handle
    adapter._enabled["left"] = True
    adapter._apply_pyagxarm_smooth_config(handle, "left")

    for k in range(10):
        adapter.send_joint_target("left", [0.01 * k, 0.0, 0.0, 0.64, 0.0, 0.0], speed_ratio=0.3 + 0.05 * k)

    assert ("auto_mode", False) in calls
    assert ("payload", "half") in calls
    assert ("acc_limit", (255, 1.5)) in calls
    # set_speed_percent and set_motion_mode sent ONCE during setup, ZERO times during 10 streaming ticks
    assert sum(1 for k, _ in calls if k == "speed_pct") == 1
    assert sum(1 for k, _ in calls if k == "motion_mode") == 1
    assert sum(1 for k, _ in calls if k == "move_j") == 10

    # Verify RealRobotBackend soft-start ramps fast twist instead of jumping to 180 mm/s in 1 tick
    backend, _ = _make_backend("real")
    try:
        backend.handle_command(CommandEnvelope(request_id="r", payload=ArmPresetCommand(arm="both", preset="ready")))
        for _ in range(130):
            backend.step(0.05)
        backend.handle_command(
            CommandEnvelope(
                request_id="tw_fast",
                payload=ArmTwistCommand(arm="left", vx=0.18, frame="base", duration_s=0.5),
            )
        )
        backend.step(0.05)
        v1 = backend.get_telemetry().left_arm.tcp_vel_base[0]
        backend.step(0.05)
        v2 = backend.get_telemetry().left_arm.tcp_vel_base[0]
        assert 0.01 < v1 < 0.08  # Smoothly ramped on tick 1 (not instant 0.18 m/s shock!)
        assert v2 > v1
    finally:
        backend.close()


def test_real_folded_sag_never_deadlocks_lift_or_arm_escape() -> None:
    cfg = load_robot_config("configs/lunarbot-mini.real.yaml")
    cc = WholeRobotCollisionChecker(cfg)
    # Exact live encoder reading from physical PiPER-X folded rest (J2 sagged -2.1 deg)
    ql_live = [0.0031, -0.0367, 0.0399, 0.6468, 0.0, 0.0]
    qr_live = [0.0, 0.009, -0.01, 0.6396, 0.0, 0.0]

    res = cc.check_configuration(ql_live, qr_live, 0.0, 0.0, 0.0, 0.0)
    assert res.colliding is False, res.reason
    assert cc.check_lift_trajectory(ql_live, qr_live, 0.0, 0.40, 0.0, 0.40, 0.0, 0.0).colliding is False

    # Even with an artificially tight margin that triggers a soft static warning at folded start,
    # vertical lift (unchanged mast clearance) and unfolding away from the mast must NOT deadlock!
    cfg_tight = load_robot_config("configs/lunarbot-mini.real.yaml")
    cfg_tight["safety"]["body_collision_margin_m"] = 0.020
    cc_tight = WholeRobotCollisionChecker(cfg_tight)
    r0 = cc_tight.check_configuration(ql_live, qr_live, 0.0, 0.0, 0.0, 0.0)
    assert r0.colliding is True and r0.min_clearance_m > 0.0
    assert cc_tight.check_lift_trajectory(ql_live, qr_live, 0.0, 0.30, 0.0, 0.30, 0.0, 0.0).colliding is False
    kin = PiperXKinematics.from_config(cfg_tight)
    traj_escape = kin.plan_joint_trajectory(ql_live, kin.get_preset_joints("left", "ready"))
    assert (
        cc_tight.check_trajectory("left", traj_escape, qr_live, 0.0, 0.0, 0.0, 0.0, q_start=ql_live).colliding
        is False
    )


@pytest.mark.parametrize("mode", ["mock", "real"])
def test_arm_base_yaw_outward_rear_reach_and_safe_two_stage_fold(mode: str) -> None:
    backend, _ = _make_backend(mode)
    try:
        assert backend.handle_command(
            CommandEnvelope(request_id="r", payload=ArmPresetCommand(arm="left", preset="ready"))
        ).ok is True
        _step_until_settled(backend)

        # Rotate left arm outward to +135 deg (behind arm mount x < 0, no artificial air wall!)
        rec_out = backend.handle_command(
            CommandEnvelope(request_id="yaw135", payload=ArmBaseYawCommand(arm="left", target_deg=135.0))
        )
        assert rec_out.ok is True, rec_out.message
        _step_until_settled(backend, max_steps=260)
        t_rear = backend.get_telemetry().left_arm
        assert math.degrees(t_rear.joints_rad[0]) > 130.0
        assert t_rear.end_pose.x < -0.25  # Reached cleanly behind arm base plate!

        # Relative step outward (+30 -> clamped at physical +149.5 deg)
        rec_step = backend.handle_command(
            CommandEnvelope(request_id="yaw_more", payload=ArmBaseYawCommand(arm="left", delta_deg=30.0))
        )
        assert rec_step.ok is True and rec_step.clamped is True
        _step_until_settled(backend, max_steps=100)

        # One-click fold from J1=+149.5 deg automatically executes 2-stage safe fold (clears Helios LiDAR!)
        rec_fold = backend.handle_command(
            CommandEnvelope(request_id="fold2", payload=ArmPresetCommand(arm="left", preset="fold"))
        )
        assert rec_fold.ok is True, rec_fold.message
        _step_until_settled(backend, max_steps=380)
        assert backend.get_telemetry().left_arm.posture_state == "folded"

        # Unfold both arms and verify inward rotation into right arm / body is STILL blocked by 3D CAD collision!
        assert backend.handle_command(
            CommandEnvelope(request_id="r2", payload=ArmPresetCommand(arm="both", preset="ready"))
        ).ok is True
        _step_until_settled(backend)
        rec_in = backend.handle_command(
            CommandEnvelope(request_id="yaw_in", payload=ArmBaseYawCommand(arm="left", target_deg=-70.0))
        )
        assert rec_in.ok is False and rec_in.details.get("collision_blocked") is True
    finally:
        backend.close()
