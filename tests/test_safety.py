"""Unit tests for onboard SafetyGuard and PiperXKinematics."""

from __future__ import annotations

import math

import numpy as np

from robot_portal.config import load_robot_config
from robot_portal.kinematics import PiperXKinematics
from robot_portal.safety import SafetyGuard
from shared.protocol import Pose6D


def test_watchdog_trips_after_timeout() -> None:
    cfg = load_robot_config()
    guard = SafetyGuard(cfg)
    guard.register_client_activity(now=100.0)
    assert guard.check_watchdog(now=100.1) is False
    assert guard.check_watchdog(now=101.0) is True
    ok, reason = guard.can_move()
    assert not ok and "看门狗" in reason


def test_lidar_blocks_forward_only_and_allows_retreat() -> None:
    cfg = load_robot_config()
    guard = SafetyGuard(cfg)
    # Front obstacle at 0.30 m (< 0.45 m), all other sectors open
    sectors = [0.30, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0]

    fwd = guard.filter_base_velocity(0.30, 0.15, 0.0, sectors)
    assert fwd.clamped is True
    assert fwd.vx == 0.0
    assert abs(fwd.vy - 0.15) < 1e-6  # lateral strafe still permitted

    back = guard.filter_base_velocity(-0.30, 0.0, 0.0, sectors)
    assert back.clamped is False
    assert abs(back.vx + 0.30) < 1e-6


def test_arm_z_floor_and_dual_arm_gap_guard() -> None:
    cfg = load_robot_config()
    guard = SafetyGuard(cfg)

    cur_left = Pose6D(x=0.35, y=0.10, z=0.20)
    right = Pose6D(x=0.35, y=-0.02, z=0.20)

    # Descend below z_floor (0.05m) -> clamped
    res_floor = guard.guard_arm_target("left", cur_left, Pose6D(x=0.35, y=0.10, z=-0.05), right)
    assert res_floor.clamped is True
    assert res_floor.pose.z >= 0.05

    # Move left arm right into right arm (gap would become 0.03m < 0.08m) -> blocked
    res_gap = guard.guard_arm_target("left", cur_left, Pose6D(x=0.35, y=0.01, z=0.20), right)
    assert res_gap.clamped is True
    assert res_gap.gap_warn is True
    assert abs(res_gap.pose.y - cur_left.y) < 1e-6


def test_pose_divergence_detection() -> None:
    cfg = load_robot_config()
    guard = SafetyGuard(cfg)
    diverged, err = guard.check_pose_divergence(Pose6D(x=0.3, y=0.2, z=0.2), Pose6D(x=0.4, y=0.2, z=0.2))
    assert diverged is True
    assert err > 0.09


def test_piperx_fk_and_ik_bounded_convergence() -> None:
    kin = PiperXKinematics()
    q_ref = np.array([0.2, 1.3, -1.1, 0.1, 0.3, -0.2], dtype=float)
    pos, rot = kin.fk(q_ref)
    target_pos = pos + np.array([0.02, -0.015, 0.01])
    res = kin.ik_bounded(target_pos, rot, q_ref, ori_flex_rad=math.radians(15.0))
    assert res.converged is True
    assert res.pos_err_m < 0.003


def test_piperx_differential_ik_tracks_twist_and_damps_singularity() -> None:
    kin = PiperXKinematics()
    q = np.array([0.55, 1.45, -1.25, 0.0, 0.75, 0.0], dtype=float)
    pos0, _ = kin.fk(q)
    twist = np.array([0.08, -0.06, 0.04, 0.0, 0.3, -0.4], dtype=float)
    dt = 0.05
    diff = kin.step_differential_ik(q, twist, dt)
    dp = diff.pos_achieved - pos0
    # Over 50 ms at [0.08, -0.06, 0.04] m/s -> ~ [4, -3, 2] mm
    assert abs(dp[0] - 0.004) < 0.001
    assert abs(dp[1] + 0.003) < 0.001
    assert abs(dp[2] - 0.002) < 0.001
    assert diff.singularity_damped is False

    # Near outstretched shoulder/elbow singularity -> adaptive damping triggers cleanly without NaN
    q_sing = np.array([0.0, 0.1, -0.02, 0.0, 0.0, 0.0], dtype=float)
    diff_sing = kin.step_differential_ik(q_sing, np.array([0.1, 0.0, 0.0, 0.0, 0.0, 0.0]), dt)
    assert diff_sing.singularity_damped is True
    assert np.all(np.isfinite(diff_sing.joints_rad))
