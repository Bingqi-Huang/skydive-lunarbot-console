"""Cross-subsystem safety hardening, concurrency, camera adapter, and perf regression tests.

Covers every P0/P1 edge case from the cross-subsystem safety review:
- Independent per-column dual-lift stepping (never averages unequal heights)
- Whole-robot CAD collision pre-check & runtime guard on lift motion
- Auto-rezero latch on hardware stop_flag / explicit cancellation
- E-Stop control-epoch compensation for in-flight nav_goal & lift RPCs + visible stop failures
- Non-blocking WS heartbeats during slow RPCs
- Navis WS reconnect latest-only TTL velocity slot (zero stale replay)
- Exact 2D convex-cone multi-obstacle LiDAR velocity projection
- Arm preset z_floor_m & workspace enforcement
- Closed-loop trajectory divergence abort & resync on frozen encoders
- Control-loop crash fault latch, fail-safe E-Stop, unhealthy /api/health, and guaranteed close()
- Dedicated RosCameraAdapter with NavisAdapter (on-demand JPEG cache + CameraInfo depth projection)
- MuJoCo RGB-only streaming pass, JPEG cache reuse, and CPU-fallback dual-lift rendering
"""

from __future__ import annotations

import asyncio
import json
import threading
import time
from concurrent.futures import ThreadPoolExecutor

import cv2
import numpy as np
import pytest
from fastapi.testclient import TestClient

from deploy.lift.lift_auto_rezero import AutoRezeroSupervisor
from robot_portal.backends import (
    Ids850ProLiftAdapter,
    MockRobotBackend,
    MuJoCoCameraRenderer,
    NavisAdapter,
    PiperXHardwareAdapter,
    RealRobotBackend,
    RosCameraAdapter,
)
from robot_portal.backends.mujoco_sim import _SHARED_RUNTIME, build_visual_state
from robot_portal.config import load_robot_config
from robot_portal.main import create_portal_app
from robot_portal.safety import SafetyGuard
from shared.protocol import (
    ArmPresetCommand,
    BaseMoveCommand,
    CommandEnvelope,
    EStopCommand,
    HeartbeatPing,
    LiftCommand,
    NavCancelCommand,
    NavGoalCommand,
)
from tests.test_lift_adapter import FakeLiftTransport
from tests.test_navis_adapter import FakeNavisHttp
from tests.test_real_backend import FakePiperXAdapter, FakeRosAdapter


def _make_real_stack(
    heights: tuple[int, int] = (300, 300),
    crossed: bool = False,
    z_floor: float = 0.05,
    camera_adapter: RosCameraAdapter | None = None,
):
    cfg = load_robot_config("configs/robot.example.yaml")
    cfg["backend"]["mode"] = "real"
    cfg["lift"]["driver"] = "ids850pro_ros2"
    cfg["arms"]["left"]["z_floor_m"] = z_floor
    ros = FakeRosAdapter(cfg)
    arms = FakePiperXAdapter(cfg, ros)
    if crossed:
        for side, j1 in (("left", -0.42), ("right", 0.42)):
            arms._last_joints[side] = [j1, 1.35, -1.35, 0.35, 0.0, 0.0]
    tr = FakeLiftTransport()
    lift = Ids850ProLiftAdapter(cfg, ros_adapter=ros, transport=tr)
    tr.adapter = lift
    for side, h in zip(("left", "right"), heights):
        lift.ingest_online(side, True)
        lift.ingest_motor_state(side, {"init_state": True, "back_height": h, "target_height": h})
    backend = RealRobotBackend(cfg, ros, arms, lift, camera_adapter=camera_adapter)
    return backend, tr


def test_dual_lift_step_preserves_independent_heights_real_and_mock() -> None:
    # Real backend: left=60cm, right=15cm, both +5cm -> left=65cm (never lowered!), right=20cm
    b, tr = _make_real_stack((600, 150))
    b.start()
    try:
        rec = b.handle_command(CommandEnvelope(payload=LiftCommand(mode="step", side="both", delta_m=0.05)))
        assert rec.ok is True
        assert all(mm >= 650 for sides, mm, _ in tr.move_calls if "left" in sides), tr.move_calls
        assert any(mm == 200 for sides, mm, _ in tr.move_calls if "right" in sides), tr.move_calls
        t = b.get_telemetry()
        assert t.lift.left is not None and abs(t.lift.left.height_m - 0.65) < 1e-3
        assert t.lift.right is not None and abs(t.lift.right.height_m - 0.20) < 1e-3
    finally:
        b.close()

    # Mock backend parity
    cfg = load_robot_config("configs/robot.example.yaml")
    cfg["mock"] = {"use_mujoco_cameras": False}
    mb = MockRobotBackend(cfg)
    try:
        mb.handle_command(CommandEnvelope(payload=LiftCommand(mode="target", side="left", target_m=0.60)))
        mb.handle_command(CommandEnvelope(payload=LiftCommand(mode="target", side="right", target_m=0.15)))
        rec_m = mb.handle_command(CommandEnvelope(payload=LiftCommand(mode="step", side="both", delta_m=0.05)))
        assert rec_m.ok is True
        tm = mb.get_telemetry()
        assert tm.lift.left is not None and abs(tm.lift.left.height_m - 0.65) < 1e-3
        assert tm.lift.right is not None and abs(tm.lift.right.height_m - 0.20) < 1e-3
    finally:
        mb.close()


def test_lift_collision_precheck_blocks_crossed_arms_closure() -> None:
    b, tr = _make_real_stack((600, 150), crossed=True)
    b.start()
    try:
        assert not b.collision.check_configuration(
            b._arm_q_cmd["left"], b._arm_q_cmd["right"], 0.60, 0.15, 0.07, 0.07
        ).colliding
        assert b.collision.check_configuration(
            b._arm_q_cmd["left"], b._arm_q_cmd["right"], 0.30, 0.30, 0.07, 0.07
        ).colliding

        rec = b.handle_command(CommandEnvelope(payload=LiftCommand(mode="preset", preset="table")))
        b.step(0.05)
        assert rec.ok is False
        assert rec.details.get("collision_blocked") is True
        assert tr.move_calls == []
        ll, lr = b._current_lift_heights()
        assert not b.collision.check_configuration(
            b._arm_q_cmd["left"], b._arm_q_cmd["right"], ll, lr, 0.07, 0.07
        ).colliding
        assert b.get_telemetry().safety.self_collision_active is True
    finally:
        b.close()


def test_auto_rezero_latches_on_stop_flag_and_cancel_until_explicit_clear() -> None:
    s = AutoRezeroSupervisor()
    s.on_online("left", True, now=1.0)
    s.on_motor_state("left", {"init_state": False, "run_state": False}, now=2.0)
    assert s.poll(now=3.0) == ["left"]

    s.on_homing_result("left", "rezero cancelled: stop", now=4.0)
    s.on_motor_state("left", {"init_state": False, "run_state": False, "stop_flag": True}, now=25.0)
    assert s.poll(now=25.0) == []
    assert s.snapshot()["axes"]["left"]["manual_stop_latched"] is True

    # Still latched even after stop_flag clears until operator explicitly clears latch
    s.on_motor_state("left", {"init_state": False, "run_state": False, "stop_flag": False}, now=45.0)
    assert s.poll(now=45.0) == []

    # Explicit operator clear allows auto-rezero to resume
    s.clear_manual_stop("left")
    assert s.poll(now=50.0) == ["left"]


def test_estop_surfaces_lift_stop_failure_and_compensates_overlapping_nav_goal() -> None:
    b, tr = _make_real_stack()
    tr.next_stop_results = {"left": (False, "timeout"), "right": (False, "timeout")}
    with TestClient(create_portal_app(b)) as client:
        res = client.post("/api/estop").json()
        assert tr.stop_calls
        assert res["ok"] is False
        assert res["estop_active"] is True
        assert any("timeout" in e for e in res.get("errors", [])), res

    # Race condition: E-Stop while nav_goal HTTP/ROS RPC is in flight
    b2, _ = _make_real_stack()
    b2.start()
    entered, resume = threading.Event(), threading.Event()

    def slow_goal(*args):
        entered.set()
        assert resume.wait(3.0)
        b2.ros.nav_goals.append(args)

    b2.ros.publish_nav_goal = slow_goal
    try:
        with ThreadPoolExecutor(1) as pool:
            fut = pool.submit(b2.handle_command, CommandEnvelope(payload=NavGoalCommand(x=1.0, y=2.0)))
            assert entered.wait(2.0)
            b2.engage_estop("race_test")
            resume.set()
            rec = fut.result()
        b2.step(0.05)
        assert rec.ok is False
        assert b2.get_telemetry().nav.status != "navigating"
        assert b2.ros.nav_cancels >= 1
    finally:
        b2.close()


def test_ws_heartbeats_not_blocked_during_slow_nav_goal() -> None:
    b, _ = _make_real_stack()
    b.ros.publish_nav_goal = lambda *args: time.sleep(0.65)
    with TestClient(create_portal_app(b)) as client:
        with client.websocket_connect("/ws/control") as ws:
            ws.send_json({"request_id": "goal", "payload": {"cmd": "nav_goal", "x": 1.0, "y": 1.0}})
            for i in range(6):
                time.sleep(0.12)
                ws.send_json({"request_id": f"hb_{i}", "payload": {"cmd": "heartbeat"}})
            assert b.arms_hw.stop_calls == 0, b.arms_hw.stop_calls


def test_navis_ws_reconnect_never_replays_stale_velocities() -> None:
    async def _probe() -> None:
        cfg = load_robot_config("configs/robot.example.yaml")
        cfg["navis"]["auto_mapping_on_explore"] = False
        adapter = NavisAdapter(cfg, http_client=FakeNavisHttp().client())
        sent_vx: list[float] = []

        class Sink:
            async def send(self, msg: str) -> None:
                data = json.loads(msg)
                if data.get("topic") == adapter.cmd_vel_topic:
                    sent_vx.append(float(data["msg"]["linear"]["x"]))

        adapter._ws_loop = asyncio.get_running_loop()
        adapter._ws_send_queue = asyncio.Queue(maxsize=128)
        try:
            assert not adapter._ws_connected
            for v in (0.2, 0.25, 0.3, 0.0):
                adapter.publish_cmd_vel(v, 0.0, 0.0)
            await asyncio.sleep(0.4)
            adapter._ws_connected = True
            task = asyncio.create_task(adapter._ws_sender_loop(Sink()))
            await asyncio.sleep(0.03)
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
            assert not any(abs(x) > 1e-4 for x in sent_vx), sent_vx
        finally:
            adapter._ws_loop = None
            adapter.close()

    asyncio.run(_probe())


def test_lidar_exact_2d_cone_projection_handles_multiple_blocked_sectors() -> None:
    guard = SafetyGuard({})
    # Front (0) and Back-Left (3) both blocked at 0.20 m -> (0.3, 0.3) must respect BOTH constraints
    res = guard.filter_base_velocity(0.3, 0.3, 0.0, [0.2, 2.0, 2.0, 0.2, 2.0, 2.0, 2.0, 2.0])
    assert res.vx <= 1e-4 and (res.vy - res.vx) <= 1e-4, res
    assert res.clamped is True

    # Single Front obstacle still allows clean lateral sliding
    slide = guard.filter_base_velocity(0.3, 0.25, 0.0, [0.2, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0])
    assert slide.vx <= 1e-4 and abs(slide.vy - 0.25) < 1e-4, slide


def test_arm_preset_respects_calibrated_z_floor_and_aborts_on_frozen_encoder() -> None:
    # 1. Calibrated z_floor = 0.25 m blocks top_down (which dips to ~0.222 m) from ready pose
    b, _ = _make_real_stack(z_floor=0.25)
    b.arms_hw._last_joints["left"] = b.kin.get_preset_joints("left", "ready").tolist()
    b.start()
    try:
        assert b.get_telemetry().left_arm.end_pose.z >= 0.25
        rec = b.handle_command(CommandEnvelope(payload=ArmPresetCommand(arm="left", preset="top_down")))
        assert rec.ok is False
        assert rec.details.get("z_floor_blocked") is True
        for _ in range(30):
            b.safety.register_client_activity()
            b.step(0.05)
            assert b.get_telemetry().left_arm.end_pose.z >= 0.25
    finally:
        b.close()

    # 2. Frozen encoder during look_outward trajectory must abort, resync, and report non-ok ik_status
    b2, _ = _make_real_stack()
    b2.start()
    try:
        b2.arms_hw.freeze_encoders["left"] = True
        b2.handle_command(CommandEnvelope(payload=ArmPresetCommand(arm="left", preset="look_outward")))
        for _ in range(50):
            b2.safety.register_client_activity()
            b2.step(0.05)
        t = b2.get_telemetry()
        diverged, err = b2.safety.check_pose_divergence(b2._arm_setpoints["left"], t.left_arm.end_pose)
        assert not diverged, err
        assert t.left_arm.ik_status == "diverged"
        assert b2._arm_trajectories["left"] == []
    finally:
        b2.close()


def test_dead_control_loop_reports_unhealthy_engages_estop_and_closes_backend() -> None:
    b, tr = _make_real_stack()
    orig_step = b.step
    orig_close = b.close
    steps: list[float] = []
    closed = threading.Event()

    def flaky_step(dt: float) -> None:
        steps.append(dt)
        if len(steps) == 2:
            raise RuntimeError("injected step failure")
        orig_step(dt)

    def tracked_close() -> None:
        closed.set()
        orig_close()

    b.step = flaky_step  # type: ignore[method-assign]
    b.close = tracked_close  # type: ignore[method-assign]

    with TestClient(create_portal_app(b)) as client:
        time.sleep(0.35)
        health = client.get("/api/health").json()
        assert health["ok"] is False
        assert health["control_loop_alive"] is False
        assert "injected step failure" in str(health.get("fault", ""))
        assert health["estop_active"] is True
        assert tr.stop_calls  # Fail-safe E-Stop halted lift columns
    assert closed.is_set()  # backend.close() was NOT skipped on shutdown!


def test_ros_camera_adapter_serves_live_realsense_in_navis_mode_with_caching() -> None:
    cfg = load_robot_config("configs/robot.example.yaml")
    cfg["backend"]["mode"] = "real"
    cfg["backend"]["nav_driver"] = "navis"
    cfg["backend"]["camera_driver"] = "ros_realsense"
    cfg["navis"]["auto_mapping_on_explore"] = False
    cfg["lift"]["driver"] = "noop"
    cfg["arms"]["driver"] = "noop"

    navis = NavisAdapter(cfg, http_client=FakeNavisHttp().client())
    cam = RosCameraAdapter(cfg)
    backend = RealRobotBackend(cfg, ros_adapter=navis, camera_adapter=cam)
    try:
        # Before frames arrive, returns valid placeholder JPEG and invalid depth
        ph = backend.get_camera_jpeg("scene", depth=False)
        assert ph[:2] == b"\xff\xd8"
        assert backend.query_depth("scene", 0.5, 0.5).valid is False

        # Ingest synthetic BGR + metric depth + CameraInfo intrinsics
        bgr = np.full((480, 640, 3), (40, 120, 210), dtype=np.uint8)
        depth = np.full((480, 640), 1.25, dtype=np.float32)
        cam.ingest_rgb("scene", bgr)
        cam.ingest_depth("scene", depth)
        cam.ingest_camera_info("scene", fx=600.0, fy=600.0, cx=320.0, cy=240.0)

        jpg1 = backend.get_camera_jpeg("scene", depth=False)
        jpg2 = backend.get_camera_jpeg("scene", depth=False)
        assert jpg1[:2] == b"\xff\xd8" and jpg1 != ph
        assert jpg1 is jpg2  # Cached exact bytes reused on unchanged frame

        d_jpg = backend.get_camera_jpeg("scene", depth=True)
        assert d_jpg[:2] == b"\xff\xd8"

        dq = backend.query_depth("scene", 0.75, 0.5)
        assert dq.valid is True
        assert abs(dq.depth_m - 1.25) < 1e-2
        # u=0.75 -> px=479 -> (479 - 320) * 1.25 / 600 ≈ +0.331 m
        assert abs(dq.point_cam_xyz[0] - 0.331) < 0.01
        assert abs(dq.point_cam_xyz[2] - 1.25) < 0.01
    finally:
        backend.close()


def test_mujoco_cpu_fallback_independent_dual_lift_and_rgb_only_cache() -> None:
    renderer = MuJoCoCameraRenderer(width=320, height=240)
    try:
        if not renderer.available:
            pytest.skip("mujoco not installed")
        # Force CPU fallback render directly to verify independent dual-lift visibility
        s_a = build_visual_state(
            base_x=-1.25,
            base_y=0.10,
            base_yaw=0.0,
            wheel_steering_rad=[0.0] * 4,
            wheel_spin_rad=[0.0] * 4,
            left_lift_m=0.10,
            right_lift_m=0.55,
            left_q=[0.15, 1.30, -1.35, 0.35, 0.0, 0.0],
            right_q=[-0.15, 1.30, -1.35, 0.35, 0.0, 0.0],
            left_gripper_m=0.07,
            right_gripper_m=0.07,
        )
        s_b = build_visual_state(
            base_x=-1.25,
            base_y=0.10,
            base_yaw=0.0,
            wheel_steering_rad=[0.0] * 4,
            wheel_spin_rad=[0.0] * 4,
            left_lift_m=0.55,
            right_lift_m=0.10,
            left_q=[0.15, 1.30, -1.35, 0.35, 0.0, 0.0],
            right_q=[-0.15, 1.30, -1.35, 0.35, 0.0, 0.0],
            left_gripper_m=0.07,
            right_gripper_m=0.07,
        )

        def _cpu_pair(st):
            entry = _SHARED_RUNTIME._get_or_create(renderer._scene_path, 320, 240)
            _SHARED_RUNTIME._apply_state(entry, st)
            return _SHARED_RUNTIME._render_cpu_fallback(entry, "scene_camera_color")

        bgr_a, _ = _SHARED_RUNTIME._submit(lambda: _cpu_pair(s_a)).result(timeout=10.0)
        bgr_b, _ = _SHARED_RUNTIME._submit(lambda: _cpu_pair(s_b)).result(timeout=10.0)
        diff = float(np.mean(np.abs(bgr_a.astype(np.float32) - bgr_b.astype(np.float32))))
        assert diff > 0.5, f"CPU fallback dual-lift diff too small: {diff:.3f}"

        # Verify RGB-only render path returns valid BGR and caches across identical state
        rgb1 = renderer.render_rgb("scene", s_a, allow_stale=False)
        rgb2 = renderer.render_rgb("scene", s_a, allow_stale=False)
        assert rgb1 is not None and rgb2 is rgb1
    finally:
        renderer.close()


def test_estop_between_unequal_dual_lift_never_issues_second_move() -> None:
    # 1. E-Stop firing while move_to(left) is in flight must not deadlock and must block move_to(right)
    b, tr = _make_real_stack((600, 150))
    b.start()
    trace: list[tuple] = []
    started = threading.Event()
    resume = threading.Event()

    def intercept(sides, mm, mode):
        trace.append(("move", sides, mm, b.safety.estop_active))
        if sides == ("left",):
            started.set()
            assert resume.wait(3.0)

    tr.on_move_hook = intercept
    try:
        with ThreadPoolExecutor(1) as pool:
            fut = pool.submit(b.handle_command, CommandEnvelope(payload=LiftCommand(mode="step", delta_m=0.05)))
            assert started.wait(2.0)
            res = b.engage_estop("mid_dual_lift")
            trace.append(("stop", res["ok"]))
            resume.set()
            rec = fut.result(timeout=3.0)
        assert rec.ok is False
        assert not any(row[0] == "move" and row[-1] for row in trace), trace
        assert not any(sides == ("right",) for sides, _, _ in tr.move_calls), tr.move_calls
        assert len(tr.stop_calls) >= 2  # engage_estop stop + compensating stop after move_to(left)
    finally:
        b.close()

    # 2. Explicit LiftCommand(mode="stop") between left & right moves also cancels second column
    b2, tr2 = _make_real_stack((600, 150))
    b2.start()
    started2 = threading.Event()
    resume2 = threading.Event()

    def intercept2(sides, mm, mode):
        if sides == ("left",):
            started2.set()
            assert resume2.wait(3.0)

    tr2.on_move_hook = intercept2
    try:
        with ThreadPoolExecutor(1) as pool:
            fut2 = pool.submit(b2.handle_command, CommandEnvelope(payload=LiftCommand(mode="step", delta_m=0.05)))
            assert started2.wait(2.0)
            stop_rec = b2.handle_command(CommandEnvelope(payload=LiftCommand(mode="stop", side="both")))
            assert stop_rec.ok is True
            resume2.set()
            rec2 = fut2.result(timeout=3.0)
        assert rec2.ok is False
        assert not any(sides == ("right",) for sides, _, _ in tr2.move_calls), tr2.move_calls
    finally:
        b2.close()


@pytest.mark.parametrize("trigger", ["nav_cancel", "watchdog", "manual_base"])
def test_in_flight_nav_goal_invalidated_by_cancel_watchdog_and_manual_takeover(trigger: str) -> None:
    b, _ = _make_real_stack()
    b.start()
    started = threading.Event()
    resume = threading.Event()
    trace: list[str] = []

    def slow_goal(*args):
        started.set()
        assert resume.wait(3.0)
        trace.append("goal_accepted")

    b.ros.publish_nav_goal = slow_goal
    b.ros.cancel_nav = lambda: trace.append("cancel")
    try:
        with ThreadPoolExecutor(1) as pool:
            fut = pool.submit(b.handle_command, CommandEnvelope(payload=NavGoalCommand(x=1.0, y=2.0)))
            assert started.wait(2.0)
            if trigger == "nav_cancel":
                assert b.handle_command(CommandEnvelope(payload=NavCancelCommand())).ok is True
            elif trigger == "watchdog":
                b.safety._last_heartbeat_mono -= 1.0
                b.step(0.05)
                assert b.safety.watchdog_tripped is True
                trace.append("watchdog")
                # Even if a heartbeat clears watchdog_tripped before publish_nav_goal returns, epoch invalidates it
                b.handle_command(CommandEnvelope(payload=HeartbeatPing()))
            else:
                # Non-zero manual base command takes over from in-flight nav_goal
                mv = b.handle_command(
                    CommandEnvelope(payload=BaseMoveCommand(vx=0.2, vy=0.0, wz=0.0, duration_s=0.3))
                )
                assert mv.ok is True
                trace.append("manual_base")
            resume.set()
            rec = fut.result(timeout=3.0)
            assert b.ros.cmd_vel_history[-1] == (0.0, 0.0, 0.0)
            b.step(0.05)
        assert rec.ok is False
        assert b._nav.status != "navigating"
        assert trace[-1] == "cancel", trace
        if trigger == "manual_base":
            # Active manual base takeover continues driving after stale nav_goal is canceled
            assert b.ros.cmd_vel_history[-1] == (0.2, 0.0, 0.0)
        else:
            assert b.ros.cmd_vel_history[-1] == (0.0, 0.0, 0.0)

        # NavCancelCommand must remain allowed even when E-Stop or watchdog is active
        b.engage_estop("cancel_check")
        assert b.handle_command(CommandEnvelope(payload=NavCancelCommand())).ok is True
    finally:
        b.close()


def test_arm_sdk_stop_failure_reaches_estop_report() -> None:
    b, _ = _make_real_stack()
    b.start()
    right_stopped = []

    class FailingLeftHandle:
        def electronic_emergency_stop(self):
            raise RuntimeError("simulated left CAN stop failure")

    class HealthyRightHandle:
        def electronic_emergency_stop(self):
            right_stopped.append(True)

    hw = PiperXHardwareAdapter(b.config, ros_adapter=b.ros)
    hw.driver = "pyagxarm"
    hw._handles = {"left": FailingLeftHandle(), "right": HealthyRightHandle()}
    b.arms_hw.stop_all = hw.stop_all
    try:
        report = b.engage_estop("arm_fail_test")
        assert report["ok"] is False
        assert report["stop_results"]["arms"]["ok"] is False
        assert "simulated left CAN stop failure" in report["stop_results"]["arms"]["message"]
        assert any("arms:" in err and "simulated left CAN stop failure" in err for err in report["errors"])
        # Healthy right arm must still be stopped even though left arm raised
        assert right_stopped == [True]
    finally:
        hw._handles.clear()
        b.close()

    # piper_sdk EmergencyStop failure also surfaces as (False, err)
    hw_legacy = PiperXHardwareAdapter(b.config, ros_adapter=b.ros)
    hw_legacy.driver = "piper_sdk"

    class FailingPiperSdkHandle:
        def EmergencyStop(self, code: int):
            raise RuntimeError(f"can tx timeout ({code})")

    hw_legacy._handles = {"right": FailingPiperSdkHandle()}
    ok_legacy, msg_legacy = hw_legacy.stop_all()
    assert ok_legacy is False and "can tx timeout" in msg_legacy


def test_control_loop_fault_latch_consistent_across_http_ws_and_backends() -> None:
    b, _ = _make_real_stack()

    def fault(_dt: float) -> None:
        raise RuntimeError("test control fault")

    b.step = fault  # type: ignore[method-assign]
    with TestClient(create_portal_app(b)) as client:
        # 1. HTTP release refused
        http_res = client.post("/api/estop/release").json()
        assert http_res["ok"] is False
        assert http_res["estop_active"] is True

        # 2. WebSocket release refused with enable_calls == 0
        with client.websocket_connect("/ws/control") as ws:
            ws.send_json({"request_id": "verify", "payload": {"cmd": "estop", "engage": False}})
            while True:
                ws_res = ws.receive_json()
                if ws_res.get("request_id") == "verify":
                    break
            health = client.get("/api/health").json()
            assert ws_res["ok"] is False
            assert health["estop_active"] is True
            assert health["ok"] is False
            assert b.arms_hw.enable_calls == 0

        # 3. Direct backend release & motion commands also refused
        assert b.release_estop() is False
        assert b.safety.estop_active is True
        assert b.arms_hw.enable_calls == 0
        rec_rel = b.handle_command(CommandEnvelope(payload=EStopCommand(engage=False)))
        assert rec_rel.ok is False
        assert b.arms_hw.enable_calls == 0
        rec_mv = b.handle_command(CommandEnvelope(payload=BaseMoveCommand(vx=0.1, vy=0.0, wz=0.0)))
        assert rec_mv.ok is False

    # MockRobotBackend parity
    cfg = load_robot_config("configs/robot.example.yaml")
    cfg["mock"] = {"use_mujoco_cameras": False}
    mb = MockRobotBackend(cfg)
    try:
        mb.latch_control_loop_fault("mock_fault")
        assert mb.control_loop_fault == "mock_fault"
        assert mb.safety.estop_active is True
        assert mb.release_estop() is False
        assert mb.handle_command(CommandEnvelope(payload=EStopCommand(engage=False))).ok is False
        assert mb.safety.estop_active is True
        assert mb.handle_command(CommandEnvelope(payload=BaseMoveCommand(vx=0.1, vy=0.0, wz=0.0))).ok is False
    finally:
        mb.close()


@pytest.mark.parametrize("backend_kind", ["real", "mock"])
def test_lock_free_arm_preset_planning_allows_concurrent_step_and_rejects_stale_state(backend_kind: str) -> None:
    def _make_backend():
        if backend_kind == "real":
            b, _ = _make_real_stack()
            b.start()
            return b
        cfg = load_robot_config("configs/robot.example.yaml")
        cfg["mock"] = {"use_mujoco_cameras": False}
        return MockRobotBackend(cfg)

    # 1. Planning runs off-lock so 20 Hz step() and get_telemetry() never stall
    b1 = _make_backend()
    entered = threading.Event()
    resume = threading.Event()
    orig_check = b1.collision.check_dual_trajectory

    def slow_check(*args, **kwargs):
        entered.set()
        assert resume.wait(3.0)
        return orig_check(*args, **kwargs)

    b1.collision.check_dual_trajectory = slow_check  # type: ignore[method-assign]
    try:
        with ThreadPoolExecutor(1) as pool:
            fut = pool.submit(
                b1.handle_command,
                CommandEnvelope(payload=ArmPresetCommand(arm="both", preset="ready")),
            )
            assert entered.wait(2.0)
            # Must succeed immediately without waiting for slow_check
            t0 = time.monotonic()
            b1.step(0.05)
            telem = b1.get_telemetry()
            elapsed = time.monotonic() - t0
            assert elapsed < 0.25, f"step/telemetry stalled while arm_preset planned: {elapsed:.3f}s"
            assert telem.action_state == "READY"
            resume.set()
            rec = fut.result(timeout=3.0)
        assert rec.ok is True
        assert len(b1._arm_trajectories["left"]) > 0 and len(b1._arm_trajectories["right"]) > 0
    finally:
        b1.close()

    # 2. E-Stop during off-lock planning invalidates and rejects cleanly
    b2 = _make_backend()
    entered2 = threading.Event()
    resume2 = threading.Event()
    orig_check2 = b2.collision.check_dual_trajectory

    def slow_check2(*args, **kwargs):
        entered2.set()
        assert resume2.wait(3.0)
        return orig_check2(*args, **kwargs)

    b2.collision.check_dual_trajectory = slow_check2  # type: ignore[method-assign]
    try:
        with ThreadPoolExecutor(1) as pool:
            fut2 = pool.submit(
                b2.handle_command,
                CommandEnvelope(payload=ArmPresetCommand(arm="both", preset="ready")),
            )
            assert entered2.wait(2.0)
            b2.engage_estop("plan_race")
            resume2.set()
            rec2 = fut2.result(timeout=3.0)
        assert rec2.ok is False
        assert rec2.details.get("plan_invalidated") is True
        assert b2._arm_trajectories["left"] == [] and b2._arm_trajectories["right"] == []
    finally:
        b2.close()

    # 3. Lift height shift (>= 15 mm) during off-lock planning rejects stale plan
    b3 = _make_backend()
    entered3 = threading.Event()
    resume3 = threading.Event()
    orig_check3 = b3.collision.check_dual_trajectory

    def slow_check3(*args, **kwargs):
        entered3.set()
        assert resume3.wait(3.0)
        return orig_check3(*args, **kwargs)

    b3.collision.check_dual_trajectory = slow_check3  # type: ignore[method-assign]
    try:
        with ThreadPoolExecutor(1) as pool:
            fut3 = pool.submit(
                b3.handle_command,
                CommandEnvelope(payload=ArmPresetCommand(arm="both", preset="ready")),
            )
            assert entered3.wait(2.0)
            with b3._lock:
                assert b3._lift.left is not None
                b3._lift.left.height_m += 0.05
            resume3.set()
            rec3 = fut3.result(timeout=3.0)
        assert rec3.ok is False
        assert rec3.details.get("plan_stale") is True
        assert rec3.details.get("lift_shifted") is True
        assert b3._arm_trajectories["left"] == [] and b3._arm_trajectories["right"] == []
    finally:
        b3.close()

    # 4. Joint shift (>= 0.08 rad) during off-lock planning rejects stale plan
    b4 = _make_backend()
    entered4 = threading.Event()
    resume4 = threading.Event()
    orig_check4 = b4.collision.check_dual_trajectory

    def slow_check4(*args, **kwargs):
        entered4.set()
        assert resume4.wait(3.0)
        return orig_check4(*args, **kwargs)

    b4.collision.check_dual_trajectory = slow_check4  # type: ignore[method-assign]
    try:
        with ThreadPoolExecutor(1) as pool:
            fut4 = pool.submit(
                b4.handle_command,
                CommandEnvelope(payload=ArmPresetCommand(arm="both", preset="ready")),
            )
            assert entered4.wait(2.0)
            with b4._lock:
                if backend_kind == "real":
                    b4._arm_q_cmd["left"] = b4._arm_q_cmd["left"] + 0.15
                else:
                    b4._arms["left"].joints_rad[0] += 0.15
            resume4.set()
            rec4 = fut4.result(timeout=3.0)
        assert rec4.ok is False
        assert rec4.details.get("plan_stale") is True
        assert rec4.details.get("joints_shifted") is True
        assert b4._arm_trajectories["left"] == [] and b4._arm_trajectories["right"] == []
    finally:
        b4.close()
