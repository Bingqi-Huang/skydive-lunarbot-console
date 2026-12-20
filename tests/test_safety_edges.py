"""Regression tests for multi-subsystem safety edge cases.

Covers:
1. 2D convex-cone LiDAR velocity projection respecting per-axis speed limits (SafetyGuard).
2. Stale depth frames strictly returning valid=False (RosCameraAdapter).
3. Auto-rezero manual cancel latch surviving serial disconnect/reconnect (AutoRezeroSupervisor).
4. ROS 2 Nav2 CancelGoal service result confirmation, timeout, and warning logging (RosNavAdapter).
"""

from __future__ import annotations

import logging
import sys
import threading
import time
import types
from types import SimpleNamespace
from typing import Any

import numpy as np
import pytest

from deploy.lift.lift_auto_rezero import AutoRezeroSupervisor, _format_human_status
from robot_portal.backends import RosCameraAdapter, RosNavAdapter
from robot_portal.backends.ros_nav_adapter import (
    NAV2_CANCEL_ERROR_GOAL_TERMINATED,
    NAV2_CANCEL_ERROR_NONE,
    NAV2_CANCEL_ERROR_REJECTED,
    NAV2_CANCEL_ERROR_UNKNOWN_GOAL_ID,
    _interpret_nav2_cancel_response,
)
from robot_portal.safety import SECTOR_VECTORS, SafetyGuard


# ---------------------------------------------------------------------------
# 1. LiDAR convex-cone projection + per-axis speed cap
# ---------------------------------------------------------------------------


def test_lidar_diagonal_projection_respects_axis_speed_caps() -> None:
    guard = SafetyGuard({})  # max_vx=0.50, max_vy=0.35
    # FL (sector 1, normal=(+0.707, +0.707)) blocked at 0.20 m
    sectors_fl = [2.0, 0.20, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0]
    res = guard.filter_base_velocity(0.50, -0.35, 0.0, sectors_fl)

    assert res.clamped is True
    assert "FL" in res.blocked_directions
    assert abs(res.vx) <= guard.max_vx
    assert abs(res.vy) <= guard.max_vy
    ux, uy = SECTOR_VECTORS[1]
    assert res.vx * ux + res.vy * uy <= 1e-6
    # Radial scaling of (0.425, -0.425) to |vy|=0.35 yields (0.35, -0.35)
    assert abs(res.vx - 0.35) < 1e-6
    assert abs(res.vy - (-0.35)) < 1e-6

    # Asymmetric config where max_vx < max_vy: projection exceeds max_vx and scales radially
    guard_narrow_x = SafetyGuard({"base": {"max_vx_mps": 0.20, "max_vy_mps": 0.50}})
    res_x = guard_narrow_x.filter_base_velocity(-0.20, 0.50, 0.0, sectors_fl)
    assert res_x.clamped is True
    assert abs(res_x.vx) <= guard_narrow_x.max_vx
    assert abs(res_x.vy) <= guard_narrow_x.max_vy
    assert res_x.vx * ux + res_x.vy * uy <= 1e-6
    assert abs(res_x.vx - (-0.20)) < 1e-6
    assert abs(res_x.vy - 0.20) < 1e-6

    # Zero-limit axis edge case: max_vx=0 must never leak nonzero vx after diagonal projection
    guard_zero_x = SafetyGuard({"base": {"max_vx_mps": 0.0, "max_vy_mps": 0.35}})
    res_zero = guard_zero_x.filter_base_velocity(0.0, 0.35, 0.0, sectors_fl)
    assert res_zero.vx == 0.0 and res_zero.vy == 0.0
    assert res_zero.clamped is True


def test_lidar_exhaustive_all_256_sector_combinations_satisfy_cone_and_box() -> None:
    guards = [
        SafetyGuard({}),  # max_vx=0.50, max_vy=0.35
        SafetyGuard({"base": {"max_vx_mps": 0.20, "max_vy_mps": 0.45}}),
    ]
    test_velocities = [
        (0.50, -0.35),
        (0.50, 0.35),
        (-0.50, 0.35),
        (-0.50, -0.35),
        (1.20, -0.90),
        (0.50, 0.0),
        (0.0, 0.35),
        (-0.30, 0.45),
        (0.20005, -0.20),
        (-0.0000999, 0.0001001),
    ]

    for guard in guards:
        for mask in range(256):
            sectors = [0.20 if (mask & (1 << i)) else 2.0 for i in range(8)]
            blocked_indices = [i for i in range(8) if mask & (1 << i)]
            for vx, vy in test_velocities:
                res = guard.filter_base_velocity(vx, vy, 0.25, sectors)
                assert abs(res.vx) <= guard.max_vx, (mask, vx, vy, res)
                assert abs(res.vy) <= guard.max_vy, (mask, vx, vy, res)
                assert abs(res.wz) <= guard.max_wz, (mask, vx, vy, res)
                for idx in blocked_indices:
                    ux, uy = SECTOR_VECTORS[idx]
                    dot = res.vx * ux + res.vy * uy
                    assert dot <= 1e-6, f"mask={mask:#010b} idx={idx} dot={dot} res={res}"


# ---------------------------------------------------------------------------
# 2. Stale depth frames must return valid=False
# ---------------------------------------------------------------------------


def test_camera_adapter_stale_depth_returns_invalid_and_recovers_on_fresh_frame() -> None:
    cam = RosCameraAdapter({"ros": {"camera_stale_timeout_s": 0.02}})

    # Never ingested -> not live, invalid depth
    assert cam.has_live_frame("scene", depth=True) is False
    assert cam.query_depth("scene", 0.5, 0.5).valid is False

    # Ingest depth on both calibrated (scene) and FOV-fallback (left_wrist) cameras
    cam.ingest_camera_info("scene", fx=600.0, fy=600.0, cx=8.0, cy=8.0)
    cam.ingest_depth("scene", np.full((16, 16), 1.25, dtype=np.float32))
    cam.ingest_depth("left_wrist", np.full((16, 16), 0.75, dtype=np.float32))

    assert cam.has_live_frame("scene", depth=True) is True
    assert cam.has_live_frame("left_wrist", depth=True) is True
    q_fresh_scene = cam.query_depth("scene", 0.5, 0.5)
    q_fresh_wrist = cam.query_depth("left_wrist", 0.5, 0.5)
    assert q_fresh_scene.valid is True and abs((q_fresh_scene.depth_m or 0.0) - 1.25) < 1e-2
    assert q_fresh_wrist.valid is True and abs((q_fresh_wrist.depth_m or 0.0) - 0.75) < 1e-2

    # Wait until depth expires, while refreshing RGB only
    time.sleep(0.035)
    cam.ingest_rgb("scene", np.full((16, 16, 3), 120, dtype=np.uint8))
    assert cam.has_live_frame("scene", depth=False) is True
    assert cam.has_live_frame("scene", depth=True) is False
    assert cam.has_live_frame("left_wrist", depth=True) is False

    # Stale depth MUST return valid=False on both calibrated and FOV-fallback paths
    q_stale_scene = cam.query_depth("scene", 0.5, 0.5)
    q_stale_wrist = cam.query_depth("left_wrist", 0.5, 0.5)
    assert q_stale_scene.valid is False, q_stale_scene
    assert q_stale_wrist.valid is False, q_stale_wrist

    # JPEG preview stays clean and valid even when depth is stale
    depth_jpg = cam.get_camera_jpeg("scene", depth=True)
    assert depth_jpg[:2] == b"\xff\xd8"

    # Fresh depth restores valid=True immediately
    cam.ingest_depth("scene", np.full((16, 16), 0.85, dtype=np.float32))
    assert cam.has_live_frame("scene", depth=True) is True
    q_recovered = cam.query_depth("scene", 0.5, 0.5)
    assert q_recovered.valid is True and abs((q_recovered.depth_m or 0.0) - 0.85) < 1e-2


# ---------------------------------------------------------------------------
# 3. Auto-rezero manual cancel latch surviving disconnect/reconnect
# ---------------------------------------------------------------------------


def test_auto_rezero_manual_cancel_latch_survives_serial_disconnect_reconnect() -> None:
    sup = AutoRezeroSupervisor(online_settle_s=1.0, retry_cooldown_s=15.0)

    # Boot both sides uninitialized
    sup.on_online("left", True, now=1.0)
    sup.on_online("right", True, now=1.0)
    sup.on_motor_state("left", {"init_state": False, "run_state": False}, now=2.0)
    sup.on_motor_state("right", {"init_state": False, "run_state": False}, now=2.0)
    assert sup.poll(now=3.0) == ["left", "right"]

    # Operator cancels left via homing_result; right completes normally
    sup.on_homing_result("left", "rezero cancelled: stop", now=4.0)
    sup.on_homing_result("right", "rezero completed", now=6.0)
    sup.on_motor_state("right", {"init_state": True, "run_state": False}, now=6.1)
    assert sup.axes["left"].manual_stop_latched is True
    assert sup.poll(now=20.0) == []

    # Transient USB-serial disconnect & reconnect on left must NOT clear manual_stop_latched
    sup.on_online("left", False, now=21.0)
    assert sup.axes["left"].manual_stop_latched is True
    sup.on_online("left", True, now=22.0)
    sup.on_motor_state("left", {"init_state": False, "run_state": False, "stop_flag": False}, now=23.0)
    assert sup.axes["left"].manual_stop_latched is True
    assert sup.poll(now=24.0) == []
    assert sup.poll(now=100.0) == []
    assert "STOP_LATCHED" in _format_human_status(sup.snapshot())

    # Meanwhile, right (never manually stopped) still auto-rezeros after its own disconnect/reconnect
    sup.on_online("right", False, now=101.0)
    sup.on_online("right", True, now=102.0)
    sup.on_motor_state("right", {"init_state": False, "run_state": False}, now=102.5)
    assert sup.poll(now=103.5) == ["right"]

    # Explicit operator clear on left allows auto-rezero to resume
    sup.clear_manual_stop("left")
    assert sup.axes["left"].manual_stop_latched is False
    assert sup.poll(now=104.0) == ["left"]


def test_auto_rezero_stop_flag_latch_survives_reconnect_and_clears_on_init_or_completion() -> None:
    sup = AutoRezeroSupervisor(online_settle_s=0.5)
    sup.on_online("left", True, now=1.0)
    sup.on_motor_state("left", {"init_state": False, "run_state": False, "stop_flag": True}, now=1.2)
    assert sup.axes["left"].manual_stop_latched is True
    assert sup.poll(now=2.0) == []

    # Disconnect + reconnect with stop_flag=False still stays latched
    sup.on_online("left", False, now=3.0)
    sup.on_online("left", True, now=4.0)
    sup.on_motor_state("left", {"init_state": False, "run_state": False, "stop_flag": False}, now=4.1)
    assert sup.poll(now=6.0) == []

    # Manual rezero completing (init_state=True) clears the latch cleanly
    sup.on_motor_state("left", {"init_state": True, "run_state": False, "stop_flag": False}, now=7.0)
    assert sup.axes["left"].manual_stop_latched is False

    # Also verify "rezero completed" message clears latch
    sup.on_homing_result("left", "rezero cancelled: operator", now=8.0)
    assert sup.axes["left"].manual_stop_latched is True
    sup.on_homing_result("left", "rezero completed", now=9.0)
    assert sup.axes["left"].manual_stop_latched is False


# ---------------------------------------------------------------------------
# 4. ROS 2 Nav2 CancelGoal service result confirmation
# ---------------------------------------------------------------------------


def test_interpret_nav2_cancel_response_all_codes_and_errors() -> None:
    ok0, msg0 = _interpret_nav2_cancel_response(
        SimpleNamespace(return_code=NAV2_CANCEL_ERROR_NONE, goals_canceling=[object()])
    )
    assert ok0 is True and "goals_canceling=1" in msg0

    ok3, msg3 = _interpret_nav2_cancel_response(
        SimpleNamespace(return_code=NAV2_CANCEL_ERROR_GOAL_TERMINATED, goals_canceling=[])
    )
    assert ok3 is True and "terminated" in msg3.lower()

    ok1, msg1 = _interpret_nav2_cancel_response(SimpleNamespace(return_code=NAV2_CANCEL_ERROR_REJECTED))
    assert ok1 is False and "REJECTED" in msg1

    ok2, msg2 = _interpret_nav2_cancel_response(SimpleNamespace(return_code=NAV2_CANCEL_ERROR_UNKNOWN_GOAL_ID))
    assert ok2 is False and "UNKNOWN_GOAL_ID" in msg2

    ok_bad, msg_bad = _interpret_nav2_cancel_response(SimpleNamespace(return_code=99))
    assert ok_bad is False and "99" in msg_bad

    ok_none, _ = _interpret_nav2_cancel_response(None)
    assert ok_none is False

    ok_missing, _ = _interpret_nav2_cancel_response(SimpleNamespace())
    assert ok_missing is False

    ok_err, msg_err = _interpret_nav2_cancel_response(None, RuntimeError("dds disconnected"))
    assert ok_err is False and "dds disconnected" in msg_err


class _FakeAsyncFuture:
    """Minimal rclpy-compatible Future for deterministic multi-threaded tests."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._done = False
        self._result: Any = None
        self._exc: BaseException | None = None
        self._callbacks: list[Any] = []

    def done(self) -> bool:
        with self._lock:
            return self._done

    def add_done_callback(self, cb: Any) -> None:
        run_now = False
        with self._lock:
            if self._done:
                run_now = True
            else:
                self._callbacks.append(cb)
        if run_now:
            cb(self)

    def set_result(self, res: Any) -> None:
        with self._lock:
            self._result = res
            self._done = True
            cbs = list(self._callbacks)
            self._callbacks.clear()
        for cb in cbs:
            cb(self)

    def set_exception(self, exc: BaseException) -> None:
        with self._lock:
            self._exc = exc
            self._done = True
            cbs = list(self._callbacks)
            self._callbacks.clear()
        for cb in cbs:
            cb(self)

    def exception(self) -> BaseException | None:
        return self._exc

    def result(self) -> Any:
        if self._exc is not None:
            raise self._exc
        return self._result


def test_nav2_cancel_client_confirmation_rejection_timeout_and_ordering(
    caplog: pytest.LogCaptureFixture,
) -> None:
    adapter = RosNavAdapter({"ros": {"nav_cancel_timeout_s": 0.08}})
    assert adapter.get_last_nav_cancel_status() == (True, "")

    class FakeClient:
        def __init__(self, ready: bool = True, handler: Any = None) -> None:
            self.ready = ready
            self.handler = handler

        def service_is_ready(self) -> bool:
            return self.ready

        def call_async(self, req: Any) -> _FakeAsyncFuture:
            return self.handler(req)

    # 1. Async completion on another thread -> ERROR_NONE (0)
    def _complete_ok(_req: Any) -> _FakeAsyncFuture:
        fut = _FakeAsyncFuture()
        threading.Timer(
            0.01,
            lambda: fut.set_result(SimpleNamespace(return_code=NAV2_CANCEL_ERROR_NONE, goals_canceling=[1])),
        ).start()
        return fut

    ok, msg = adapter._call_nav2_cancel_client(FakeClient(handler=_complete_ok), object())
    assert ok is True and "accepted" in msg
    assert adapter.get_last_nav_cancel_status() == (True, msg)

    # 2. Async completion -> ERROR_GOAL_TERMINATED (3)
    def _complete_term(_req: Any) -> _FakeAsyncFuture:
        fut = _FakeAsyncFuture()
        fut.set_result(SimpleNamespace(return_code=NAV2_CANCEL_ERROR_GOAL_TERMINATED, goals_canceling=[]))
        return fut

    ok, _ = adapter._call_nav2_cancel_client(FakeClient(handler=_complete_term), object())
    assert ok is True and adapter.get_last_nav_cancel_status()[0] is True

    # 3. Rejected -> ERROR_REJECTED (1) logs WARNING and records ok=False
    def _complete_rejected(_req: Any) -> _FakeAsyncFuture:
        fut = _FakeAsyncFuture()
        threading.Timer(
            0.01,
            lambda: fut.set_result(SimpleNamespace(return_code=NAV2_CANCEL_ERROR_REJECTED, goals_canceling=[])),
        ).start()
        return fut

    with caplog.at_level(logging.WARNING, logger="robot_portal.ros_adapter"):
        caplog.clear()
        ok, msg = adapter._call_nav2_cancel_client(FakeClient(handler=_complete_rejected), object())
        assert ok is False and "REJECTED" in msg
        assert adapter.get_last_nav_cancel_status() == (False, msg)
        assert any("REJECTED" in rec.message for rec in caplog.records)

    # 4. Future exception -> logs WARNING and records ok=False
    def _complete_exc(_req: Any) -> _FakeAsyncFuture:
        fut = _FakeAsyncFuture()
        fut.set_exception(RuntimeError("service transport lost"))
        return fut

    with caplog.at_level(logging.WARNING, logger="robot_portal.ros_adapter"):
        caplog.clear()
        ok, msg = adapter._call_nav2_cancel_client(FakeClient(handler=_complete_exc), object())
        assert ok is False and "service transport lost" in msg
        assert adapter.get_last_nav_cancel_status()[0] is False
        assert caplog.records

    # 5. Timeout -> logs WARNING, records ok=False, and late arrival after a newer cancel does NOT clobber newer ok
    slow_fut = _FakeAsyncFuture()
    with caplog.at_level(logging.WARNING, logger="robot_portal.ros_adapter"):
        caplog.clear()
        ok, msg = adapter._call_nav2_cancel_client(
            FakeClient(handler=lambda _r: slow_fut),
            object(),
            timeout_s=0.04,
        )
        assert ok is False and "timeout" in msg.lower()
        assert adapter.get_last_nav_cancel_status()[0] is False
        assert any("timed out" in rec.message for rec in caplog.records)

    # Newer cancel succeeds, then stale slow_fut finally resolves with ERROR_REJECTED -> must NOT overwrite
    ok_new, _ = adapter._call_nav2_cancel_client(FakeClient(handler=_complete_term), object())
    assert ok_new is True
    slow_fut.set_result(SimpleNamespace(return_code=NAV2_CANCEL_ERROR_REJECTED, goals_canceling=[]))
    assert adapter.get_last_nav_cancel_status()[0] is True

    # 6. Service not ready -> logs WARNING and records ok=False
    with caplog.at_level(logging.WARNING, logger="robot_portal.ros_adapter"):
        caplog.clear()
        ok, msg = adapter._call_nav2_cancel_client(
            FakeClient(ready=False),
            object(),
            service_name="/navigate_to_pose/_action/cancel_goal",
        )
        assert ok is False and "not ready" in msg.lower()
        assert adapter.get_last_nav_cancel_status()[0] is False
        assert caplog.records


def test_ros2_connect_cancel_nav_end_to_end_with_fake_rclpy(
    monkeypatch: pytest.MonkeyPatch,
    caplog: pytest.LogCaptureFixture,
) -> None:
    """Exercise RosNavAdapter._connect_ros2() + cancel_nav() without requiring rclpy."""
    state: dict[str, Any] = {
        "cmd_vels": [],
        "cancel_mode": "ok",  # "ok" | "rejected" | "timeout"
        "cancel_calls": 0,
    }

    fake_rclpy = types.ModuleType("rclpy")
    fake_rclpy.ok = lambda: True
    fake_rclpy.init = lambda args=None: None

    class FakeTwist:
        def __init__(self) -> None:
            self.linear = SimpleNamespace(x=0.0, y=0.0, z=0.0)
            self.angular = SimpleNamespace(x=0.0, y=0.0, z=0.0)

    class FakePub:
        def __init__(self, topic: str) -> None:
            self.topic = topic

        def publish(self, msg: Any) -> None:
            if self.topic == "/cmd_vel":
                state["cmd_vels"].append((msg.linear.x, msg.linear.y, msg.angular.z))

    class FakeCancelClient:
        def service_is_ready(self) -> bool:
            return True

        def call_async(self, _req: Any) -> _FakeAsyncFuture:
            state["cancel_calls"] += 1
            fut = _FakeAsyncFuture()
            mode = state["cancel_mode"]
            if mode == "ok":
                threading.Timer(
                    0.01,
                    lambda: fut.set_result(
                        SimpleNamespace(return_code=NAV2_CANCEL_ERROR_NONE, goals_canceling=[object()])
                    ),
                ).start()
            elif mode == "rejected":
                threading.Timer(
                    0.01,
                    lambda: fut.set_result(
                        SimpleNamespace(return_code=NAV2_CANCEL_ERROR_REJECTED, goals_canceling=[])
                    ),
                ).start()
            # mode == "timeout": never completes
            return fut

    class FakeNode:
        def __init__(self, name: str) -> None:
            self.name = name

        def create_publisher(self, _msg_type: Any, topic: str, _qos: Any) -> FakePub:
            return FakePub(topic)

        def create_client(self, _srv_type: Any, _name: str) -> FakeCancelClient:
            return FakeCancelClient()

        def create_subscription(self, *_args: Any, **_kwargs: Any) -> None:
            pass

        def create_timer(self, *_args: Any, **_kwargs: Any) -> None:
            pass

        def get_clock(self) -> Any:
            return SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: SimpleNamespace()))

        def destroy_node(self) -> None:
            pass

    class FakeExecutor:
        def add_node(self, _node: Any) -> None:
            pass

        def remove_node(self, _node: Any) -> None:
            pass

        def spin_once(self, timeout_sec: float = 0.05) -> None:
            time.sleep(0.01)

    fake_exec_mod = types.ModuleType("rclpy.executors")
    fake_exec_mod.SingleThreadedExecutor = FakeExecutor
    fake_node_mod = types.ModuleType("rclpy.node")
    fake_node_mod.Node = FakeNode
    fake_qos_mod = types.ModuleType("rclpy.qos")
    fake_qos_mod.QoSDurabilityPolicy = SimpleNamespace(TRANSIENT_LOCAL=1)
    fake_qos_mod.QoSHistoryPolicy = SimpleNamespace(KEEP_LAST=1)
    fake_qos_mod.QoSReliabilityPolicy = SimpleNamespace(BEST_EFFORT=1, RELIABLE=2)
    fake_qos_mod.QoSProfile = lambda **kw: kw

    fake_actionlib = types.ModuleType("actionlib_msgs")
    fake_actionlib_msg = types.ModuleType("actionlib_msgs.msg")
    fake_actionlib_msg.GoalID = type("GoalID", (), {})

    fake_action_msgs = types.ModuleType("action_msgs")
    fake_action_msgs_srv = types.ModuleType("action_msgs.srv")

    class FakeCancelGoal:
        class Request:
            pass

    fake_action_msgs_srv.CancelGoal = FakeCancelGoal

    fake_geom = types.ModuleType("geometry_msgs")
    fake_geom_msg = types.ModuleType("geometry_msgs.msg")
    fake_geom_msg.PoseStamped = type("PoseStamped", (), {})
    fake_geom_msg.Twist = FakeTwist

    fake_nav = types.ModuleType("nav_msgs")
    fake_nav_msg = types.ModuleType("nav_msgs.msg")
    fake_nav_msg.OccupancyGrid = type("OccupancyGrid", (), {})
    fake_nav_msg.Odometry = type("Odometry", (), {})
    fake_nav_msg.Path = type("Path", (), {})

    fake_sensor = types.ModuleType("sensor_msgs")
    fake_sensor_msg = types.ModuleType("sensor_msgs.msg")
    for cls_name in ("BatteryState", "Image", "JointState", "LaserScan", "PointCloud2"):
        setattr(fake_sensor_msg, cls_name, type(cls_name, (), {}))

    fake_std = types.ModuleType("std_msgs")
    fake_std_msg = types.ModuleType("std_msgs.msg")
    fake_std_msg.Float64 = type("Float64", (), {})

    for name, mod in (
        ("rclpy", fake_rclpy),
        ("rclpy.executors", fake_exec_mod),
        ("rclpy.node", fake_node_mod),
        ("rclpy.qos", fake_qos_mod),
        ("actionlib_msgs", fake_actionlib),
        ("actionlib_msgs.msg", fake_actionlib_msg),
        ("action_msgs", fake_action_msgs),
        ("action_msgs.srv", fake_action_msgs_srv),
        ("geometry_msgs", fake_geom),
        ("geometry_msgs.msg", fake_geom_msg),
        ("nav_msgs", fake_nav),
        ("nav_msgs.msg", fake_nav_msg),
        ("sensor_msgs", fake_sensor),
        ("sensor_msgs.msg", fake_sensor_msg),
        ("std_msgs", fake_std),
        ("std_msgs.msg", fake_std_msg),
    ):
        monkeypatch.setitem(sys.modules, name, mod)
    monkeypatch.delitem(sys.modules, "tf2_ros", raising=False)

    adapter = RosNavAdapter({"backend": {"ros_distro": "humble"}, "ros": {"nav_cancel_timeout_s": 0.06}})
    adapter.connect()
    try:
        # Accepted cancel
        state["cancel_mode"] = "ok"
        adapter.cancel_nav()
        ok, msg = adapter.get_last_nav_cancel_status()
        assert ok is True and "accepted" in msg
        assert state["cmd_vels"][-1] == (0.0, 0.0, 0.0)

        # Rejected cancel logs WARNING, sets ok=False, still publishes zero cmd_vel
        state["cancel_mode"] = "rejected"
        with caplog.at_level(logging.WARNING, logger="robot_portal.ros_adapter"):
            caplog.clear()
            adapter.cancel_nav()
            ok_rej, msg_rej = adapter.get_last_nav_cancel_status()
            assert ok_rej is False and "REJECTED" in msg_rej
            assert caplog.records
            assert state["cmd_vels"][-1] == (0.0, 0.0, 0.0)

        # Timeout logs WARNING, sets ok=False, still publishes zero cmd_vel
        state["cancel_mode"] = "timeout"
        with caplog.at_level(logging.WARNING, logger="robot_portal.ros_adapter"):
            caplog.clear()
            adapter.cancel_nav()
            ok_to, msg_to = adapter.get_last_nav_cancel_status()
            assert ok_to is False and "timeout" in msg_to.lower()
            assert caplog.records
            assert state["cmd_vels"][-1] == (0.0, 0.0, 0.0)
        assert state["cancel_calls"] == 3
    finally:
        adapter.close()
