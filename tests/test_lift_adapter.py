"""Comprehensive tests for Ids850ProLiftAdapter, AutoRezeroSupervisor, and Real/Mock backend parity."""

from __future__ import annotations

import importlib.util
import sys
import threading
import time
import types
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import pytest
from fastapi.testclient import TestClient

from mac_console.main import create_console_app
from robot_portal.backends import (
    Ids850ProLiftAdapter,
    MockRobotBackend,
    PiperXHardwareAdapter,
    RealRobotBackend,
    RosNavAdapter,
)
from robot_portal.backends.lift_adapter import extract_lift_faults, format_move_state_code
from robot_portal.config import load_robot_config
from robot_portal.main import create_portal_app
from shared.protocol import CommandEnvelope, EStopCommand, LiftCommand


def _load_auto_rezero_module():
    script_path = Path(__file__).resolve().parent.parent / "deploy" / "lift" / "lift_auto_rezero.py"
    spec = importlib.util.spec_from_file_location("lift_auto_rezero", script_path)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    sys.modules["lift_auto_rezero"] = mod
    spec.loader.exec_module(mod)
    return mod


class FakeLiftTransport:
    """In-memory IDS850PRO RPC transport recording every move/rezero/stop request."""

    def __init__(self, adapter: Ids850ProLiftAdapter | None = None) -> None:
        self.adapter = adapter
        self.connected = False
        self.closed = False
        self.move_calls: list[tuple[tuple[str, ...], int, int]] = []
        self.rezero_calls: list[tuple[str, ...]] = []
        self.stop_calls: list[tuple[str, ...]] = []

        self.next_move_codes: dict[str, tuple[int | None, str]] = {"left": (1, ""), "right": (1, "")}
        self.next_rezero_results: dict[str, tuple[bool, str]] = {
            "left": (True, "rezero started"),
            "right": (True, "rezero started"),
        }
        self.next_stop_results: dict[str, tuple[bool, str]] = {
            "left": (True, "stopped"),
            "right": (True, "stopped"),
        }
        self.auto_apply_feedback: bool = True
        self.on_move_hook: Any = None

    def connect(self) -> None:
        self.connected = True
        self.closed = False

    def close(self) -> None:
        self.closed = True
        self.connected = False

    def move_to(self, sides: tuple[str, ...], val_mm: int, mode: int) -> dict[str, tuple[int | None, str]]:
        self.move_calls.append((sides, val_mm, mode))
        if self.on_move_hook is not None:
            self.on_move_hook(sides, val_mm, mode)
        res: dict[str, tuple[int | None, str]] = {}
        for s in sides:
            code, err = self.next_move_codes.get(s, (1, ""))
            res[s] = (code, err)
            if code == 1 and self.auto_apply_feedback and self.adapter is not None:
                self.adapter.ingest_motor_state(
                    s,
                    {
                        "init_state": True,
                        "back_height": val_mm,
                        "target_height": val_mm,
                        "run_state": False,
                        "reach_target_pos": True,
                    },
                )
        return res

    def rezero(self, sides: tuple[str, ...]) -> dict[str, tuple[bool, str]]:
        self.rezero_calls.append(sides)
        res: dict[str, tuple[bool, str]] = {}
        for s in sides:
            ok, msg = self.next_rezero_results.get(s, (True, "ok"))
            res[s] = (ok, msg)
            if ok and self.auto_apply_feedback and self.adapter is not None:
                self.adapter.ingest_homing_result(s, "rezero completed")
                self.adapter.ingest_motor_state(
                    s,
                    {
                        "init_state": True,
                        "back_height": 0,
                        "target_height": 0,
                        "run_state": False,
                        "reach_target_pos": True,
                    },
                )
        return res

    def stop(self, sides: tuple[str, ...]) -> dict[str, tuple[bool, str]]:
        self.stop_calls.append(sides)
        res: dict[str, tuple[bool, str]] = {}
        for s in sides:
            ok, msg = self.next_stop_results.get(s, (True, "stopped"))
            res[s] = (ok, msg)
        return res


class MinimalFakeRos(RosNavAdapter):
    def __init__(self, cfg: dict[str, Any]) -> None:
        super().__init__(cfg)
        self.lift_targets: list[float] = []
        self._pub_cmd_vel = lambda vx, vy, wz: None
        self._pub_nav_goal = lambda x, y, yaw: None
        self._pub_nav_cancel = lambda: None
        self._pub_lift = lambda h: self.lift_targets.append(h)

    def connect(self) -> None:
        self._connected = True

    def close(self) -> None:
        self._connected = False


class MinimalFakeArms(PiperXHardwareAdapter):
    def __init__(self, cfg: dict[str, Any], ros_adapter: RosNavAdapter | None = None) -> None:
        super().__init__(cfg, ros_adapter=ros_adapter)
        self.stop_calls = 0

    def connect(self) -> None:
        self._enabled = {"left": True, "right": True}
        self._connected = True

    def close(self) -> None:
        self._connected = False

    def stop_all(self) -> None:
        self.stop_calls += 1
        self._enabled = {"left": False, "right": False}

    def enable_all(self) -> None:
        self._enabled = {"left": True, "right": True}


def _make_ids_cfg() -> dict[str, Any]:
    cfg = load_robot_config()
    cfg["backend"]["mode"] = "real"
    cfg["lift"]["driver"] = "ids850pro_ros2"
    cfg["lift"]["min_height_m"] = 0.0
    cfg["lift"]["max_height_m"] = 0.69
    cfg["arms"]["driver"] = "noop"
    return cfg


# ---------------------------------------------------------------------------
# 1. Ids850ProLiftAdapter feedback parsing, move/rezero/stop & return codes
# ---------------------------------------------------------------------------


def test_ids850pro_feedback_parsing_faults_and_warnings() -> None:
    cfg = _make_ids_cfg()
    transport = FakeLiftTransport()
    adapter = Ids850ProLiftAdapter(cfg, transport=transport)
    transport.adapter = adapter
    adapter.connect()
    assert adapter.is_connected() is True

    # Before any ROS messages arrive: offline & uninitialized
    s0 = adapter.get_lift_state()
    assert s0.online is False
    assert s0.initialized is False
    assert s0.warning == "双升降柱离线"
    assert s0.min_m == 0.0 and s0.max_m == 0.69

    # Left comes online uninitialized, right still offline
    adapter.ingest_online("left", True)
    adapter.ingest_motor_state(
        "left",
        SimpleNamespace(
            init_state=False,
            back_height=120,
            target_height=120,
            run_state=False,
            reach_target_pos=True,
            overflow_i=False,
            overflow_v=False,
            encode_err=False,
            pos_bias_over=False,
            under_vol=False,
            over_load=False,
            fps_error=False,
        ),
    )
    s1 = adapter.get_lift_state()
    assert s1.online is False
    assert s1.left is not None and s1.left.online is True and s1.left.height_m == 0.12
    assert s1.warning is not None and "右升降柱离线" in s1.warning and "左升降柱未回零" in s1.warning

    # Both online, left running rezero
    adapter.ingest_online("right", True)
    adapter.ingest_homing_result("left", "rezero running")
    s_homing = adapter.get_lift_state()
    assert s_homing.moving is True
    assert s_homing.warning is not None and "正在回零" in s_homing.warning

    # Both initialized with asymmetric heights (250 mm & 350 mm -> avg 0.30 m)
    adapter.ingest_motor_state(
        "left",
        {"init_state": True, "back_height": 250, "target_height": 250, "run_state": False, "reach_target_pos": True},
    )
    adapter.ingest_motor_state(
        "right",
        {"init_state": True, "back_height": 350, "target_height": 350, "run_state": False, "reach_target_pos": True},
    )
    s_ready = adapter.get_lift_state()
    assert s_ready.online is True
    assert s_ready.initialized is True
    assert s_ready.moving is False
    assert abs(s_ready.height_m - 0.30) < 1e-6
    assert s_ready.left is not None and abs(s_ready.left.height_m - 0.25) < 1e-6
    assert s_ready.right is not None and abs(s_ready.right.height_m - 0.35) < 1e-6
    assert s_ready.warning is None

    # Fault bit aggregation across multiple fields
    has_fault, ftxt = extract_lift_faults(
        {
            "overflow_i": True,
            "overflow_v": False,
            "encode_err": True,
            "pos_bias_over": False,
            "under_vol": True,
            "over_load": True,
            "fps_error": True,
        }
    )
    assert has_fault is True
    for expected in ("过流", "编码器故障", "欠压", "过载", "通信帧率异常"):
        assert expected in ftxt

    adapter.ingest_motor_state(
        "right",
        {
            "init_state": True,
            "back_height": 350,
            "target_height": 350,
            "run_state": False,
            "reach_target_pos": False,
            "over_load": True,
            "pos_bias_over": True,
        },
    )
    s_fault = adapter.get_lift_state()
    assert s_fault.right is not None and s_fault.right.fault is True
    assert "过载" in s_fault.right.fault_text and "位置超差" in s_fault.right.fault_text
    assert s_fault.warning is not None and "右升降柱故障" in s_fault.warning

    adapter.close()
    assert transport.closed is True


def test_ids850pro_move_clamping_return_codes_sides_rezero_and_stop() -> None:
    cfg = _make_ids_cfg()
    transport = FakeLiftTransport()
    adapter = Ids850ProLiftAdapter(cfg, transport=transport)
    transport.adapter = adapter
    adapter.connect()
    adapter.ingest_online("left", True)
    adapter.ingest_online("right", True)

    # Normal move_to both -> converts m to int mm with mode=0
    ok, msg, clamped = adapter.move_to(0.325, side="both")
    assert ok is True and clamped is False and "32.5 cm" in msg
    assert transport.move_calls[-1] == (("left", "right"), 325, 0)

    # Upper clamp > 0.69 m -> 690 mm
    ok_hi, msg_hi, clamped_hi = adapter.move_to(0.95, side="left")
    assert ok_hi is True and clamped_hi is True and "69.0 cm" in msg_hi and "限幅" in msg_hi
    assert transport.move_calls[-1] == (("left",), 690, 0)

    # Lower clamp < 0.00 m -> 0 mm
    ok_lo, msg_lo, clamped_lo = adapter.move_to(-0.10, side="right")
    assert ok_lo is True and clamped_lo is True and "0.0 cm" in msg_lo
    assert transport.move_calls[-1] == (("right",), 0, 0)

    # Return code mapping for all documented codes: 1, -1, -2, -3, -4, -9, None
    expected_keywords = {
        -1: "模式无效",
        -2: "超出行程",
        -3: "未回零",
        -4: "正忙",
        -9: "串口通信",
        None: "超时",
    }
    assert format_move_state_code(1)[0] is True
    for code, kw in expected_keywords.items():
        ok_code, text = format_move_state_code(code)
        assert ok_code is False and kw in text
        transport.next_move_codes = {"left": (code, ""), "right": (code, "")}
        ok_mv, mv_msg, _ = adapter.move_to(0.25, side="both")
        assert ok_mv is False and kw in mv_msg

    # Partial failure: left accepted (1), right uninitialized (-3)
    transport.next_move_codes = {"left": (1, ""), "right": (-3, "")}
    ok_part, part_msg, _ = adapter.move_to(0.25, side="both")
    assert ok_part is False and "右升降柱" in part_msg and "未回零" in part_msg

    # Rezero left / both & failure handling
    ok_rz, rz_msg = adapter.rezero(side="left")
    assert ok_rz is True and "左升降柱回零" in rz_msg
    assert transport.rezero_calls[-1] == ("left",)

    transport.next_rezero_results = {"left": (True, "ok"), "right": (False, "serial offline")}
    ok_rz_fail, rz_fail_msg = adapter.rezero(side="both")
    assert ok_rz_fail is False and "右升降柱回零失败" in rz_fail_msg and "serial offline" in rz_fail_msg

    # Stop all & single side
    ok_st, st_msg = adapter.stop_all(side="both")
    assert ok_st is True and "双升降柱" in st_msg
    assert transport.stop_calls[-1] == ("left", "right")

    ok_st_r, _ = adapter.stop_all(side="right")
    assert ok_st_r is True and transport.stop_calls[-1] == ("right",)

    adapter.close()


def test_lift_adapter_ros_topic_noop_and_env_override(monkeypatch) -> None:
    # LUNARBOT_LIFT_DRIVER env override
    monkeypatch.setenv("LUNARBOT_LIFT_DRIVER", "noop")
    cfg = load_robot_config()
    assert cfg["lift"]["driver"] == "noop"

    noop = Ids850ProLiftAdapter(cfg)
    noop.connect()
    ok, _, clamped = noop.move_to(0.42, side="left")
    assert ok is True and clamped is False
    st = noop.get_lift_state()
    assert st.left is not None and abs(st.left.height_m - 0.42) < 1e-6
    assert st.right is not None and abs(st.right.height_m - 0.30) < 1e-6
    ok_rz, _ = noop.rezero(side="left")
    assert ok_rz is True and noop.get_lift_state().left.height_m == 0.0  # type: ignore[union-attr]
    noop.close()

    # ros_topic compatibility
    cfg["lift"]["driver"] = "ros_topic"
    ros = MinimalFakeRos(cfg)
    ros.connect()
    ros_lift = Ids850ProLiftAdapter(cfg, ros_adapter=ros)
    ros_lift.connect()
    ok_rt, _, _ = ros_lift.move_to(0.50, side="both")
    assert ok_rt is True and ros.lift_targets[-1] == 0.50
    ros.ingest_lift_height(0.48)
    assert abs(ros_lift.get_lift_state().height_m - 0.48) < 1e-4
    ok_rt_rz, _ = ros_lift.rezero()
    assert ok_rt_rz is False
    ros_lift.close()


def test_ids850pro_ros2_lazy_import_and_rclpy_coexistence(monkeypatch) -> None:
    """Verify rclpy.init() guard, bt_task_msgs fallback, subscriptions, and safe close()."""
    state: dict[str, Any] = {
        "rclpy_ok": True,  # Simulate RosNavAdapter already initialized rclpy
        "init_calls": 0,
        "shutdown_calls": 0,
        "subs": [],
        "clients": [],
        "destroyed": False,
    }

    fake_rclpy = types.ModuleType("rclpy")
    fake_rclpy.ok = lambda: state["rclpy_ok"]
    fake_rclpy.init = lambda args=None: state.__setitem__("init_calls", state["init_calls"] + 1)
    fake_rclpy.shutdown = lambda: state.__setitem__("shutdown_calls", state["shutdown_calls"] + 1)

    class FakeFuture:
        def __init__(self, result: Any) -> None:
            self._result = result

        def done(self) -> bool:
            return True

        def add_done_callback(self, cb: Any) -> None:
            cb(self)

        def result(self) -> Any:
            return self._result

    class FakeClient:
        def __init__(self, srv_type: Any, name: str) -> None:
            self.srv_type = srv_type
            self.name = name

        def service_is_ready(self) -> bool:
            return True

        def wait_for_service(self, timeout_sec: float = 1.0) -> bool:
            return True

        def call_async(self, req: Any) -> FakeFuture:
            if self.name.endswith("/LiftingMotorService"):
                assert req.mode == 0
                return FakeFuture(SimpleNamespace(state=1))
            return FakeFuture(SimpleNamespace(success=True, message="ok"))

    class FakeNode:
        def __init__(self, name: str) -> None:
            self.name = name

        def create_subscription(self, msg_type: Any, topic: str, cb: Any, qos: Any) -> None:
            state["subs"].append((topic, cb))

        def create_client(self, srv_type: Any, name: str) -> FakeClient:
            c = FakeClient(srv_type, name)
            state["clients"].append(name)
            return c

        def destroy_node(self) -> None:
            state["destroyed"] = True

    class FakeExecutor:
        def add_node(self, node: Any) -> None:
            pass

        def remove_node(self, node: Any) -> None:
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
    fake_qos_mod.QoSReliabilityPolicy = SimpleNamespace(RELIABLE=1)
    fake_qos_mod.QoSProfile = lambda **kw: kw

    fake_std_msgs = types.ModuleType("std_msgs")
    fake_std_msgs_msg = types.ModuleType("std_msgs.msg")
    fake_std_msgs_msg.Bool = type("Bool", (), {})
    fake_std_msgs_msg.String = type("String", (), {})

    fake_std_srvs = types.ModuleType("std_srvs")
    fake_std_srvs_srv = types.ModuleType("std_srvs.srv")

    class FakeTrigger:
        class Request:
            pass

    fake_std_srvs_srv.Trigger = FakeTrigger

    # Test bt_task_msgs fallback when lifting_msg_pkg is absent
    fake_bt = types.ModuleType("bt_task_msgs")
    fake_bt_msg = types.ModuleType("bt_task_msgs.msg")
    fake_bt_msg.LiftMotorMsg = type("LiftMotorMsg", (), {})
    fake_bt_srv = types.ModuleType("bt_task_msgs.srv")

    class FakeLiftMotorSrv:
        class Request:
            val: int = 0
            mode: int = 0

    fake_bt_srv.LiftMotorSrv = FakeLiftMotorSrv

    for mod_name, mod in (
        ("rclpy", fake_rclpy),
        ("rclpy.executors", fake_exec_mod),
        ("rclpy.node", fake_node_mod),
        ("rclpy.qos", fake_qos_mod),
        ("std_msgs", fake_std_msgs),
        ("std_msgs.msg", fake_std_msgs_msg),
        ("std_srvs", fake_std_srvs),
        ("std_srvs.srv", fake_std_srvs_srv),
        ("bt_task_msgs", fake_bt),
        ("bt_task_msgs.msg", fake_bt_msg),
        ("bt_task_msgs.srv", fake_bt_srv),
    ):
        monkeypatch.setitem(sys.modules, mod_name, mod)
    monkeypatch.delitem(sys.modules, "lifting_msg_pkg", raising=False)

    cfg = _make_ids_cfg()
    adapter = Ids850ProLiftAdapter(cfg)
    adapter.connect()

    # Must NOT re-call rclpy.init() when rclpy.ok() is already True
    assert state["init_calls"] == 0
    sub_topics = {t for t, _ in state["subs"]}
    assert "/lift/left/ids850pro/online" in sub_topics
    assert "/lift/right/ids850pro/LiftMotorStatePub" in sub_topics
    assert "/lift/left/ids850pro/homing_result" in sub_topics
    assert "/lift/left/ids850pro/LiftingMotorService" in state["clients"]
    assert "/lift/right/ids850pro/rezero" in state["clients"]
    assert "/lift/right/ids850pro/stop" in state["clients"]

    ok_mv, _, _ = adapter.move_to(0.30, side="both")
    ok_rz, _ = adapter.rezero(side="both")
    ok_st, _ = adapter.stop_all(side="both")
    assert ok_mv and ok_rz and ok_st

    adapter.close()
    assert state["destroyed"] is True
    # Must NOT shut down global rclpy context (RosNavAdapter may share process)
    assert state["shutdown_calls"] == 0


# ---------------------------------------------------------------------------
# 2. AutoRezeroSupervisor state machine (deploy/lift/lift_auto_rezero.py)
# ---------------------------------------------------------------------------


def test_auto_rezero_supervisor_boot_reconnect_cooldown_and_no_duplicates() -> None:
    mod = _load_auto_rezero_module()
    sup = mod.AutoRezeroSupervisor(
        retry_cooldown_s=15.0,
        inflight_timeout_s=60.0,
        max_consecutive_failures=2,
        online_settle_s=1.0,
    )

    # 1. Initial boot: offline -> nothing triggered
    assert sup.poll(now=1.0) == []
    assert sup.all_ready() is False

    # Stale latched failure before active trigger must not block initial boot
    sup.on_homing_result("left", "rezero failed: old boot", now=1.2)
    sup.on_online("left", True, now=2.0)
    sup.on_online("right", True, now=2.0)

    # Must wait until LiftMotorStatePub arrives (seen_state=True) AND settle window elapses
    assert sup.poll(now=2.5) == []
    sup.on_motor_state("left", {"init_state": False, "run_state": False, "back_height": 100}, now=2.6)
    sup.on_motor_state("right", {"init_state": False, "run_state": False, "back_height": 100}, now=2.6)
    assert sup.poll(now=2.8) == []  # still within 1.0s settle window

    # Past settle -> both trigger auto-rezero
    triggered = sup.poll(now=3.1)
    assert triggered == ["left", "right"]

    # While in-flight -> no duplicate trigger
    assert sup.poll(now=4.0) == []

    # Right succeeds -> init_state=True -> never re-triggers
    sup.on_rezero_rpc_result("right", True, "started", now=3.2)
    sup.on_homing_result("right", "rezero completed: zeroed", now=6.0)
    sup.on_motor_state("right", {"init_state": True, "run_state": False, "back_height": 0}, now=6.1)
    assert sup.poll(now=30.0) == []  # right initialized, left still in-flight (< 60s timeout)

    # Left fails via homing_result -> enters 15 s cooldown
    sup.on_homing_result("left", "rezero failed: timeout", now=10.0)
    assert sup.axes["left"].consecutive_failures == 1
    assert sup.poll(now=20.0) == []  # 10s < 15s cooldown
    assert sup.poll(now=25.5) == ["left"]  # 15.5s >= 15s cooldown -> retry #2

    # Second failure reaches max_consecutive_failures=2 -> pauses retries
    sup.on_rezero_rpc_result("left", False, "drive busy", now=26.0)
    assert sup.axes["left"].consecutive_failures == 2
    assert sup.poll(now=100.0) == []

    # Mid-session power-cycle / serial reconnect resets failure cap and auto-rezeros left!
    sup.on_online("left", False, now=105.0)
    assert sup.axes["left"].consecutive_failures == 0
    sup.on_online("left", True, now=108.0)
    sup.on_motor_state("left", {"init_state": False, "run_state": False, "back_height": 20}, now=108.2)
    assert sup.poll(now=109.2) == ["left"]

    # Left completes -> both ready, no duplicate rezero ever
    sup.on_motor_state("left", {"init_state": True, "run_state": False, "back_height": 0}, now=112.0)
    assert sup.all_ready() is True
    assert sup.poll(now=200.0) == []

    # Mid-session reconnect of right after being ready triggers rezero on right only
    sup.on_online("right", False, now=210.0)
    assert sup.all_ready() is False
    sup.on_online("right", True, now=212.0)
    sup.on_motor_state("right", {"init_state": False, "run_state": False, "back_height": 0}, now=212.1)
    assert sup.poll(now=213.2) == ["right"]
    sup.on_motor_state("right", {"init_state": True, "run_state": False, "back_height": 0}, now=216.0)
    assert sup.all_ready() is True
    assert sup.poll(now=250.0) == []

    # Snapshot and human status formatting sanity check
    snap = sup.snapshot()
    assert snap["all_ready"] is True
    text = mod._format_human_status(snap)
    assert "YES" in text and "left" in text and "right" in text


def test_auto_rezero_supervisor_does_not_rezero_already_initialized_columns() -> None:
    mod = _load_auto_rezero_module()
    sup = mod.AutoRezeroSupervisor(online_settle_s=0.5)

    sup.on_online("left", True, now=1.0)
    sup.on_online("right", True, now=1.0)
    # Before motor state arrives, supervisor must wait rather than blindly trigger
    assert sup.poll(now=2.0) == []

    # Columns report already initialized (e.g. daemon restarted mid-session)
    sup.on_motor_state("left", {"init_state": True, "back_height": 300}, now=2.1)
    sup.on_motor_state("right", {"init_state": True, "back_height": 300}, now=2.1)
    assert sup.all_ready() is True
    assert sup.poll(now=10.0) == []
    assert sup.axes["left"].rezero_count == 0
    assert sup.axes["right"].rezero_count == 0


# ---------------------------------------------------------------------------
# 3. RealRobotBackend & MockRobotBackend parity, lock safety & E-Stop/watchdog
# ---------------------------------------------------------------------------


@pytest.mark.parametrize("backend_kind", ["mock", "real"])
def test_real_and_mock_backend_lift_parity_all_modes_and_sides(backend_kind: str) -> None:
    cfg = _make_ids_cfg()
    if backend_kind == "mock":
        backend: Any = MockRobotBackend(cfg)
        transport = None
    else:
        ros = MinimalFakeRos(cfg)
        arms = MinimalFakeArms(cfg, ros_adapter=ros)
        transport = FakeLiftTransport()
        lift = Ids850ProLiftAdapter(cfg, ros_adapter=ros, transport=transport)
        transport.adapter = lift
        lift.ingest_online("left", True)
        lift.ingest_online("right", True)
        lift.ingest_motor_state("left", {"init_state": True, "back_height": 300, "target_height": 300})
        lift.ingest_motor_state("right", {"init_state": True, "back_height": 300, "target_height": 300})
        backend = RealRobotBackend(cfg, ros_adapter=ros, arm_adapter=arms, lift_adapter=lift)

    backend.start()
    try:
        # 1. Preset "high" -> 0.60 m on both columns
        r_hi = backend.handle_command(
            CommandEnvelope(request_id="l1", payload=LiftCommand(mode="preset", side="both", preset="high"))
        )
        assert r_hi.ok is True and r_hi.clamped is False
        t1 = backend.get_telemetry()
        assert abs(t1.lift.height_m - 0.60) < 1e-4
        assert t1.lift.left is not None and abs(t1.lift.left.height_m - 0.60) < 1e-4
        assert t1.lift.right is not None and abs(t1.lift.right.height_m - 0.60) < 1e-4

        # 2. Target on left only -> 0.20 m (asymmetric: left=0.20, right=0.60, avg=0.40)
        r_tgt = backend.handle_command(
            CommandEnvelope(request_id="l2", payload=LiftCommand(mode="target", side="left", target_m=0.20))
        )
        assert r_tgt.ok is True
        t2 = backend.get_telemetry()
        assert t2.lift.left is not None and abs(t2.lift.left.height_m - 0.20) < 1e-4
        assert t2.lift.right is not None and abs(t2.lift.right.height_m - 0.60) < 1e-4
        assert abs(t2.lift.height_m - 0.40) < 1e-4

        # 3. Step on left only (+0.05 m) must step from left's height (0.20 -> 0.25), not average (0.40)
        r_step_l = backend.handle_command(
            CommandEnvelope(request_id="l3", payload=LiftCommand(mode="step", side="left", delta_m=0.05))
        )
        assert r_step_l.ok is True
        t3 = backend.get_telemetry()
        assert t3.lift.left is not None and abs(t3.lift.left.height_m - 0.25) < 1e-4
        assert t3.lift.right is not None and abs(t3.lift.right.height_m - 0.60) < 1e-4

        # 4. Step on right exceeding max_height_m (0.69 m) -> clamped
        r_clamp = backend.handle_command(
            CommandEnvelope(request_id="l4", payload=LiftCommand(mode="step", side="right", delta_m=0.20))
        )
        assert r_clamp.ok is True and r_clamp.clamped is True
        t4 = backend.get_telemetry()
        assert t4.lift.right is not None and abs(t4.lift.right.height_m - 0.69) < 1e-4

        # 5. Rezero right -> 0.0 m
        r_rz = backend.handle_command(
            CommandEnvelope(request_id="l5", payload=LiftCommand(mode="rezero", side="right"))
        )
        assert r_rz.ok is True
        t5 = backend.get_telemetry()
        assert t5.lift.right is not None and abs(t5.lift.right.height_m - 0.0) < 1e-4

        # 6. Stop both
        r_stop = backend.handle_command(
            CommandEnvelope(request_id="l6", payload=LiftCommand(mode="stop", side="both"))
        )
        assert r_stop.ok is True

        # 7. E-Stop blocks lift motion/rezero, triggers stop_all on real lift, and still allows explicit stop
        prev_stops = len(transport.stop_calls) if transport is not None else 0
        r_es = backend.handle_command(
            CommandEnvelope(request_id="es", payload=EStopCommand(engage=True, reason="lift_safety_test"))
        )
        assert r_es.ok is True
        if transport is not None:
            assert len(transport.stop_calls) == prev_stops + 1
            assert transport.stop_calls[-1] == ("left", "right")

        r_blocked = backend.handle_command(
            CommandEnvelope(request_id="blk1", payload=LiftCommand(mode="step", side="both", delta_m=0.05))
        )
        assert r_blocked.ok is False

        r_blk_rz = backend.handle_command(
            CommandEnvelope(request_id="blk2", payload=LiftCommand(mode="rezero", side="both"))
        )
        assert r_blk_rz.ok is False

        # Explicit stop remains allowed even while E-Stop is active
        r_stop_estop = backend.handle_command(
            CommandEnvelope(request_id="stp_es", payload=LiftCommand(mode="stop", side="both"))
        )
        assert r_stop_estop.ok is True
    finally:
        backend.close()


def test_real_backend_watchdog_calls_lift_stop_and_rpc_never_holds_lock() -> None:
    cfg = _make_ids_cfg()
    cfg["safety"]["watchdog_timeout_ms"] = 80
    ros = MinimalFakeRos(cfg)
    arms = MinimalFakeArms(cfg, ros_adapter=ros)
    transport = FakeLiftTransport()
    lift = Ids850ProLiftAdapter(cfg, ros_adapter=ros, transport=transport)
    transport.adapter = lift
    lift.ingest_online("left", True)
    lift.ingest_online("right", True)
    lift.ingest_motor_state("left", {"init_state": True, "back_height": 200, "target_height": 200})
    lift.ingest_motor_state("right", {"init_state": True, "back_height": 200, "target_height": 200})

    backend = RealRobotBackend(cfg, ros_adapter=ros, arm_adapter=arms, lift_adapter=lift)
    backend.start()

    # Verify _exec_lift releases backend._lock during transport RPC (another thread can acquire _lock)
    lock_free_during_rpc = False

    def _check_lock_from_other_thread(_sides: Any, _val_mm: int, _mode: int) -> None:
        nonlocal lock_free_during_rpc

        def _probe() -> None:
            nonlocal lock_free_during_rpc
            acquired = backend._lock.acquire(blocking=False)
            if acquired:
                lock_free_during_rpc = True
                backend._lock.release()

        t = threading.Thread(target=_probe)
        t.start()
        t.join(timeout=1.0)

    transport.on_move_hook = _check_lock_from_other_thread
    res = backend.handle_command(
        CommandEnvelope(request_id="lock_test", payload=LiftCommand(mode="target", target_m=0.35))
    )
    assert res.ok is True
    assert lock_free_during_rpc is True

    # Watchdog timeout must call lift_hw.stop_all()
    stops_before = len(transport.stop_calls)
    time.sleep(0.12)
    backend.step(0.05)
    assert backend.get_telemetry().safety.watchdog_tripped is True
    assert len(transport.stop_calls) == stops_before + 1
    assert transport.stop_calls[-1] == ("left", "right")

    backend.close()


def test_lift_portal_and_console_api_e2e(tmp_path: Path) -> None:
    cfg = _make_ids_cfg()
    ros = MinimalFakeRos(cfg)
    arms = MinimalFakeArms(cfg, ros_adapter=ros)
    transport = FakeLiftTransport()
    lift = Ids850ProLiftAdapter(cfg, ros_adapter=ros, transport=transport)
    transport.adapter = lift
    lift.ingest_online("left", True)
    lift.ingest_online("right", True)
    lift.ingest_motor_state("left", {"init_state": True, "back_height": 300, "target_height": 300})
    lift.ingest_motor_state("right", {"init_state": True, "back_height": 300, "target_height": 300})

    backend = RealRobotBackend(cfg, ros_adapter=ros, arm_adapter=arms, lift_adapter=lift)
    console_app = create_console_app(direct_backend=backend, data_dir=tmp_path)
    with TestClient(console_app) as client:
        st0 = client.get("/api/state").json()
        assert st0["telemetry"]["lift"]["online"] is True
        assert st0["telemetry"]["lift"]["initialized"] is True
        assert abs(st0["telemetry"]["lift"]["left"]["height_m"] - 0.30) < 1e-4

        r_up = client.post(
            "/api/command",
            json={"request_id": "api_l1", "payload": {"cmd": "lift", "mode": "step", "side": "left", "delta_m": 0.05}},
        ).json()
        assert r_up["ok"] is True

        st1 = client.get("/api/state").json()
        assert abs(st1["telemetry"]["lift"]["left"]["height_m"] - 0.35) < 1e-4
        assert abs(st1["telemetry"]["lift"]["right"]["height_m"] - 0.30) < 1e-4

        r_rz = client.post(
            "/api/command",
            json={"request_id": "api_l2", "payload": {"cmd": "lift", "mode": "rezero", "side": "both"}},
        ).json()
        assert r_rz["ok"] is True
        assert client.get("/api/state").json()["telemetry"]["lift"]["height_m"] == 0.0

        r_st = client.post(
            "/api/command",
            json={"request_id": "api_l3", "payload": {"cmd": "lift", "mode": "stop", "side": "both"}},
        ).json()
        assert r_st["ok"] is True

    # Also verify create_portal_app starts/closes cleanly with RealRobotBackend + IDS850PRO lift
    portal_app = create_portal_app(backend=backend)
    with TestClient(portal_app) as p_client:
        assert p_client.get("/api/health").json()["ok"] is True


def test_real_ids850pro_run_state_energized_idle_does_not_block_rezero_or_flag_moving() -> None:
    """Real IDS850PRO reports state_bit=1 / run_state=True whenever servo power is on (even at 0 rpm)."""
    mod = _load_auto_rezero_module()
    sup = mod.AutoRezeroSupervisor(online_settle_s=0.5)
    sup.on_online("left", True, now=1.0)
    sup.on_online("right", True, now=1.0)
    # Energized idle on boot: run_state=True, motor_speed=0, back_speed=0 -> NOT moving -> triggers rezero
    sup.on_motor_state(
        "left",
        {"init_state": False, "run_state": True, "motor_speed": 0, "back_speed": 0, "back_height": 0},
        now=1.1,
    )
    # Actively moving column: motor_speed=-120 -> moving -> must NOT trigger rezero yet
    sup.on_motor_state(
        "right",
        {"init_state": False, "run_state": True, "motor_speed": -120, "back_speed": -20, "back_height": 50},
        now=1.1,
    )
    assert sup.poll(now=1.6) == ["left"]

    # Once right stops moving (motor_speed=0, back_speed=0), it triggers rezero even with run_state=True
    sup.on_motor_state(
        "right",
        {"init_state": False, "run_state": True, "motor_speed": 0, "back_speed": 0, "back_height": 0},
        now=1.7,
    )
    assert sup.poll(now=1.8) == ["right"]

    # Lift adapter should likewise report moving=False when run_state=True and speed=0, and moving=True when speed!=0
    adapter = Ids850ProLiftAdapter(_make_ids_cfg(), transport=FakeLiftTransport())
    adapter.ingest_online("left", True)
    adapter.ingest_online("right", True)
    adapter.ingest_motor_state(
        "left",
        {"init_state": True, "run_state": True, "motor_speed": 0, "back_speed": 0, "back_height": 200, "target_height": 200},
    )
    adapter.ingest_motor_state(
        "right",
        {"init_state": True, "run_state": True, "motor_speed": 150, "back_speed": 25, "back_height": 180, "target_height": 200},
    )
    st = adapter.get_lift_state()
    assert st.left is not None and st.left.moving is False
    assert st.right is not None and st.right.moving is True
    assert st.moving is True
