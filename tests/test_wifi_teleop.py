"""Unit and integration tests for Wi-Fi dual-arm teleoperation + Web Console handoff."""

from __future__ import annotations

import io
import json
import queue
import socket
import threading
import time
from types import SimpleNamespace
from typing import Any

import pytest

from robot_portal.backends.mock_backend import MockRobotBackend
from robot_portal.backends.piperx_adapter import PiperXHardwareAdapter
from robot_portal.backends.real_backend import RealRobotBackend
from robot_portal.backends.teleop_bridge import WifiTeleopBridge
from robot_portal.config import load_robot_config
from shared.protocol import (
    ArmBaseYawCommand,
    ArmDeltaCommand,
    ArmGripperCommand,
    ArmPresetCommand,
    ArmTeleopCommand,
    ArmTwistCommand,
    BaseMoveCommand,
    CommandEnvelope,
    EStopCommand,
    LiftCommand,
    LiftState,
    OccupancyMapMeta,
    Pose2D,
    TeleopState,
    TelemetryFrame,
)


class _QueueTextStream:
    """Line-oriented blocking iterator simulating subprocess.Popen.stdout."""

    def __init__(self) -> None:
        self._q: queue.Queue[str | None] = queue.Queue()

    def push(self, line: str) -> None:
        self._q.put(line if line.endswith("\n") else line + "\n")

    def close(self) -> None:
        self._q.put(None)

    def __iter__(self):
        return self

    def __next__(self) -> str:
        item = self._q.get()
        if item is None:
            raise StopIteration
        return item


class _FakeTeleopProc:
    def __init__(self, cmd: list[str], *, exit_immediately: int | None = None, initial_lines: list[str] | None = None) -> None:
        self.cmd = list(cmd)
        self.stdout = _QueueTextStream()
        self._rc: int | None = None
        self._done = threading.Event()
        self.signals: list[int] = []
        self.terminated = False
        for line in initial_lines or []:
            self.stdout.push(line)
        if exit_immediately is not None:
            self.finish(exit_immediately)

    def poll(self) -> int | None:
        return self._rc

    def wait(self, timeout: float | None = None) -> int:
        if not self._done.wait(timeout=timeout):
            raise TimeoutError("process did not exit in time")
        return int(self._rc or 0)

    def send_signal(self, sig: int) -> None:
        self.signals.append(sig)
        self.stdout.push("STOP: operator interrupt; no further CAN commands")
        self.finish(0)

    def terminate(self) -> None:
        self.terminated = True
        self.finish(0)

    def kill(self) -> None:
        self.terminated = True
        self.finish(-9)

    def finish(self, rc: int) -> None:
        if self._rc is None:
            self._rc = rc
            self.stdout.close()
            self._done.set()


class _FakePyAgxArm:
    """Minimal mock of pyAgxArm arm handle tracking TX writes vs passive RX reads."""

    def __init__(self, initial_q: list[float]) -> None:
        self.q = list(initial_q)
        self.gripper_m = 0.05
        self.move_j_calls: list[list[float]] = []
        self.move_p_calls: list[list[float]] = []
        self.gripper_calls: list[tuple[float, float]] = []
        self.mode_calls: list[str] = []
        self.speed_calls: list[int] = []

    def get_joint_angles(self):
        return SimpleNamespace(msg=list(self.q))

    def get_gripper_status(self):
        return SimpleNamespace(msg=SimpleNamespace(value=self.gripper_m, mode="width", force=0.2, foc_status=None))

    def get_arm_status(self):
        return SimpleNamespace(msg=SimpleNamespace(ctrl_mode=1, arm_status=0))

    def get_driver_states(self, joint_index: int = 1):
        return SimpleNamespace(msg=SimpleNamespace(foc_status=SimpleNamespace(driver_enable_status=True)))

    def get_motor_states(self, joint_index: int = 1):
        return SimpleNamespace(msg=SimpleNamespace(torque=0.1))

    def set_motion_mode(self, mode: str) -> None:
        self.mode_calls.append(mode)

    def set_speed_percent(self, pct: int) -> None:
        self.speed_calls.append(pct)

    def move_j(self, q: list[float]) -> None:
        self.move_j_calls.append(list(q))

    def move_p(self, p: list[float]) -> None:
        self.move_p_calls.append(list(p))

    def move_gripper_m(self, value: float, force: float = 1.0) -> None:
        self.gripper_calls.append((float(value), float(force)))


class _FakeRosAdapter:
    def __init__(self) -> None:
        self.cmd_vels: list[tuple[float, float, float]] = []
        self.canceled_nav = False

    def connect(self) -> None:
        pass

    def close(self) -> None:
        pass

    def is_connected(self) -> bool:
        return True

    def get_battery_pct(self) -> float:
        return 95.0

    def get_base_pose(self) -> Pose2D:
        return Pose2D()

    def get_base_odom_vel(self) -> tuple[float, float, float]:
        return (0.0, 0.0, 0.0)

    def get_lidar_state(self) -> tuple[list[float], list[list[float]]]:
        return ([4.0] * 8, [])

    def get_map_meta(self) -> OccupancyMapMeta:
        return OccupancyMapMeta(width=100, height=100, resolution=0.05, origin_x=-2.5, origin_y=-2.5, version=1)

    def get_map_png(self) -> bytes:
        return b"\x89PNG\r\n\x1a\n"

    def publish_cmd_vel(self, vx: float, vy: float, wz: float) -> None:
        self.cmd_vels.append((vx, vy, wz))

    def cancel_nav(self) -> None:
        self.canceled_nav = True

    def get_camera_jpeg(self, camera_id: str, depth: bool = False) -> bytes:
        return b"\xff\xd8\xff\xd9"

    def query_depth(self, camera_id: str, u: float, v: float):
        return SimpleNamespace(camera_id=camera_id, u=u, v=v, valid=False)


class _FakeLiftAdapter:
    def __init__(self) -> None:
        self.height = 0.40
        self.commands: list[tuple[str, float]] = []

    def connect(self) -> None:
        pass

    def close(self) -> None:
        pass

    def get_lift_state(self) -> LiftState:
        return LiftState(height_m=self.height, min_m=0.0, max_m=0.69, moving=False, online=True, initialized=True)

    def move_to(self, target_m: float, side: str = "both") -> tuple[bool, str, bool]:
        self.height = max(0.0, min(0.69, target_m))
        self.commands.append((side, self.height))
        return True, f"lift -> {self.height:.2f}", False

    def rezero(self, side: str = "both") -> tuple[bool, str]:
        return True, "rezero"

    def stop_all(self, side: str = "both") -> tuple[bool, str]:
        return True, "lift stopped"


def _base_real_config() -> dict[str, Any]:
    cfg = load_robot_config("configs/lunarbot-mini.real.yaml")
    cfg["arms"]["driver"] = "pyagxarm"
    cfg["arms"]["smooth_interp_hz"] = 0.0
    cfg["backend"]["camera_driver"] = "none"
    return cfg


def test_protocol_arm_teleop_command_and_telemetry_schema() -> None:
    env = CommandEnvelope.model_validate(
        {
            "request_id": "t1",
            "payload": {
                "cmd": "arm_teleop",
                "enable": True,
                "arms": "both",
                "high_follow": True,
                "slow_align": True,
                "leader_host": "192.168.1.149",
            },
        }
    )
    assert isinstance(env.payload, ArmTeleopCommand)
    assert env.payload.enable is True
    assert env.payload.leader_host == "192.168.1.149"

    frame = TelemetryFrame(timestamp_ms=1234)
    assert isinstance(frame.teleop, TeleopState)
    assert frame.teleop.active is False
    assert frame.teleop.control_source == "console"


def test_teleop_bridge_parses_phases_and_unexpected_exit() -> None:
    procs: dict[str, _FakeTeleopProc] = {}

    def fake_popen(cmd: list[str]) -> _FakeTeleopProc:
        side = cmd[cmd.index("--arm") + 1]
        p = _FakeTeleopProc(cmd)
        procs[side] = p
        return p

    bridge = WifiTeleopBridge(
        {"teleop": {"leader_host": "192.168.1.149"}},
        popen_factory=fake_popen,
        cmd_runner=lambda _cmd: (127, "", ""),
        enable_udp_monitor=False,
        validate_files=False,
        startup_grace_s=0.05,
    )
    ok, msg = bridge.start(sides=("left", "right"), high_follow=True, slow_align=True)
    assert ok, msg
    assert bridge.is_active()
    assert "--leader-address" in procs["left"].cmd
    assert "192.168.1.149" in procs["left"].cmd
    assert "--high-follow" in procs["left"].cmd
    assert "--slow-align" in procs["left"].cmd

    procs["left"].stdout.push("READY left feedback=(0,0,0,0,0,0) motors=[64,64,64,64,64,64] (milli-degrees)")
    procs["left"].stdout.push("ALIGN left error=14.250 deg, speed=5%")
    procs["left"].stdout.push("GRIPPER left forwarding 0x159")
    procs["right"].stdout.push("HIGH_FOLLOW right requested 0xAD, error=1.400 deg")

    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        st = bridge.get_state()
        if st.left.phase == "aligning" and st.right.phase == "high_follow":
            break
        time.sleep(0.01)

    st = bridge.get_state()
    assert st.active is True
    assert st.left.phase == "aligning"
    assert st.left.align_error_deg == pytest.approx(14.2, abs=0.1)
    assert st.left.gripper_forwarding is True
    assert st.right.phase == "high_follow"
    assert st.right.align_error_deg == pytest.approx(1.4, abs=0.1)

    # Simulate leader heartbeat timeout on left arm
    procs["left"].stdout.push("STOP: leader heartbeat timed out; no further CAN commands")
    procs["left"].finish(0)
    deadline = time.monotonic() + 1.0
    reason = None
    while time.monotonic() < deadline:
        reason = bridge.poll_unexpected_exit()
        if reason is not None:
            break
        time.sleep(0.01)
    assert reason is not None
    assert "心跳超时" in reason

    ok_stop, _ = bridge.stop()
    assert ok_stop is True
    assert not bridge.is_active()
    bridge.close()


def test_teleop_bridge_passive_udp_monitor_detects_leader_heartbeat() -> None:
    # Reserve two ephemeral UDP ports so tests never collide with system ports
    s1 = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s1.bind(("127.0.0.1", 0))
    p_left = s1.getsockname()[1]
    s1.close()
    s2 = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s2.bind(("127.0.0.1", 0))
    p_right = s2.getsockname()[1]
    s2.close()

    bridge = WifiTeleopBridge(
        {
            "teleop": {
                "leader_host": "127.0.0.1",
                "bind_host": "127.0.0.1",
                "left_udp_port": p_left,
                "right_udp_port": p_right,
                "leader_heartbeat_timeout_s": 0.8,
            }
        },
        enable_udp_monitor=True,
        validate_files=False,
    )
    bridge.start_monitor()
    time.sleep(0.08)
    try:
        tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        pkt = json.dumps({"version": 1, "session": "abc", "heartbeat": 1}).encode("ascii")
        tx.sendto(pkt, ("127.0.0.1", p_left))
        tx.sendto(pkt, ("127.0.0.1", p_right))
        tx.close()

        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            st = bridge.get_state()
            if st.left.leader_online and st.right.leader_online:
                break
            time.sleep(0.02)
        st = bridge.get_state()
        assert st.leader_online is True
        assert st.left.leader_online is True
        assert st.right.leader_online is True
    finally:
        bridge.close()


def test_piperx_adapter_teleop_passthrough_blocks_tx_keeps_rx_and_resets_mode_on_exit() -> None:
    cfg = _base_real_config()
    adapter = PiperXHardwareAdapter(cfg, cmd_runner=lambda _c: (127, "", ""))
    left_handle = _FakePyAgxArm([0.1, 0.2, -0.2, 0.3, 0.0, 0.0])
    right_handle = _FakePyAgxArm([-0.1, 0.2, -0.2, 0.3, 0.0, 0.0])
    adapter._handles = {"left": left_handle, "right": right_handle}
    adapter._enabled = {"left": True, "right": True}
    adapter._active_motion_mode = {"left": "j", "right": "j"}
    adapter._active_speed_pct = {"left": 55, "right": 55}

    adapter.enter_teleop_passthrough(("left", "right"))
    assert adapter.is_teleop_passthrough("left") is True

    # While in teleop passthrough, ALL console TX writes must be silently dropped
    adapter.send_joint_target("left", [0.5, 0.5, -0.5, 0.5, 0.0, 0.0])
    adapter.set_gripper("left", 0.08, force_n=1.2)
    assert left_handle.move_j_calls == []
    assert left_handle.gripper_calls == []

    # Meanwhile, CAN RX reads continue reflecting real-time arm motion from piper_arm_trial
    left_handle.q = [0.25, 0.9, -0.8, 0.4, 0.1, -0.1]
    left_handle.gripper_m = 0.02
    snap = adapter.read_arm_state("left")
    assert snap.joints_rad == pytest.approx([0.25, 0.9, -0.8, 0.4, 0.1, -0.1], abs=1e-4)
    assert snap.gripper_width_m == pytest.approx(0.02, abs=1e-4)

    # Exiting teleop resets 0xAD mode cache and sends normal MOVE J + zero-drop hold at q_now
    ok, _ = adapter.exit_teleop_passthrough(("left", "right"), hold_current=True)
    assert ok is True
    assert adapter.is_teleop_passthrough() is False
    assert "j" in left_handle.mode_calls
    assert left_handle.move_j_calls[-1] == pytest.approx([0.25, 0.9, -0.8, 0.4, 0.1, -0.1], abs=1e-4)


def test_real_backend_teleop_coexistence_safety_and_estop_handoff() -> None:
    cfg = _base_real_config()
    ros = _FakeRosAdapter()
    lift = _FakeLiftAdapter()
    arms_hw = PiperXHardwareAdapter(cfg, ros_adapter=ros, cmd_runner=lambda _c: (127, "", ""))
    left_handle = _FakePyAgxArm([0.15, 1.30, -1.35, 0.35, 0.0, 0.0])
    right_handle = _FakePyAgxArm([-0.15, 1.30, -1.35, 0.35, 0.0, 0.0])
    arms_hw._handles = {"left": left_handle, "right": right_handle}
    arms_hw._enabled = {"left": True, "right": True}

    order: list[str] = []
    orig_enter = arms_hw.enter_teleop_passthrough

    def tracked_enter(sides=("left", "right")):
        order.append("enter_passthrough")
        orig_enter(sides)

    arms_hw.enter_teleop_passthrough = tracked_enter  # type: ignore[method-assign]

    procs: dict[str, _FakeTeleopProc] = {}

    def fake_popen(cmd: list[str]) -> _FakeTeleopProc:
        side = cmd[cmd.index("--arm") + 1]
        order.append(f"spawn_{side}")
        p = _FakeTeleopProc(cmd, initial_lines=[f"READY {side} feedback=(0,0,0,0,0,0) motors=[64,64,64,64,64,64]"])
        procs[side] = p
        return p

    bridge = WifiTeleopBridge(
        cfg,
        popen_factory=fake_popen,
        cmd_runner=lambda _c: (127, "", ""),
        enable_udp_monitor=False,
        validate_files=False,
        startup_grace_s=0.05,
    )
    backend = RealRobotBackend(cfg, ros_adapter=ros, arm_adapter=arms_hw, lift_adapter=lift, teleop_bridge=bridge)
    backend._sync_from_hardware(reset_setpoints=True)

    # 1. Switch into teleop mode: CAN TX must be paused BEFORE spawning piper_arm_trial
    rec = backend.handle_command(
        CommandEnvelope(request_id="req1", payload=ArmTeleopCommand(enable=True, arms="both"))
    )
    assert rec.ok is True, rec.message
    assert order[0] == "enter_passthrough"
    assert set(order[1:]) == {"spawn_left", "spawn_right"}

    # 2. Console arm commands must be rejected cleanly while teleop owns arms
    for payload in (
        ArmTwistCommand(arm="left", vx=0.05),
        ArmDeltaCommand(arm="left", dx=0.02),
        ArmGripperCommand(arm="right", action="open"),
        ArmPresetCommand(arm="both", preset="fold"),
        ArmBaseYawCommand(arm="left", delta_deg=15.0),
    ):
        r = backend.handle_command(CommandEnvelope(request_id="rej", payload=payload))
        assert r.ok is False
        assert "主臂遥操" in r.message

    # 3. Base drive & lift column commands MUST continue working while teleop is active!
    r_base = backend.handle_command(CommandEnvelope(request_id="base1", payload=BaseMoveCommand(vx=0.25)))
    assert r_base.ok is True
    r_lift = backend.handle_command(
        CommandEnvelope(request_id="lift1", payload=LiftCommand(mode="step", side="both", delta_m=0.05))
    )
    assert r_lift.ok is True
    assert lift.height == pytest.approx(0.45, abs=1e-3)

    # 4. Simulate physical follower motion from piper_arm_trial -> portal step() mirrors it with ZERO TX writes
    left_handle.move_j_calls.clear()
    left_handle.gripper_calls.clear()
    left_handle.q = [0.30, 1.10, -1.10, 0.45, 0.15, -0.20]
    backend.step(0.05)
    assert left_handle.move_j_calls == []
    assert left_handle.gripper_calls == []
    telem = backend.get_telemetry()
    assert telem.teleop.active is True
    assert telem.left_arm.joints_rad == pytest.approx([0.30, 1.10, -1.10, 0.45, 0.15, -0.20], abs=1e-3)

    # 5. E-Stop kills teleop FIRST and holds current arm pose with zero drop
    estop_rep = backend.engage_estop("test_estop")
    assert estop_rep["ok"] is True
    assert "teleop" in estop_rep["stop_results"]
    assert bridge.is_active() is False
    assert arms_hw.is_teleop_passthrough() is False
    assert left_handle.move_j_calls[-1] == pytest.approx([0.30, 1.10, -1.10, 0.45, 0.15, -0.20], abs=1e-3)
    backend.close()


def test_mock_backend_teleop_parity() -> None:
    cfg = load_robot_config("configs/robot.example.yaml")
    cfg.setdefault("mock", {})["use_mujoco_cameras"] = False
    mock = MockRobotBackend(cfg)

    r_on = mock.handle_command(CommandEnvelope(request_id="m1", payload=ArmTeleopCommand(enable=True)))
    assert r_on.ok is True
    assert mock.get_telemetry().teleop.active is True

    # Arm preset blocked while teleop active; base & lift still allowed
    assert mock.handle_command(CommandEnvelope(request_id="m2", payload=ArmPresetCommand(arm="both", preset="ready"))).ok is False
    assert mock.handle_command(CommandEnvelope(request_id="m3", payload=BaseMoveCommand(vx=0.2))).ok is True
    assert mock.handle_command(CommandEnvelope(request_id="m4", payload=LiftCommand(mode="step", delta_m=0.05))).ok is True

    # Exit teleop -> arm commands allowed again
    r_off = mock.handle_command(CommandEnvelope(request_id="m5", payload=ArmTeleopCommand(enable=False)))
    assert r_off.ok is True
    assert mock.get_telemetry().teleop.active is False
    assert mock.handle_command(CommandEnvelope(request_id="m6", payload=ArmPresetCommand(arm="both", preset="ready"))).ok is True

    # E-Stop exits active teleop cleanly
    assert mock.handle_command(CommandEnvelope(request_id="m7", payload=ArmTeleopCommand(enable=True))).ok is True
    mock.handle_command(CommandEnvelope(request_id="m8", payload=EStopCommand(engage=True, reason="test")))
    assert mock.get_telemetry().teleop.active is False


def test_real_backend_step_auto_recovers_on_unexpected_teleop_exit_and_watchdog() -> None:
    cfg = _base_real_config()
    cfg["safety"]["watchdog_timeout_ms"] = 200
    ros = _FakeRosAdapter()
    lift = _FakeLiftAdapter()
    arms_hw = PiperXHardwareAdapter(cfg, ros_adapter=ros, cmd_runner=lambda _c: (127, "", ""))
    left_handle = _FakePyAgxArm([0.1, 0.8, -0.8, 0.3, 0.0, 0.0])
    right_handle = _FakePyAgxArm([-0.1, 0.8, -0.8, 0.3, 0.0, 0.0])
    arms_hw._handles = {"left": left_handle, "right": right_handle}
    arms_hw._enabled = {"left": True, "right": True}

    procs: dict[str, _FakeTeleopProc] = {}

    def fake_popen(cmd: list[str]) -> _FakeTeleopProc:
        side = cmd[cmd.index("--arm") + 1]
        p = _FakeTeleopProc(cmd)
        procs[side] = p
        return p

    bridge = WifiTeleopBridge(
        cfg,
        popen_factory=fake_popen,
        cmd_runner=lambda _c: (127, "", ""),
        enable_udp_monitor=False,
        validate_files=False,
        startup_grace_s=0.05,
    )
    backend = RealRobotBackend(cfg, ros_adapter=ros, arm_adapter=arms_hw, lift_adapter=lift, teleop_bridge=bridge)
    backend._sync_from_hardware(reset_setpoints=True)

    # Enter teleop, then simulate leader heartbeat timeout on left worker
    r = backend.handle_command(CommandEnvelope(request_id="t1", payload=ArmTeleopCommand(enable=True)))
    assert r.ok is True
    left_handle.move_j_calls.clear()
    procs["left"].stdout.push("STOP: leader heartbeat timed out; no further CAN commands")
    procs["left"].finish(0)

    backend.step(0.05)
    telem = backend.get_telemetry()
    assert telem.teleop.active is False
    assert telem.teleop.last_error is not None and "心跳超时" in telem.teleop.last_error
    assert arms_hw.is_teleop_passthrough() is False
    # Zero-drop hold was issued at current pose
    assert len(left_handle.move_j_calls) >= 1

    # Re-enter teleop, then let watchdog expire -> teleop must be stopped before hold_all
    r2 = backend.handle_command(CommandEnvelope(request_id="t2", payload=ArmTeleopCommand(enable=True)))
    assert r2.ok is True
    assert bridge.is_active() is True
    time.sleep(0.25)
    backend.step(0.05)
    assert bridge.is_active() is False
    assert arms_hw.is_teleop_passthrough() is False
    backend.close()
