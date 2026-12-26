"""Managed Wi-Fi dual-arm teleoperation bridge (passive leader UDP monitor + piper_arm_trial subprocess manager).

Allows Web Console (`robot_portal`) and the AgileX Wi-Fi leader teleoperation setup
(`piper_can_tx.py` on the leader PC -> UDP 50050/50051 -> `piper_arm_trial.py` on the main PC)
to coexist on the same robot without CAN bus contention:

- While in Console mode (`active=False`): passively listens on UDP 50050/50051 solely to detect
  leader PC online status & packet rate (never writes to CAN).
- While in Teleop mode (`active=True`): closes the passive UDP sockets so `piper_arm_trial.py`
  can bind them, spawns managed `piper_arm_trial.py` subprocesses (`--slow-align --high-follow`),
  parses live per-arm phase transitions (`READY -> ARMING -> ALIGN -> HIGH_FOLLOW / HOLD / STOP`),
  and guarantees deterministic `SIGINT -> SIGTERM -> SIGKILL` teardown before CAN ownership returns
  to `PiperXHardwareAdapter`.
"""

from __future__ import annotations

import json
import logging
import re
import select
import signal
import socket
import subprocess
import threading
import time
from pathlib import Path
from typing import Any, Callable

from shared.protocol import TeleopArmState, TeleopState

logger = logging.getLogger("robot_portal.teleop_bridge")

DEFAULT_BRIDGE_SCRIPT = "/home/agilex/piper_wifi_bridge/piper_arm_trial.py"
DEFAULT_LEADER_HOST = "192.168.1.149"
CONFLICTING_FOLLOWER_UNITS: tuple[str, ...] = (
    "piper-left-follower",
    "piper-right-follower",
)

_ERR_DEG_RE = re.compile(r"error=([0-9]+(?:\.[0-9]+)?)\s*deg")
_SPEED_PCT_RE = re.compile(r"speed=(\d+)%")
_SIDE_CN = {"left": "左臂", "right": "右臂"}

ProcessFactory = Callable[..., Any]
CmdRunner = Callable[[list[str]], tuple[int, str, str]]


def _default_cmd_runner(cmd: list[str]) -> tuple[int, str, str]:
    try:
        proc = subprocess.run(cmd, capture_output=True, text=True, timeout=4.0, check=False)
        return int(proc.returncode), proc.stdout or "", proc.stderr or ""
    except FileNotFoundError:
        return 127, "", f"command not found: {cmd[0]}"
    except Exception as exc:
        return 1, "", str(exc)


def _default_popen(cmd: list[str]) -> subprocess.Popen[str]:
    return subprocess.Popen(
        cmd,
        stdin=subprocess.DEVNULL,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        bufsize=1,
        start_new_session=True,
    )


class WifiTeleopBridge:
    """Lifecycle and telemetry manager for Wi-Fi leader-follower dual-arm teleoperation."""

    def __init__(
        self,
        config: dict[str, Any],
        *,
        popen_factory: ProcessFactory | None = None,
        cmd_runner: CmdRunner | None = None,
        enable_udp_monitor: bool = True,
        validate_files: bool = True,
        startup_grace_s: float = 0.18,
    ) -> None:
        teleop_cfg = config.get("teleop", {}) or {}
        arms_cfg = config.get("arms", {}) or {}

        self.enabled: bool = bool(teleop_cfg.get("enabled", True))
        self.leader_host: str = str(teleop_cfg.get("leader_host", DEFAULT_LEADER_HOST)).strip() or DEFAULT_LEADER_HOST
        self.bind_host: str = str(teleop_cfg.get("bind_host", "0.0.0.0")).strip() or "0.0.0.0"
        self.udp_ports: dict[str, int] = {
            "left": int(teleop_cfg.get("left_udp_port", 50050)),
            "right": int(teleop_cfg.get("right_udp_port", 50051)),
        }
        self.can_interfaces: dict[str, str] = {
            "left": str(teleop_cfg.get("left_can_interface", arms_cfg.get("left", {}).get("can_interface", "can_left"))),
            "right": str(teleop_cfg.get("right_can_interface", arms_cfg.get("right", {}).get("can_interface", "can_right"))),
        }
        self.bridge_script: str = str(teleop_cfg.get("bridge_script", DEFAULT_BRIDGE_SCRIPT))
        self.python_bin: str = str(teleop_cfg.get("python_bin", "/usr/bin/python3"))
        self.default_high_follow: bool = bool(teleop_cfg.get("high_follow", True))
        self.default_slow_align: bool = bool(teleop_cfg.get("slow_align", True))
        self.leader_timeout_s: float = max(0.3, float(teleop_cfg.get("leader_heartbeat_timeout_s", 1.2)))

        self._popen: ProcessFactory = popen_factory or _default_popen
        self._cmd_runner: CmdRunner = cmd_runner or _default_cmd_runner
        self._enable_udp_monitor: bool = enable_udp_monitor
        self._validate_files: bool = validate_files
        self._startup_grace_s: float = max(0.0, float(startup_grace_s))

        self._lock = threading.RLock()
        self._active: bool = False
        self._stopping: bool = False
        self._closed: bool = False
        self._active_sides: tuple[str, ...] = ()
        self._active_leader_host: str = self.leader_host
        self._high_follow: bool = self.default_high_follow
        self._slow_align: bool = self.default_slow_align

        self._procs: dict[str, Any] = {}
        self._reader_threads: dict[str, threading.Thread] = {}
        self._arm_states: dict[str, TeleopArmState] = {
            "left": TeleopArmState(side="left"),
            "right": TeleopArmState(side="right"),
        }
        self._last_error: str | None = None
        self._unexpected_exit_reason: str | None = None

        # Passive UDP monitor state (active only when self._active is False)
        self._mon_stop = threading.Event()
        self._mon_thread: threading.Thread | None = None
        self._mon_last_rx: dict[str, float] = {"left": 0.0, "right": 0.0}
        self._mon_pkt_times: dict[str, list[float]] = {"left": [], "right": []}

    # --- Passive leader UDP heartbeat monitor ---

    def start_monitor(self) -> None:
        if not self.enabled or not self._enable_udp_monitor:
            return
        with self._lock:
            if self._closed or self._active:
                return
            if self._mon_thread is not None and self._mon_thread.is_alive():
                return
            self._mon_stop.clear()
            thr = threading.Thread(target=self._monitor_loop, name="teleop-udp-monitor", daemon=True)
            self._mon_thread = thr
            thr.start()

    def stop_monitor(self) -> None:
        self._mon_stop.set()
        with self._lock:
            thr = self._mon_thread
            self._mon_thread = None
        if thr is not None and thr.is_alive() and thr is not threading.current_thread():
            thr.join(timeout=1.0)

    def _monitor_loop(self) -> None:
        socks: dict[socket.socket, str] = {}
        try:
            for side in ("left", "right"):
                port = self.udp_ports[side]
                try:
                    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                    sock.bind((self.bind_host, port))
                    sock.setblocking(False)
                    socks[sock] = side
                except OSError as exc:
                    logger.debug("Teleop passive UDP monitor could not bind %s:%d (%s): %s", self.bind_host, port, side, exc)
            if not socks:
                return
            sock_list = list(socks.keys())
            while not self._mon_stop.is_set():
                try:
                    ready, _, _ = select.select(sock_list, [], [], 0.06)
                except (OSError, ValueError):
                    break
                if not ready:
                    continue
                now = time.monotonic()
                for sock in ready:
                    side = socks[sock]
                    for _ in range(32):
                        try:
                            raw, peer = sock.recvfrom(1024)
                        except BlockingIOError:
                            break
                        except OSError:
                            break
                        with self._lock:
                            expected = self._active_leader_host
                        if expected and peer[0] != expected:
                            continue
                        try:
                            pkt = json.loads(raw.decode("ascii", errors="strict"))
                        except Exception:
                            continue
                        if not isinstance(pkt, dict) or pkt.get("version") != 1:
                            continue
                        with self._lock:
                            self._mon_last_rx[side] = now
                            hist = self._mon_pkt_times[side]
                            hist.append(now)
                            cutoff = now - 1.5
                            while hist and hist[0] < cutoff:
                                hist.pop(0)
        finally:
            for sock in socks:
                try:
                    sock.close()
                except Exception:
                    pass

    # --- Active teleop lifecycle ---

    def _stop_conflicting_user_units(self) -> None:
        for unit in CONFLICTING_FOLLOWER_UNITS:
            rc, out, _ = self._cmd_runner(["systemctl", "--user", "is-active", unit])
            if rc == 127:
                return
            status = out.strip().splitlines()[0].strip() if out.strip() else ""
            if rc == 0 or status in ("active", "activating", "reloading"):
                logger.info("Stopping conflicting user teleop unit before spawning managed bridge: %s", unit)
                self._cmd_runner(["systemctl", "--user", "stop", unit])

    def _check_bridge_files(self, sides: tuple[str, ...]) -> str | None:
        if not self._validate_files:
            return None
        script_path = Path(self.bridge_script)
        if not script_path.is_file():
            return f"未找到遥操桥接脚本: {script_path}"
        for side in sides:
            ref_path = script_path.with_name(f"joint-reference-{side}.json")
            if not ref_path.is_file():
                return f"缺少{_SIDE_CN[side]}零点基准文件: {ref_path}"
        return None

    def start(
        self,
        *,
        sides: tuple[str, ...] = ("left", "right"),
        high_follow: bool | None = None,
        slow_align: bool | None = None,
        leader_host: str | None = None,
    ) -> tuple[bool, str]:
        if not self.enabled:
            return False, "当前配置未启用 Wi-Fi 主臂遥操（teleop.enabled=false）"

        clean_sides = tuple(s for s in ("left", "right") if s in sides)
        if not clean_sides:
            return False, "未指定有效的机械臂通道"

        file_err = self._check_bridge_files(clean_sides)
        if file_err is not None:
            with self._lock:
                self._last_error = file_err
            return False, file_err

        # Release passive UDP sockets BEFORE spawning piper_arm_trial.py so bind() never gets EADDRINUSE.
        self.stop_monitor()
        self._stop_conflicting_user_units()

        eff_high_follow = self.default_high_follow if high_follow is None else bool(high_follow)
        eff_slow_align = self.default_slow_align if slow_align is None else bool(slow_align)
        eff_leader = (leader_host or self.leader_host).strip() or self.leader_host

        with self._lock:
            if self._active:
                return True, "主臂遥操已在运行中"
            self._stopping = False
            self._active = True
            self._active_sides = clean_sides
            self._active_leader_host = eff_leader
            self._high_follow = eff_high_follow
            self._slow_align = eff_slow_align
            self._last_error = None
            self._unexpected_exit_reason = None
            now_mono = time.monotonic()
            for s in ("left", "right"):
                was_online = self._mon_last_rx[s] > 0.0 and (now_mono - self._mon_last_rx[s]) <= self.leader_timeout_s
                if s in clean_sides:
                    self._arm_states[s] = TeleopArmState(
                        side=s,  # type: ignore[arg-type]
                        leader_online=was_online,
                        phase="starting",
                        last_message="正在启动从端接收进程…",
                    )
                else:
                    self._arm_states[s] = TeleopArmState(side=s, leader_online=was_online)  # type: ignore[arg-type]

        spawned: dict[str, Any] = {}
        try:
            for side in clean_sides:
                cmd = [
                    self.python_bin,
                    "-u",
                    self.bridge_script,
                    "--arm",
                    side,
                    "--interface",
                    self.can_interfaces[side],
                    "--leader-address",
                    eff_leader,
                    "--run-trial",
                ]
                if eff_slow_align:
                    cmd.append("--slow-align")
                if eff_high_follow:
                    cmd.append("--high-follow")
                logger.info("Starting teleop bridge (%s): %s", side, " ".join(cmd))
                proc = self._popen(cmd)
                spawned[side] = proc
                with self._lock:
                    self._procs[side] = proc
                thr = threading.Thread(
                    target=self._reader_loop,
                    args=(side, proc),
                    name=f"teleop-reader-{side}",
                    daemon=True,
                )
                with self._lock:
                    self._reader_threads[side] = thr
                thr.start()
        except Exception as exc:
            err = f"启动主臂遥操进程失败: {exc}"
            logger.warning("%s", err)
            self.stop(record_error=err)
            return False, err

        # Short grace window to catch immediate startup failures (missing CAN, port busy, driver fault).
        if self._startup_grace_s > 0.0:
            deadline = time.monotonic() + self._startup_grace_s
            while time.monotonic() < deadline:
                with self._lock:
                    if self._unexpected_exit_reason is not None:
                        break
                time.sleep(0.02)

        with self._lock:
            early_err = self._unexpected_exit_reason
            if early_err is None:
                for side, proc in list(self._procs.items()):
                    rc = proc.poll()
                    if rc is not None:
                        early_err = self._arm_states[side].last_message or f"{_SIDE_CN[side]}遥操启动即退出 (rc={rc})"
                        break

        if early_err is not None:
            self.stop(record_error=early_err)
            return False, early_err

        return True, f"已切入主臂遥操模式（主端 {eff_leader}，轻动主臂触发对齐与高跟随）"

    def stop(self, *, record_error: str | None = None) -> tuple[bool, str]:
        with self._lock:
            procs = dict(self._procs)
            threads = dict(self._reader_threads)
            was_active = self._active or bool(procs)
            self._stopping = True
            self._active = False
            self._active_sides = ()
            self._procs.clear()
            self._reader_threads.clear()
            self._unexpected_exit_reason = None
            if record_error is not None:
                self._last_error = record_error

        errors: list[str] = []
        # 1. Request graceful SIGINT first (piper_arm_trial catches KeyboardInterrupt cleanly)
        for side, proc in procs.items():
            try:
                if proc.poll() is None:
                    proc.send_signal(signal.SIGINT)
            except Exception as exc:
                errors.append(f"{side} SIGINT: {exc}")

        deadline = time.monotonic() + 1.0
        for side, proc in procs.items():
            rem = max(0.0, deadline - time.monotonic())
            try:
                if proc.poll() is None:
                    proc.wait(timeout=rem)
            except Exception:
                pass

        # 2. Escalate to SIGTERM -> SIGKILL for any stubborn child
        for side, proc in procs.items():
            try:
                if proc.poll() is None:
                    proc.terminate()
                    try:
                        proc.wait(timeout=0.5)
                    except Exception:
                        proc.kill()
                        proc.wait(timeout=0.5)
            except Exception as exc:
                errors.append(f"{side} terminate: {exc}")

        for thr in threads.values():
            if thr.is_alive() and thr is not threading.current_thread():
                thr.join(timeout=0.5)

        with self._lock:
            self._stopping = False
            for s in ("left", "right"):
                self._arm_states[s] = TeleopArmState(
                    side=s,  # type: ignore[arg-type]
                    phase="idle",
                    last_message="",
                )

        if not self._closed:
            self.start_monitor()

        if errors:
            msg = "; ".join(errors)
            return False, msg
        return True, "主臂遥操已停止" if was_active else "主臂遥操未运行"

    def close(self) -> None:
        with self._lock:
            self._closed = True
        self.stop_monitor()
        self.stop()

    def is_active(self) -> bool:
        with self._lock:
            return self._active

    def active_sides(self) -> tuple[str, ...]:
        with self._lock:
            return self._active_sides

    def poll_unexpected_exit(self) -> str | None:
        """Return an error reason if any active teleop worker died unexpectedly."""
        exited: list[tuple[str, Any, threading.Thread | None]] = []
        with self._lock:
            if not self._active:
                return None
            if self._unexpected_exit_reason is not None:
                return self._unexpected_exit_reason
            for side, proc in list(self._procs.items()):
                if proc.poll() is not None:
                    exited.append((side, proc, self._reader_threads.get(side)))

        if not exited:
            return None

        # Give stdout reader threads a brief moment to drain the final `STOP: ...` line before synthesizing a fallback.
        for _, _, thr in exited:
            if thr is not None and thr.is_alive() and thr is not threading.current_thread():
                thr.join(timeout=0.2)

        with self._lock:
            if not self._active:
                return None
            if self._unexpected_exit_reason is not None:
                return self._unexpected_exit_reason
            for side, proc, _ in exited:
                rc = proc.poll()
                if rc is not None:
                    st = self._arm_states[side]
                    msg = (
                        st.last_message
                        if st.phase == "error" and st.last_message
                        else f"{_SIDE_CN[side]}遥操进程意外退出 (rc={rc})"
                    )
                    self._unexpected_exit_reason = msg
                    return msg
            return None

    # --- Output parsing ---

    def _reader_loop(self, side: str, proc: Any) -> None:
        stream = getattr(proc, "stdout", None)
        try:
            if stream is not None:
                for raw_line in stream:
                    line = raw_line.strip()
                    if not line:
                        continue
                    self._parse_output_line(side, line)
        except Exception as exc:
            logger.debug("Teleop reader (%s) ended: %s", side, exc)
        finally:
            try:
                rc = proc.wait(timeout=0.5)
            except Exception:
                rc = proc.poll()
            with self._lock:
                if self._active and not self._stopping and self._procs.get(side) is proc:
                    st = self._arm_states[side]
                    reason = st.last_message if st.phase == "error" and st.last_message else (
                        f"{_SIDE_CN[side]}遥操已中断 (exit={rc})"
                    )
                    st.phase = "error"
                    st.last_message = reason
                    if self._unexpected_exit_reason is None:
                        self._unexpected_exit_reason = reason

    def _parse_output_line(self, side: str, line: str) -> None:
        logger.info("[teleop:%s] %s", side, line)
        side_cn = _SIDE_CN[side]
        with self._lock:
            st = self._arm_states[side]
            if line.startswith("READY "):
                st.phase = "ready"
                st.last_message = "从臂就绪，轻动主臂接管"
            elif line.startswith("ARMING "):
                st.phase = "arming"
                st.leader_online = True
                st.last_message = "收到主臂，准备接管"
            elif line.startswith("ACTIVE "):
                st.phase = "active"
                st.leader_online = True
                st.last_message = "跟随已激活"
            elif line.startswith("ALIGN "):
                st.phase = "aligning"
                st.leader_online = True
                m = _ERR_DEG_RE.search(line)
                ms = _SPEED_PCT_RE.search(line)
                spd = f"{ms.group(1)}%" if ms else "30%"
                if m:
                    st.align_error_deg = round(float(m.group(1)), 1)
                    st.last_message = f"{spd} 平滑对齐 ({st.align_error_deg:.1f}°)"
                else:
                    st.last_message = f"{spd} 平滑对齐中"
            elif line.startswith("HIGH_FOLLOW "):
                st.phase = "high_follow"
                st.leader_online = True
                m = _ERR_DEG_RE.search(line)
                if m:
                    st.align_error_deg = round(float(m.group(1)), 1)
                st.last_message = "高跟随接管中 (0xAD)"
            elif line.startswith("HOLD "):
                st.phase = "hold"
                st.leader_online = True
                st.last_message = "主臂静止，保持位姿"
            elif line.startswith("RESUME "):
                st.phase = "high_follow" if self._high_follow else "active"
                st.leader_online = True
                st.last_message = "已恢复跟随"
            elif line.startswith("GRIPPER "):
                st.gripper_forwarding = True
                st.leader_online = True
            elif line.startswith("STOP:"):
                detail = line.split(":", 1)[1].strip()
                if self._stopping:
                    st.phase = "idle"
                    st.last_message = "已停止"
                else:
                    st.phase = "error"
                    if "heartbeat timed out" in detail:
                        reason = f"{side_cn}主臂心跳超时（>0.6s），已自动停止遥操"
                    elif "fault" in detail:
                        reason = f"{side_cn}从臂报告驱动故障：{detail}"
                    elif "not enabled" in detail:
                        reason = f"{side_cn}从臂未处于 CAN 使能状态：{detail}"
                    else:
                        reason = f"{side_cn}遥操停止：{detail}"
                    st.last_message = reason
                    self._last_error = reason
                    if self._unexpected_exit_reason is None:
                        self._unexpected_exit_reason = reason

    # --- Telemetry snapshot ---

    def get_state(self) -> TeleopState:
        now = time.monotonic()
        with self._lock:
            left = self._arm_states["left"].model_copy(deep=True)
            right = self._arm_states["right"].model_copy(deep=True)

            if not self._active:
                for side, arm_st in (("left", left), ("right", right)):
                    rx_ts = self._mon_last_rx[side]
                    online = rx_ts > 0.0 and (now - rx_ts) <= self.leader_timeout_s
                    arm_st.leader_online = online
                    if online:
                        cutoff = now - 1.5
                        recent = [t for t in self._mon_pkt_times[side] if t >= cutoff]
                        arm_st.leader_hz = round(len(recent) / 1.5, 1)
                    else:
                        arm_st.leader_hz = 0.0
                leader_online = left.leader_online or right.leader_online
                summary = (
                    "控制台控制 · 主臂在线就绪"
                    if (left.leader_online and right.leader_online)
                    else ("控制台控制 · 单侧主臂在线" if leader_online else "控制台控制")
                )
            else:
                leader_online = left.leader_online or right.leader_online
                phases = {self._arm_states[s].phase for s in self._active_sides}
                if phases == {"high_follow"}:
                    summary = "主臂遥操 · 双臂高跟随中"
                elif "aligning" in phases:
                    summary = "主臂遥操 · 慢速对齐中"
                elif "high_follow" in phases or "active" in phases:
                    summary = "主臂遥操 · 跟随接管中"
                elif "hold" in phases:
                    summary = "主臂遥操 · 原地保持"
                elif "ready" in phases:
                    summary = "主臂遥操 · 轻动主臂触发接管"
                else:
                    summary = "主臂遥操 · 启动中"

            return TeleopState(
                active=self._active,
                control_source="teleop" if self._active else "console",
                leader_host=self._active_leader_host,
                high_follow=self._high_follow,
                slow_align=self._slow_align,
                leader_online=leader_online,
                left=left,
                right=right,
                last_error=self._last_error,
                summary=summary,
            )
