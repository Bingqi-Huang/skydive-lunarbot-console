#!/usr/bin/env python3
"""Scheme B auto-rezero supervisor for dual IDS850PRO lift columns on lunarbot-mini-pc.

Architecture:
- Pure Python 3.10+ state machine (``AutoRezeroSupervisor``) with zero ROS dependencies,
  fully unit-testable on macOS / CI without ``rclpy``.
- Lazy ``rclpy`` ROS 2 node wrapper supporting three CLI modes:
    * ``--daemon`` (default, systemd): continuously monitors ``/lift/{left,right}/ids850pro``
      and triggers ``rezero`` whenever an axis comes online with ``init_state=False``
      (both on boot and after mid-session power-cycle / USB serial reconnect).
    * ``--once``: triggers/waits until both columns reach ``init_state=True`` or timeout,
      exiting ``0`` when ready and ``1`` on timeout/error.
    * ``--status``: inspects live status of both columns and prints human-readable or
      ``--json`` summary.
"""

from __future__ import annotations

import argparse
import json
import logging
import signal
import sys
import threading
import time
from dataclasses import dataclass
from typing import Any

logger = logging.getLogger("lunarbot.lift_auto_rezero")

FAULT_FIELDS: tuple[tuple[str, str], ...] = (
    ("overflow_i", "过流"),
    ("overflow_v", "过压"),
    ("encode_err", "编码器故障"),
    ("pos_bias_over", "位置超差"),
    ("under_vol", "欠压"),
    ("over_load", "过载"),
    ("fps_error", "通信帧率异常"),
)


def _field(msg: Any, name: str, default: Any = None) -> Any:
    if isinstance(msg, dict):
        return msg.get(name, default)
    return getattr(msg, name, default)


def _has_field(msg: Any, name: str) -> bool:
    if isinstance(msg, dict):
        return name in msg and msg[name] is not None
    return getattr(msg, name, None) is not None


def _is_axis_moving(msg: Any, run_state: bool) -> bool:
    """Detect physical lift motion from real IDS850PRO telemetry.

    On IDS850PRO hardware, ``run_state`` is status register bit 0 (servo drive
    enabled/energized), which remains ``True`` even while stationary at 0 rpm.
    When real speed feedback (``motor_speed`` / ``back_speed``) is present, use
    non-zero speed instead of ``run_state``. Fall back to ``run_state`` only for
    simplified synthetic payloads that omit speed fields.
    """
    if _has_field(msg, "motor_speed") or _has_field(msg, "back_speed"):
        try:
            ms = abs(float(_field(msg, "motor_speed", 0) or 0))
        except (TypeError, ValueError):
            ms = 0.0
        try:
            bs = abs(float(_field(msg, "back_speed", 0) or 0))
        except (TypeError, ValueError):
            bs = 0.0
        return ms > 0.0 or bs > 0.0
    return bool(run_state)


def _extract_faults(msg: Any) -> tuple[bool, str]:
    active: list[str] = []
    for attr, label in FAULT_FIELDS:
        val = _field(msg, attr, False)
        if attr == "fps_error":
            # In ids850pro_rs232, integer `fps_error` is a lifetime cumulative counter (`axis.errors`)
            # that never resets after recovery; real link loss is already reported via `/online`.
            # Only treat an explicit boolean `True` (legacy driver / fault test) as an active fault.
            is_fault = isinstance(val, bool) and val
        else:
            is_fault = bool(val)
        if is_fault:
            active.append(label)
    return bool(active), "、".join(active)


@dataclass
class AxisMonitor:
    """Per-column supervisor state tracked by AutoRezeroSupervisor."""

    side: str
    online: bool = False
    seen_online: bool = False
    seen_state: bool = False
    init_state: bool = False
    run_state: bool = False
    moving: bool = False
    reach_target_pos: bool = False
    stop_flag: bool = False
    back_height_mm: int = 0
    target_height_mm: int = 0
    fault: bool = False
    fault_text: str = ""
    homing_result: str = ""
    rezero_in_flight: bool = False
    manual_stop_latched: bool = False
    online_since_mono: float = 0.0
    last_trigger_mono: float = -1e9
    last_failure_mono: float = -1e9
    consecutive_failures: int = 0
    rezero_count: int = 0

    def to_dict(self) -> dict[str, Any]:
        return {
            "side": self.side,
            "online": self.online,
            "seen_online": self.seen_online,
            "seen_state": self.seen_state,
            "init_state": self.init_state,
            "run_state": self.run_state,
            "moving": self.moving,
            "reach_target_pos": self.reach_target_pos,
            "stop_flag": self.stop_flag,
            "back_height_mm": self.back_height_mm,
            "target_height_mm": self.target_height_mm,
            "fault": self.fault,
            "fault_text": self.fault_text,
            "homing_result": self.homing_result,
            "rezero_in_flight": self.rezero_in_flight,
            "manual_stop_latched": self.manual_stop_latched,
            "consecutive_failures": self.consecutive_failures,
            "rezero_count": self.rezero_count,
        }


class AutoRezeroSupervisor:
    """Pure-Python Scheme B auto-rezero state machine for dual independent lift columns."""

    def __init__(
        self,
        *,
        sides: tuple[str, ...] = ("left", "right"),
        retry_cooldown_s: float = 15.0,
        inflight_timeout_s: float = 90.0,
        max_consecutive_failures: int = 3,
        online_settle_s: float = 1.0,
    ) -> None:
        self.sides = tuple(sides)
        self.retry_cooldown_s = max(0.0, float(retry_cooldown_s))
        self.inflight_timeout_s = max(1.0, float(inflight_timeout_s))
        self.max_consecutive_failures = max(1, int(max_consecutive_failures))
        self.online_settle_s = max(0.0, float(online_settle_s))
        self._lock = threading.RLock()
        self.axes: dict[str, AxisMonitor] = {side: AxisMonitor(side=side) for side in self.sides}

    def on_online(self, side: str, online: bool, now: float | None = None) -> None:
        if side not in self.axes:
            return
        ts = time.monotonic() if now is None else float(now)
        with self._lock:
            ax = self.axes[side]
            was_online = ax.online
            ax.seen_online = True
            ax.online = bool(online)
            if not ax.online:
                # Serial disconnect / power loss clears stale init & failure cap so reconnect rezeros cleanly,
                # while intentionally preserving manual_stop_latched so an operator-cancelled column never
                # unexpectedly drops down after a transient USB-serial disconnect/reconnect.
                ax.rezero_in_flight = False
                ax.seen_state = False
                ax.init_state = False
                ax.run_state = False
                ax.moving = False
                ax.stop_flag = False
                ax.homing_result = ""
                ax.consecutive_failures = 0
                ax.last_failure_mono = -1e9
                ax.last_trigger_mono = -1e9
            elif not was_online:
                ax.online_since_mono = ts
                ax.consecutive_failures = 0

    def on_motor_state(self, side: str, msg: Any, now: float | None = None) -> None:
        if side not in self.axes:
            return
        _ = time.monotonic() if now is None else float(now)
        init_state = bool(_field(msg, "init_state", False))
        run_state = bool(_field(msg, "run_state", False))
        moving = _is_axis_moving(msg, run_state)
        reach = bool(_field(msg, "reach_target_pos", not moving))
        stop_flag = bool(_field(msg, "stop_flag", False))
        back_h = int(round(float(_field(msg, "back_height", 0) or 0)))
        target_h = int(round(float(_field(msg, "target_height", back_h) or 0)))
        has_fault, fault_text = _extract_faults(msg)

        with self._lock:
            ax = self.axes[side]
            ax.seen_state = True
            ax.init_state = init_state
            ax.run_state = run_state
            ax.moving = moving
            ax.reach_target_pos = reach
            ax.stop_flag = stop_flag
            ax.back_height_mm = back_h
            ax.target_height_mm = target_h
            ax.fault = has_fault
            ax.fault_text = fault_text
            if ax.stop_flag:
                # Hardware stop / operator cancel latches auto-rezero until explicitly cleared or re-initialized
                ax.manual_stop_latched = True
                ax.rezero_in_flight = False
            if ax.init_state:
                ax.rezero_in_flight = False
                ax.manual_stop_latched = False
                ax.consecutive_failures = 0

    def on_homing_result(self, side: str, text: str, now: float | None = None) -> None:
        if side not in self.axes:
            return
        ts = time.monotonic() if now is None else float(now)
        clean = str(text or "").strip()
        low = clean.lower()

        with self._lock:
            ax = self.axes[side]
            ax.homing_result = clean
            if "rezero running" in low:
                ax.rezero_in_flight = True
            elif "rezero completed" in low:
                ax.rezero_in_flight = False
                ax.manual_stop_latched = False
                ax.consecutive_failures = 0
            elif "rezero cancelled" in low or "cancel" in low or "stop" in low or "急停" in low:
                # Explicit cancellation / stop must stay latched and never auto-retry after cooldown.
                ax.manual_stop_latched = True
                ax.rezero_in_flight = False
                ax.last_failure_mono = ts
            elif "rezero failed" in low:
                # Ignore stale TRANSIENT_LOCAL failure messages latched before any active homing cycle.
                if ax.rezero_in_flight:
                    ax.rezero_in_flight = False
                    ax.consecutive_failures += 1
                    ax.last_failure_mono = ts

    def on_rezero_rpc_result(
        self,
        side: str,
        success: bool,
        message: str = "",
        now: float | None = None,
    ) -> None:
        if side not in self.axes:
            return
        ts = time.monotonic() if now is None else float(now)
        with self._lock:
            ax = self.axes[side]
            if not success:
                ax.rezero_in_flight = False
                ax.consecutive_failures += 1
                ax.last_failure_mono = ts
                if message:
                    ax.homing_result = f"rezero rpc failed: {message}"
            else:
                if ax.init_state:
                    ax.rezero_in_flight = False
                    ax.consecutive_failures = 0

    def clear_manual_stop(self, side: str | None = None) -> None:
        """Explicitly clear manual-stop latch so auto-rezero may resume if uninitialized."""
        with self._lock:
            targets = self.sides if side is None else ((side,) if side in self.axes else ())
            for s in targets:
                self.axes[s].manual_stop_latched = False

    def poll(self, now: float | None = None) -> list[str]:
        """Evaluate state machine and return sides that must trigger /rezero now."""
        ts = time.monotonic() if now is None else float(now)
        to_trigger: list[str] = []

        with self._lock:
            for side in self.sides:
                ax = self.axes[side]

                if ax.rezero_in_flight and (ts - ax.last_trigger_mono) >= self.inflight_timeout_s:
                    ax.rezero_in_flight = False
                    ax.consecutive_failures += 1
                    ax.last_failure_mono = ts
                    ax.homing_result = "rezero failed: supervisor timeout"

                if not ax.online or not ax.seen_state:
                    continue
                if ax.init_state:
                    continue
                if ax.stop_flag or ax.manual_stop_latched:
                    continue
                if ax.rezero_in_flight or ax.moving or ax.fault:
                    continue
                if "rezero running" in ax.homing_result.lower():
                    continue
                if (ts - ax.online_since_mono) < self.online_settle_s:
                    continue
                if ax.consecutive_failures >= self.max_consecutive_failures:
                    continue
                if (ts - ax.last_failure_mono) < self.retry_cooldown_s:
                    continue
                if (ts - ax.last_trigger_mono) < self.retry_cooldown_s:
                    continue

                ax.rezero_in_flight = True
                ax.last_trigger_mono = ts
                ax.rezero_count += 1
                to_trigger.append(side)

        return to_trigger

    def all_ready(self) -> bool:
        with self._lock:
            return all(
                ax.online and ax.seen_state and ax.init_state and not ax.fault
                for ax in self.axes.values()
            )

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return {
                "all_ready": self.all_ready(),
                "axes": {side: ax.to_dict() for side, ax in self.axes.items()},
            }


def _import_ros2_deps() -> dict[str, Any]:
    try:
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
        from std_msgs.msg import Bool, String
        from std_srvs.srv import Trigger
    except ImportError as exc:
        raise RuntimeError(
            f"ROS 2 Python (rclpy) unavailable: {exc}. "
            "Source /opt/ros/humble/setup.bash and run with system /usr/bin/python3."
        ) from exc

    try:
        from lifting_msg_pkg.msg import LiftMotorMsg  # type: ignore
    except ImportError:
        try:
            from bt_task_msgs.msg import LiftMotorMsg  # type: ignore
        except ImportError as exc:
            raise RuntimeError(
                "Neither lifting_msg_pkg nor bt_task_msgs could be imported. "
                "Source ~/agilex_ws/install/setup.bash and ~/ids850pro_ws/install/local_setup.bash."
            ) from exc

    return {
        "rclpy": rclpy,
        "SingleThreadedExecutor": SingleThreadedExecutor,
        "Node": Node,
        "QoSDurabilityPolicy": QoSDurabilityPolicy,
        "QoSHistoryPolicy": QoSHistoryPolicy,
        "QoSProfile": QoSProfile,
        "QoSReliabilityPolicy": QoSReliabilityPolicy,
        "Bool": Bool,
        "String": String,
        "Trigger": Trigger,
        "LiftMotorMsg": LiftMotorMsg,
    }


def _format_human_status(snap: dict[str, Any]) -> str:
    lines = [f"Lift columns ready: {'YES' if snap['all_ready'] else 'NO'}"]
    for side, ax in snap["axes"].items():
        if not ax["online"]:
            state_str = "OFFLINE"
        elif ax["fault"]:
            state_str = f"FAULT ({ax['fault_text']})"
        elif ax["init_state"]:
            state_str = "READY"
        elif ax.get("manual_stop_latched"):
            state_str = "STOP_LATCHED"
        elif ax["rezero_in_flight"] or "rezero running" in str(ax["homing_result"]).lower():
            state_str = "REZEROING"
        else:
            state_str = "NEEDS_REZERO"
        line = (
            f"  - {side:5s}: {state_str:14s} | height={ax['back_height_mm']} mm "
            f"(target={ax['target_height_mm']} mm) | init={ax['init_state']} | run={ax['run_state']}"
        )
        if ax["homing_result"]:
            line += f" | homing='{ax['homing_result']}'"
        lines.append(line)
    return "\n".join(lines)


def run_ros2_supervisor(
    *,
    mode: str,
    left_ns: str = "/lift/left/ids850pro",
    right_ns: str = "/lift/right/ids850pro",
    retry_cooldown_s: float = 15.0,
    inflight_timeout_s: float = 90.0,
    max_consecutive_failures: int = 3,
    online_settle_s: float = 1.0,
    once_timeout_s: float = 120.0,
    status_wait_s: float = 2.5,
    output_json: bool = False,
) -> int:
    """Run AutoRezeroSupervisor attached to live ROS 2 Humble lift nodes."""
    ros = _import_ros2_deps()
    rclpy = ros["rclpy"]

    namespaces = {
        "left": left_ns.rstrip("/"),
        "right": right_ns.rstrip("/"),
    }
    supervisor = AutoRezeroSupervisor(
        sides=("left", "right"),
        retry_cooldown_s=retry_cooldown_s,
        inflight_timeout_s=inflight_timeout_s,
        max_consecutive_failures=max_consecutive_failures,
        online_settle_s=online_settle_s,
    )

    if not rclpy.ok():
        rclpy.init(args=None)

    node_name = f"lunarbot_lift_auto_rezero_{mode}"
    node = ros["Node"](node_name)
    homing_qos = ros["QoSProfile"](
        reliability=ros["QoSReliabilityPolicy"].RELIABLE,
        durability=ros["QoSDurabilityPolicy"].TRANSIENT_LOCAL,
        history=ros["QoSHistoryPolicy"].KEEP_LAST,
        depth=1,
    )

    rezero_clients: dict[str, Any] = {}
    for side, ns in namespaces.items():
        node.create_subscription(
            ros["Bool"],
            f"{ns}/online",
            lambda msg, s=side: supervisor.on_online(s, bool(msg.data)),
            10,
        )
        node.create_subscription(
            ros["LiftMotorMsg"],
            f"{ns}/LiftMotorStatePub",
            lambda msg, s=side: supervisor.on_motor_state(s, msg),
            10,
        )
        node.create_subscription(
            ros["String"],
            f"{ns}/homing_result",
            lambda msg, s=side: supervisor.on_homing_result(s, str(msg.data)),
            homing_qos,
        )
        if mode != "status":
            rezero_clients[side] = node.create_client(ros["Trigger"], f"{ns}/rezero")

    executor = ros["SingleThreadedExecutor"]()
    executor.add_node(node)
    stop_evt = threading.Event()

    def _on_signal(_signum: int, _frame: Any) -> None:
        stop_evt.set()

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    def _spin() -> None:
        while not stop_evt.is_set() and rclpy.ok():
            try:
                executor.spin_once(timeout_sec=0.05)
            except Exception as exc:
                logger.warning("ROS 2 spin error: %s", exc)
                time.sleep(0.05)

    spin_thread = threading.Thread(target=_spin, name="lift-auto-rezero-spin", daemon=True)
    spin_thread.start()

    def _trigger_axis_async(side: str) -> None:
        client = rezero_clients[side]
        ns = namespaces[side]
        logger.info("Triggering Scheme B auto-rezero on %s (%s/rezero)", side, ns)
        if not client.service_is_ready() and not client.wait_for_service(timeout_sec=5.0):
            logger.warning("Rezero service unavailable for %s (%s/rezero)", side, ns)
            supervisor.on_rezero_rpc_result(side, False, "service unavailable")
            return
        try:
            fut = client.call_async(ros["Trigger"].Request())
            done = threading.Event()
            fut.add_done_callback(lambda _f: done.set())
            if fut.done():
                done.set()
            if not done.wait(timeout=min(30.0, inflight_timeout_s)):
                logger.warning("Rezero service call timed out for %s", side)
                supervisor.on_rezero_rpc_result(side, False, "rpc timeout")
                return
            resp = fut.result()
            ok = bool(getattr(resp, "success", False))
            msg = str(getattr(resp, "message", "") or "")
            if ok:
                logger.info("Rezero accepted on %s: %s", side, msg)
            else:
                logger.warning("Rezero rejected on %s: %s", side, msg)
            supervisor.on_rezero_rpc_result(side, ok, msg)
        except Exception as exc:
            logger.warning("Rezero RPC exception on %s: %s", side, exc)
            supervisor.on_rezero_rpc_result(side, False, str(exc))

    exit_code = 0
    try:
        if mode == "status":
            deadline = time.monotonic() + max(0.5, float(status_wait_s))
            while not stop_evt.is_set() and time.monotonic() < deadline:
                snap = supervisor.snapshot()
                if all(ax["seen_online"] and ax["seen_state"] for ax in snap["axes"].values()):
                    break
                time.sleep(0.05)
            snap = supervisor.snapshot()
            if output_json:
                print(json.dumps(snap, ensure_ascii=False, indent=2))
            else:
                print(_format_human_status(snap))
            exit_code = 0
        elif mode == "once":
            logger.info("Scheme B auto-rezero (--once) waiting up to %.1fs for both columns", once_timeout_s)
            deadline = time.monotonic() + max(5.0, float(once_timeout_s))
            while not stop_evt.is_set():
                if supervisor.all_ready():
                    logger.info("Both lift columns initialized and ready.")
                    exit_code = 0
                    break
                if time.monotonic() >= deadline:
                    logger.error("Timed out waiting for dual lift columns to initialize: %s", supervisor.snapshot())
                    exit_code = 1
                    break
                for side in supervisor.poll():
                    threading.Thread(
                        target=_trigger_axis_async,
                        args=(side,),
                        name=f"rezero-{side}",
                        daemon=True,
                    ).start()
                time.sleep(0.5)
        else:  # daemon
            logger.info(
                "Scheme B auto-rezero daemon started (left=%s, right=%s, cooldown=%.1fs, max_failures=%d)",
                namespaces["left"],
                namespaces["right"],
                retry_cooldown_s,
                max_consecutive_failures,
            )
            while not stop_evt.is_set() and rclpy.ok():
                for side in supervisor.poll():
                    threading.Thread(
                        target=_trigger_axis_async,
                        args=(side,),
                        name=f"rezero-{side}",
                        daemon=True,
                    ).start()
                time.sleep(0.5)
    finally:
        stop_evt.set()
        if spin_thread.is_alive():
            spin_thread.join(timeout=1.5)
        try:
            executor.remove_node(node)
        except Exception:
            pass
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass

    return exit_code


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Scheme B auto-rezero supervisor for LunarBot dual IDS850PRO lift columns."
    )
    mode_group = parser.add_mutually_exclusive_group()
    mode_group.add_argument(
        "--daemon",
        action="store_true",
        help="Run continuously and rezero any column that comes online uninitialized (default).",
    )
    mode_group.add_argument(
        "--once",
        action="store_true",
        help="Trigger/wait until both columns reach init_state=True, then exit 0 (or 1 on timeout).",
    )
    mode_group.add_argument(
        "--status",
        action="store_true",
        help="Query live online/init/height/fault status for both columns and exit.",
    )
    parser.add_argument("--left-ns", default="/lift/left/ids850pro", help="Left column ROS 2 namespace.")
    parser.add_argument("--right-ns", default="/lift/right/ids850pro", help="Right column ROS 2 namespace.")
    parser.add_argument("--cooldown", type=float, default=15.0, help="Retry cooldown seconds after failure.")
    parser.add_argument("--inflight-timeout", type=float, default=90.0, help="Max seconds for a single rezero.")
    parser.add_argument("--max-failures", type=int, default=3, help="Max consecutive failures before pausing.")
    parser.add_argument("--settle", type=float, default=1.0, help="Seconds to settle after online=True.")
    parser.add_argument("--timeout", type=float, default=120.0, help="Timeout seconds for --once mode.")
    parser.add_argument("--status-wait", type=float, default=2.5, help="Max seconds to collect topics for --status.")
    parser.add_argument("--json", action="store_true", help="Emit JSON output in --status mode.")
    parser.add_argument("--log-level", default="INFO", help="Logging level (DEBUG, INFO, WARNING, ERROR).")
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)

    logging.basicConfig(
        level=getattr(logging, str(args.log_level).upper(), logging.INFO),
        format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    )

    if args.status:
        mode = "status"
    elif args.once:
        mode = "once"
    else:
        mode = "daemon"

    return run_ros2_supervisor(
        mode=mode,
        left_ns=args.left_ns,
        right_ns=args.right_ns,
        retry_cooldown_s=args.cooldown,
        inflight_timeout_s=args.inflight_timeout,
        max_consecutive_failures=args.max_failures,
        online_settle_s=args.settle,
        once_timeout_s=args.timeout,
        status_wait_s=args.status_wait,
        output_json=bool(args.json),
    )


if __name__ == "__main__":
    sys.exit(main())
