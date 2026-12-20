"""Dual IDS850PRO lift-column adapter supporting ROS 2 services, legacy topic, and noop modes.

Supported ``lift.driver`` values:
- ``ids850pro_ros2`` (default): Independent left/right IDS850PRO columns over ROS 2 Humble
  (``/lift/left/ids850pro`` and ``/lift/right/ids850pro``), subscribing to ``online``,
  ``LiftMotorStatePub``, and ``homing_result``, and calling ``LiftingMotorService`` (``mode=0``),
  ``rezero``, and ``stop``.
- ``ros_topic``: Legacy single ``Float64`` height topic via ``RosNavAdapter``.
- ``noop``: In-memory dual-column software mirror without hardware I/O.

All ``rclpy`` and ROS message imports happen lazily inside ``connect()`` so macOS dev & pytest
environments remain 100% ROS-free.
"""

from __future__ import annotations

import logging
import threading
import time
from typing import Any, Literal, Protocol

from shared.protocol import LiftAxisState, LiftState

logger = logging.getLogger("robot_portal.lift_adapter")

LiftSide = Literal["both", "left", "right"]

SUPPORTED_LIFT_DRIVERS = {"ids850pro_ros2", "ros_topic", "noop"}

SIDE_LABELS: dict[str, str] = {
    "both": "双升降柱",
    "left": "左升降柱",
    "right": "右升降柱",
}

LIFT_FAULT_FIELDS: tuple[tuple[str, str], ...] = (
    ("overflow_i", "过流"),
    ("overflow_v", "过压"),
    ("encode_err", "编码器故障"),
    ("pos_bias_over", "位置超差"),
    ("under_vol", "欠压"),
    ("over_load", "过载"),
    ("fps_error", "通信帧率异常"),
)

MOVE_STATE_MESSAGES: dict[int, str] = {
    1: "已接受运动指令",
    -1: "模式无效或运动已禁用",
    -2: "目标高度超出行程范围 (0–690 mm)",
    -3: "未初始化（未回零），请先执行回零",
    -4: "升降柱正忙（运行或回零中）",
    -9: "串口通信或驱动器故障",
}


class LiftRpcTransport(Protocol):
    """Injectable RPC transport abstraction for IDS850PRO ROS 2 service calls."""

    def connect(self) -> None: ...

    def close(self) -> None: ...

    def move_to(self, sides: tuple[str, ...], val_mm: int, mode: int) -> dict[str, tuple[int | None, str]]: ...

    def rezero(self, sides: tuple[str, ...]) -> dict[str, tuple[bool, str]]: ...

    def stop(self, sides: tuple[str, ...]) -> dict[str, tuple[bool, str]]: ...


def _field(msg: Any, name: str, default: Any = None) -> Any:
    if isinstance(msg, dict):
        return msg.get(name, default)
    return getattr(msg, name, default)


def _has_field(msg: Any, name: str) -> bool:
    if isinstance(msg, dict):
        return name in msg and msg[name] is not None
    return getattr(msg, name, None) is not None


def _is_axis_moving(msg: Any, run_state: bool) -> bool:
    """Detect physical lift motion from IDS850PRO LiftMotorMsg or dict.

    On real IDS850PRO drives, ``run_state`` is status bit 0 (servo drive energized),
    which stays ``True`` while stationary at 0 rpm. Prefer ``motor_speed`` / ``back_speed``
    whenever present, falling back to ``run_state`` only for simplified payloads.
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


def extract_lift_faults(msg: Any) -> tuple[bool, str]:
    """Extract aggregated hardware fault flag and Chinese summary from LiftMotorMsg or dict.

    Per ``lifting_ctrl_service_node_850pro.py`` (IDS850PRO driver), integer ``fps_error <= 1``
    is normal transient RS-232 jitter (e.g. during rezero register writes); only ``fps_error > 1``
    (or an explicit boolean ``True``) indicates a communication/offline fault.
    """
    active: list[str] = []
    for attr, label in LIFT_FAULT_FIELDS:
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


def format_move_state_code(code: int | None, detail: str = "") -> tuple[bool, str]:
    """Map IDS850PRO LiftingMotorService response state code to (ok, Chinese message)."""
    if code == 1:
        return True, MOVE_STATE_MESSAGES[1]
    if code is None:
        return False, detail or "服务未响应或调用超时"
    msg = MOVE_STATE_MESSAGES.get(int(code), f"驱动返回异常状态码 ({code})")
    if detail:
        return False, f"{msg} ({detail})"
    return False, msg


def _resolve_sides(side: LiftSide) -> tuple[str, ...]:
    if side == "both":
        return ("left", "right")
    if side in ("left", "right"):
        return (side,)
    raise ValueError(f"Unsupported lift side: {side!r} (expected 'both', 'left', or 'right')")


class _Ros2LiftTransport:
    """Thread-safe ROS 2 service caller backed by a dedicated spinning SingleThreadedExecutor."""

    def __init__(
        self,
        *,
        namespaces: dict[str, str],
        timeout_s: float,
        on_online: Any,
        on_motor_state: Any,
        on_homing_result: Any,
    ) -> None:
        self._namespaces = dict(namespaces)
        self._timeout_s = max(0.5, float(timeout_s))
        self._on_online = on_online
        self._on_motor_state = on_motor_state
        self._on_homing_result = on_homing_result

        self._node: Any = None
        self._executor: Any = None
        self._spin_thread: threading.Thread | None = None
        self._stop_evt = threading.Event()
        self._move_clients: dict[str, Any] = {}
        self._rezero_clients: dict[str, Any] = {}
        self._stop_clients: dict[str, Any] = {}
        self._lift_srv_cls: Any = None
        self._trigger_srv_cls: Any = None

    def connect(self) -> None:
        try:
            import rclpy
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.node import Node
            from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
            from std_msgs.msg import Bool, String
            from std_srvs.srv import Trigger
        except ImportError as exc:
            raise RuntimeError(
                f"lift.driver='ids850pro_ros2' requires ROS 2 Python (rclpy): {exc}. "
                "Source /opt/ros/humble/setup.bash & ~/ids850pro_ws/install/local_setup.bash, "
                "or set LUNARBOT_LIFT_DRIVER=noop."
            ) from exc

        try:
            from lifting_msg_pkg.msg import LiftMotorMsg  # type: ignore
            from lifting_msg_pkg.srv import LiftMotorSrv  # type: ignore
        except ImportError:
            try:
                from bt_task_msgs.msg import LiftMotorMsg  # type: ignore
                from bt_task_msgs.srv import LiftMotorSrv  # type: ignore
            except ImportError as exc:
                raise RuntimeError(
                    "Neither `lifting_msg_pkg` nor `bt_task_msgs` could be imported. "
                    "Please source ~/agilex_ws/install/setup.bash and ~/ids850pro_ws/install/local_setup.bash."
                ) from exc

        if not rclpy.ok():
            rclpy.init(args=None)

        node = Node("skydive_lift_adapter")
        homing_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self._lift_srv_cls = LiftMotorSrv
        self._trigger_srv_cls = Trigger

        for side in ("left", "right"):
            ns = self._namespaces[side]
            node.create_subscription(
                Bool,
                f"{ns}/online",
                lambda m, s=side: self._on_online(s, bool(m.data)),
                10,
            )
            node.create_subscription(
                LiftMotorMsg,
                f"{ns}/LiftMotorStatePub",
                lambda m, s=side: self._on_motor_state(s, m),
                10,
            )
            node.create_subscription(
                String,
                f"{ns}/homing_result",
                lambda m, s=side: self._on_homing_result(s, str(m.data)),
                homing_qos,
            )
            self._move_clients[side] = node.create_client(LiftMotorSrv, f"{ns}/LiftingMotorService")
            self._rezero_clients[side] = node.create_client(Trigger, f"{ns}/rezero")
            self._stop_clients[side] = node.create_client(Trigger, f"{ns}/stop")

        executor = SingleThreadedExecutor()
        executor.add_node(node)
        self._node = node
        self._executor = executor
        self._stop_evt.clear()

        def _spin() -> None:
            while not self._stop_evt.is_set() and rclpy.ok():
                try:
                    executor.spin_once(timeout_sec=0.05)
                except Exception as exc:
                    logger.warning("Lift ROS 2 spin error: %s", exc)
                    time.sleep(0.05)

        self._spin_thread = threading.Thread(target=_spin, name="ros2-lift-spin", daemon=True)
        self._spin_thread.start()
        logger.info("Connected _Ros2LiftTransport for namespaces=%s", self._namespaces)

    def close(self) -> None:
        self._stop_evt.set()
        if self._spin_thread is not None and self._spin_thread.is_alive():
            self._spin_thread.join(timeout=1.5)
        self._spin_thread = None

        if self._executor is not None and self._node is not None:
            try:
                self._executor.remove_node(self._node)
            except Exception:
                pass
        if self._node is not None:
            try:
                self._node.destroy_node()
            except Exception as exc:
                logger.warning("Error destroying lift ROS 2 node: %s", exc)
        self._executor = None
        self._node = None
        self._move_clients.clear()
        self._rezero_clients.clear()
        self._stop_clients.clear()

    def _call_concurrent(
        self,
        clients: dict[str, Any],
        sides: tuple[str, ...],
        make_request: Any,
        timeout_s: float | None = None,
    ) -> dict[str, tuple[Any | None, str]]:
        wait_limit = max(0.5, float(timeout_s if timeout_s is not None else self._timeout_s))
        ready_deadline = time.monotonic() + min(1.0, wait_limit)
        futures: dict[str, tuple[Any, threading.Event]] = {}
        results: dict[str, tuple[Any | None, str]] = {}

        for side in sides:
            client = clients.get(side)
            if client is None:
                results[side] = (None, "服务客户端未初始化")
                continue
            rem_ready = max(0.05, ready_deadline - time.monotonic())
            if not client.service_is_ready() and not client.wait_for_service(timeout_sec=rem_ready):
                results[side] = (None, "ROS 2 服务不可用")
                continue
            try:
                req = make_request()
                fut = client.call_async(req)
                evt = threading.Event()
                fut.add_done_callback(lambda _f, e=evt: e.set())
                if fut.done():
                    evt.set()
                futures[side] = (fut, evt)
            except Exception as exc:
                results[side] = (None, f"发送服务请求失败: {exc}")

        rpc_deadline = time.monotonic() + wait_limit
        for side, (fut, evt) in futures.items():
            rem = max(0.0, rpc_deadline - time.monotonic())
            if not evt.wait(timeout=rem):
                results[side] = (None, "服务调用超时")
                continue
            try:
                resp = fut.result()
                results[side] = (resp, "")
            except Exception as exc:
                results[side] = (None, f"服务返回异常: {exc}")

        return results

    def move_to(self, sides: tuple[str, ...], val_mm: int, mode: int) -> dict[str, tuple[int | None, str]]:
        def _req() -> Any:
            req = self._lift_srv_cls.Request()
            req.val = int(val_mm)
            req.mode = int(mode)
            return req

        raw = self._call_concurrent(self._move_clients, sides, _req)
        out: dict[str, tuple[int | None, str]] = {}
        for side in sides:
            resp, err = raw.get(side, (None, "无响应"))
            if resp is None:
                out[side] = (None, err)
            else:
                out[side] = (int(getattr(resp, "state", -9)), "")
        return out

    def rezero(self, sides: tuple[str, ...]) -> dict[str, tuple[bool, str]]:
        raw = self._call_concurrent(self._rezero_clients, sides, lambda: self._trigger_srv_cls.Request())
        out: dict[str, tuple[bool, str]] = {}
        for side in sides:
            resp, err = raw.get(side, (None, "无响应"))
            if resp is None:
                out[side] = (False, err)
            else:
                out[side] = (bool(getattr(resp, "success", False)), str(getattr(resp, "message", "") or ""))
        return out

    def stop(self, sides: tuple[str, ...]) -> dict[str, tuple[bool, str]]:
        raw = self._call_concurrent(
            self._stop_clients,
            sides,
            lambda: self._trigger_srv_cls.Request(),
            timeout_s=min(2.0, self._timeout_s),
        )
        out: dict[str, tuple[bool, str]] = {}
        for side in sides:
            resp, err = raw.get(side, (None, "无响应"))
            if resp is None:
                out[side] = (False, err)
            else:
                out[side] = (bool(getattr(resp, "success", False)), str(getattr(resp, "message", "") or ""))
        return out


class Ids850ProLiftAdapter:
    """Thread-safe dual IDS850PRO lift column adapter with ros_topic and noop compatibility."""

    def __init__(
        self,
        config: dict[str, Any],
        ros_adapter: Any | None = None,
        transport: LiftRpcTransport | None = None,
    ) -> None:
        self.config = config
        self._ros = ros_adapter
        self._injected_transport = transport
        self._transport: LiftRpcTransport | None = transport

        lift_cfg = config.get("lift", {})
        self.driver = str(lift_cfg.get("driver", "ids850pro_ros2")).lower()
        if self.driver not in SUPPORTED_LIFT_DRIVERS:
            raise ValueError(
                f"Unsupported lift.driver: {self.driver!r} "
                f"(expected one of {sorted(SUPPORTED_LIFT_DRIVERS)})"
            )

        self.min_m = float(lift_cfg.get("min_height_m", 0.0))
        self.max_m = float(lift_cfg.get("max_height_m", 0.69))
        self.min_mm = int(round(self.min_m * 1000.0))
        self.max_mm = int(round(self.max_m * 1000.0))
        self.service_timeout_s = float(lift_cfg.get("service_timeout_s", 3.0))
        self.namespaces: dict[str, str] = {
            "left": str(lift_cfg.get("left_namespace", "/lift/left/ids850pro")).rstrip("/"),
            "right": str(lift_cfg.get("right_namespace", "/lift/right/ids850pro")).rstrip("/"),
        }

        presets = lift_cfg.get("presets", {"travel": 0.05, "table": 0.30, "high": 0.60})
        default_h = round(max(self.min_m, min(self.max_m, float(presets.get("table", 0.30)))), 3)

        self._lock = threading.RLock()
        self._connected = False
        self._homing_result: dict[str, str] = {"left": "", "right": ""}

        if self.driver == "ids850pro_ros2":
            self._axes: dict[str, LiftAxisState] = {
                "left": LiftAxisState(
                    online=False,
                    initialized=False,
                    height_m=0.0,
                    target_m=0.0,
                    moving=False,
                    reached=False,
                    fault=False,
                    fault_text="",
                ),
                "right": LiftAxisState(
                    online=False,
                    initialized=False,
                    height_m=0.0,
                    target_m=0.0,
                    moving=False,
                    reached=False,
                    fault=False,
                    fault_text="",
                ),
            }
        else:
            self._axes = {
                "left": LiftAxisState(
                    online=True,
                    initialized=True,
                    height_m=default_h,
                    target_m=default_h,
                    moving=False,
                    reached=True,
                    fault=False,
                    fault_text="",
                ),
                "right": LiftAxisState(
                    online=True,
                    initialized=True,
                    height_m=default_h,
                    target_m=default_h,
                    moving=False,
                    reached=True,
                    fault=False,
                    fault_text="",
                ),
            }

    def connect(self) -> None:
        """Establish lift communication backend."""
        with self._lock:
            if self._connected:
                return

        if self.driver == "ids850pro_ros2":
            transport = self._injected_transport
            if transport is None:
                transport = _Ros2LiftTransport(
                    namespaces=self.namespaces,
                    timeout_s=self.service_timeout_s,
                    on_online=self.ingest_online,
                    on_motor_state=self.ingest_motor_state,
                    on_homing_result=self.ingest_homing_result,
                )
            transport.connect()
            with self._lock:
                self._transport = transport
                self._connected = True
            logger.info("Connected Ids850ProLiftAdapter using driver=ids850pro_ros2")
            return

        with self._lock:
            self._connected = True
        logger.info("Connected Ids850ProLiftAdapter using driver=%s", self.driver)

    def close(self) -> None:
        """Close lift transport cleanly without shutting down global rclpy context."""
        with self._lock:
            transport = self._transport
            self._connected = False
            if self._injected_transport is None:
                self._transport = None
        if transport is not None:
            try:
                transport.close()
            except Exception as exc:
                logger.warning("Error closing lift transport: %s", exc)

    def is_connected(self) -> bool:
        with self._lock:
            return self._connected

    # --- Thread-safe state ingestion (called by ROS 2 subscriptions or unit tests) ---

    def ingest_online(self, side: str, online: bool) -> None:
        if side not in ("left", "right"):
            return
        with self._lock:
            axis = self._axes[side]
            axis.online = bool(online)
            if not axis.online:
                axis.moving = False

    def ingest_motor_state(self, side: str, msg: Any) -> None:
        if side not in ("left", "right"):
            return
        back_mm = float(_field(msg, "back_height", 0.0) or 0.0)
        target_mm = float(_field(msg, "target_height", back_mm) or 0.0)
        init_state = bool(_field(msg, "init_state", False))
        run_state = bool(_field(msg, "run_state", False))
        moving = _is_axis_moving(msg, run_state)
        reached = bool(_field(msg, "reach_target_pos", not moving))
        has_fault, fault_text = extract_lift_faults(msg)

        with self._lock:
            axis = self._axes[side]
            axis.initialized = init_state
            axis.height_m = round(back_mm / 1000.0, 4)
            axis.target_m = round(target_mm / 1000.0, 4)
            axis.moving = moving
            axis.reached = reached
            axis.fault = has_fault
            axis.fault_text = fault_text
            if init_state and "rezero running" in self._homing_result[side].lower():
                self._homing_result[side] = "rezero completed"

    def ingest_homing_result(self, side: str, text: str) -> None:
        if side not in ("left", "right"):
            return
        clean = str(text or "").strip()
        with self._lock:
            self._homing_result[side] = clean
            low = clean.lower()
            if "rezero running" in low:
                self._axes[side].moving = True
            elif any(tok in low for tok in ("rezero completed", "rezero failed", "rezero cancelled")):
                self._axes[side].moving = False

    # --- Public query & control API ---

    def get_lift_state(self) -> LiftState:
        """Return aggregated LiftState including independent left/right axis status."""
        with self._lock:
            if self.driver == "ros_topic" and self._ros is not None:
                if hasattr(self._ros, "get_lift_height_m"):
                    h = self._ros.get_lift_height_m()
                    if h is not None:
                        clamped_h = round(max(self.min_m, min(self.max_m, float(h))), 3)
                        for s in ("left", "right"):
                            self._axes[s].height_m = clamped_h
                            self._axes[s].target_m = clamped_h
                if hasattr(self._ros, "is_connected"):
                    conn = bool(self._ros.is_connected())
                    for s in ("left", "right"):
                        self._axes[s].online = conn

            left = self._axes["left"].model_copy()
            right = self._axes["right"].model_copy()

            avg_h = round((left.height_m + right.height_m) / 2.0, 4)
            homing_running = any(
                self._axes[s].online and "rezero running" in self._homing_result[s].lower()
                for s in ("left", "right")
            )
            online = left.online and right.online
            initialized = left.initialized and right.initialized
            moving = left.moving or right.moving or homing_running
            warning = self._build_warning(left, right)

            return LiftState(
                height_m=avg_h,
                min_m=self.min_m,
                max_m=self.max_m,
                moving=moving,
                online=online,
                initialized=initialized,
                left=left,
                right=right,
                warning=warning,
            )

    def _build_warning(self, left: LiftAxisState, right: LiftAxisState) -> str | None:
        if self.driver != "ids850pro_ros2":
            if not left.online or not right.online:
                return "升降柱话题离线"
            return None

        parts: list[str] = []

        # 1. Offline checks
        if not left.online and not right.online:
            parts.append("双升降柱离线")
        elif not left.online:
            parts.append("左升降柱离线")
        elif not right.online:
            parts.append("右升降柱离线")

        # 2. Fault checks
        for side, axis in (("left", left), ("right", right)):
            if axis.fault:
                detail = axis.fault_text or "硬件故障"
                parts.append(f"{SIDE_LABELS[side]}故障: {detail}")

        # 3. Homing / uninitialized checks (only for online axes)
        online_sides = [s for s, ax in (("left", left), ("right", right)) if ax.online]
        running_sides = [s for s in online_sides if "rezero running" in self._homing_result[s].lower()]
        if running_sides:
            if len(running_sides) == 2:
                parts.append("双升降柱正在回零...")
            else:
                parts.append(f"{SIDE_LABELS[running_sides[0]]}正在回零...")
        else:
            uninit_sides = [s for s in online_sides if not self._axes[s].initialized]
            failed_msgs: list[str] = []
            plain_uninit: list[str] = []
            for s in uninit_sides:
                hr = self._homing_result[s]
                if "rezero failed" in hr.lower():
                    failed_msgs.append(f"{SIDE_LABELS[s]}回零失败: {hr}")
                else:
                    plain_uninit.append(s)
            parts.extend(failed_msgs)
            if len(plain_uninit) == 2:
                parts.append("双升降柱未回零，请先执行回零")
            elif len(plain_uninit) == 1:
                parts.append(f"{SIDE_LABELS[plain_uninit[0]]}未回零，请先执行回零")

        return "；".join(parts) if parts else None

    def move_to(self, height_m: float, side: LiftSide = "both") -> tuple[bool, str, bool]:
        """Command target height in meters (clamped & converted to integer mm for IDS850PRO)."""
        sides = _resolve_sides(side)
        req_h = float(height_m)
        clamped_h = max(self.min_m, min(self.max_m, req_h))
        clamped = abs(clamped_h - req_h) > 1e-5
        target_mm = max(self.min_mm, min(self.max_mm, int(round(clamped_h * 1000.0))))
        target_m = round(target_mm / 1000.0, 3)
        label = SIDE_LABELS[side]
        suffix = "（已限幅）" if clamped else ""

        if self.driver == "noop":
            with self._lock:
                for s in sides:
                    ax = self._axes[s]
                    ax.height_m = target_m
                    ax.target_m = target_m
                    ax.moving = False
                    ax.reached = True
            return True, f"{label} -> {target_m * 100:.1f} cm{suffix}", clamped

        if self.driver == "ros_topic":
            if self._ros is not None and hasattr(self._ros, "publish_lift_target"):
                self._ros.publish_lift_target(target_m)
            with self._lock:
                for s in ("left", "right"):
                    ax = self._axes[s]
                    ax.height_m = target_m
                    ax.target_m = target_m
                    ax.moving = False
                    ax.reached = True
            return True, f"{label} -> {target_m * 100:.1f} cm{suffix}", clamped

        # ids850pro_ros2
        with self._lock:
            transport = self._transport
        if transport is None:
            return False, "升降柱 ROS 2 驱动未连接", clamped

        # Perform ROS 2 RPC outside self._lock so telemetry & 20 Hz loop never stall
        raw_results = transport.move_to(sides, target_mm, 0)

        errors: list[str] = []
        raw_err_texts: list[str] = []
        with self._lock:
            for s in sides:
                code, detail = raw_results.get(s, (None, "未返回响应"))
                ok_s, msg_s = format_move_state_code(code, detail)
                if ok_s:
                    self._axes[s].target_m = target_m
                    self._axes[s].moving = True
                    self._axes[s].reached = False
                else:
                    errors.append(f"{SIDE_LABELS[s]}: {msg_s}")
                    raw_err_texts.append(msg_s)

        if not errors:
            return True, f"{label} -> {target_m * 100:.1f} cm{suffix}", clamped

        if len(sides) == 2 and len(raw_err_texts) == 2 and raw_err_texts[0] == raw_err_texts[1]:
            return False, f"双升降柱移动被拒绝: {raw_err_texts[0]}", clamped
        return False, "；".join(errors), clamped

    def rezero(self, side: LiftSide = "both") -> tuple[bool, str]:
        """Trigger lower-stop encoder homing/rezero on requested column(s)."""
        sides = _resolve_sides(side)
        label = SIDE_LABELS[side]

        if self.driver == "noop":
            with self._lock:
                for s in sides:
                    ax = self._axes[s]
                    ax.height_m = round(self.min_m, 3)
                    ax.target_m = round(self.min_m, 3)
                    ax.initialized = True
                    ax.moving = False
                    ax.reached = True
                    ax.fault = False
                    ax.fault_text = ""
            return True, f"已执行{label}回零 ({self.min_m * 100:.1f} cm)"

        if self.driver == "ros_topic":
            return False, "当前 ros_topic 升降驱动不支持独立回零服务"

        with self._lock:
            transport = self._transport
        if transport is None:
            return False, "升降柱 ROS 2 驱动未连接"

        raw_results = transport.rezero(sides)
        errors: list[str] = []
        with self._lock:
            for s in sides:
                ok_s, msg_s = raw_results.get(s, (False, "未返回响应"))
                if ok_s:
                    self._axes[s].moving = True
                else:
                    errors.append(f"{SIDE_LABELS[s]}回零失败: {msg_s or '服务拒绝'}")

        if not errors:
            return True, f"已触发{label}回零"
        return False, "；".join(errors)

    def stop_all(self, side: LiftSide = "both") -> tuple[bool, str]:
        """Immediately trigger software stop (also cancels any in-progress rezero)."""
        sides = _resolve_sides(side)
        label = SIDE_LABELS[side]

        if self.driver in ("noop", "ros_topic"):
            with self._lock:
                for s in sides:
                    ax = self._axes[s]
                    ax.moving = False
                    ax.target_m = ax.height_m
                    ax.reached = True
            return True, f"已停止{label}"

        with self._lock:
            transport = self._transport
        if transport is None:
            with self._lock:
                for s in sides:
                    self._axes[s].moving = False
            return False, "升降柱 ROS 2 驱动未连接"

        raw_results = transport.stop(sides)
        errors: list[str] = []
        with self._lock:
            for s in sides:
                ok_s, msg_s = raw_results.get(s, (False, "未返回响应"))
                self._axes[s].moving = False
                if not ok_s:
                    errors.append(f"{SIDE_LABELS[s]}停止失败: {msg_s or '服务拒绝'}")

        if not errors:
            return True, f"已停止{label}"
        return False, "；".join(errors)
