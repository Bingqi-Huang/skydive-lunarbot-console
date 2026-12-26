"""Dual AgileX PiperX arms + Lift column hardware adapter.

Supports four arm driver backends configured via ``arms.driver``:
- ``pyagxarm`` (default): AgileX next-gen ``pyAgxArm`` over Linux SocketCAN (``can_left`` / ``can_right``)
- ``piper_sdk``: Legacy ``piper_sdk`` SocketCAN interface
- ``piper_ros``: Delegate joint commands/feedback to ``RosNavAdapter`` (for setups running ``piper_ros``)
- ``noop``: Software-only placeholder for base-only / Navis-only operation without physical arm CAN

Includes a Wi-Fi teleop & CAN mutual-exclusion guard (``ensure_can_exclusive()``) so opening
``can_left`` / ``can_right`` never fights with ``piper-left-follower`` / ``piper-right-follower``
or stray ``piper_arm_trial.py`` / ``piper_single_ctrl`` processes.

And two lift column modes via ``lift.driver``:
- ``ros_topic`` (default): Publish/subscribe ``Float64`` height via ``RosNavAdapter``
- ``noop``: Software setpoint mirror without lift hardware I/O
"""

from __future__ import annotations

import logging
import math
import os
import subprocess
import threading
import time
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Any, Callable

from scipy.spatial.transform import Rotation as R

from robot_portal.kinematics import PIPERX_DEFAULT_PRESETS, PIPERX_DEFAULT_TCP_OFFSET_M, PiperXKinematics
from shared.protocol import Pose6D

if TYPE_CHECKING:
    from robot_portal.backends.ros_nav_adapter import RosNavAdapter

logger = logging.getLogger("robot_portal.piperx_adapter")

CONFLICTING_TELEOP_UNITS: tuple[str, ...] = (
    "piper-left-follower",
    "piper-right-follower",
)
CONFLICTING_PROCESS_PATTERNS: tuple[str, ...] = (
    "piper_arm_trial.py",
    "piper_single_ctrl",
)

CmdRunner = Callable[[list[str]], tuple[int, str, str]]


def _default_cmd_runner(cmd: list[str]) -> tuple[int, str, str]:
    try:
        proc = subprocess.run(
            cmd,
            capture_output=True,
            text=True,
            timeout=5.0,
            check=False,
        )
        return int(proc.returncode), proc.stdout or "", proc.stderr or ""
    except FileNotFoundError:
        return 127, "", f"command not found: {cmd[0]}"
    except Exception as exc:
        return 1, "", str(exc)


def rad_to_mdeg(rad: float) -> int:
    """Convert radians to 0.001-degree integer units used by AgileX firmware."""
    return int(round(math.degrees(rad) * 1000.0))


def mdeg_to_rad(mdeg: float) -> float:
    """Convert 0.001-degree firmware units to radians."""
    return math.radians(float(mdeg) * 0.001)


def meters_to_um(meters: float) -> int:
    """Convert meters to micrometers (0.001 mm) used by AgileX firmware."""
    return int(round(float(meters) * 1_000_000.0))


def um_to_meters(um: float) -> float:
    """Convert micrometers (0.001 mm) to meters."""
    return float(um) * 1e-6


@dataclass
class HardwareArmSnapshot:
    enabled: bool
    joints_rad: list[float]
    gripper_width_m: float
    measured_end_pose: Pose6D | None = None
    gripper_force_n: float = 0.0
    gripper_fault: str = ""
    joints_feedback_ok: bool = True
    joints_feedback_ts: float = 0.0
    gripper_feedback_ok: bool = True
    gripper_feedback_ts: float = 0.0
    joint_torques_nm: list[float] = field(default_factory=lambda: [0.0] * 6)
    driver_fault: str = ""


def _default_fold_joints(side: str) -> list[float]:
    return list(PIPERX_DEFAULT_PRESETS["fold"][side])


def _default_home_joints(side: str) -> list[float]:
    return list(PIPERX_DEFAULT_PRESETS["ready"][side])


class PiperXHardwareAdapter:
    """Hardware abstraction over pyAgxArm / piper_sdk / piper_ros + lift column."""

    def __init__(
        self,
        config: dict[str, Any],
        ros_adapter: RosNavAdapter | None = None,
        cmd_runner: CmdRunner | None = None,
    ) -> None:
        self.config = config
        self._ros = ros_adapter
        self._cmd_runner: CmdRunner = cmd_runner or _default_cmd_runner
        self._kin = PiperXKinematics.from_config(config)

        arms_cfg = config.get("arms", {})
        lift_cfg = config.get("lift", {})

        self.driver = str(arms_cfg.get("driver", "pyagxarm")).lower()
        self.pyagxarm_robot = str(arms_cfg.get("pyagxarm_robot", "piper_x"))
        self.pyagxarm_firmware = str(arms_cfg.get("pyagxarm_firmware", "default"))
        self.can_interface_type = str(arms_cfg.get("can_interface_type", "socketcan"))
        self.tcp_offset_z_m = float(arms_cfg.get("tcp_offset_z_m", PIPERX_DEFAULT_TCP_OFFSET_M))
        self.auto_stop_conflicting_teleop = bool(arms_cfg.get("auto_stop_conflicting_teleop", True))
        self.estop_hold_position = bool(arms_cfg.get("estop_hold_position", False))
        self.gripper_max_m = float(arms_cfg.get("gripper_max_width_m", 0.10))
        self.gripper_force_n = max(0.5, min(3.0, float(arms_cfg.get("gripper_force_n", 1.0))))
        self.feedback_stale_timeout_s = max(0.05, float(arms_cfg.get("feedback_stale_timeout_s", 1.0)))
        self.hw_max_joint_acc_rad_s2 = max(
            0.3, min(5.0, float(arms_cfg.get("hw_max_joint_acc_rad_s2", 1.5)))
        )
        raw_payload = str(arms_cfg.get("payload", "half")).lower()
        self.arm_payload = raw_payload if raw_payload in ("empty", "half", "full") else "half"
        self.stream_speed_percent = max(
            15, min(100, int(round(float(arms_cfg.get("stream_speed_percent", 55)))))
        )
        self.smooth_interp_hz = max(0.0, min(200.0, float(arms_cfg.get("smooth_interp_hz", 100.0))))

        self.can_channels = {
            "left": str(arms_cfg.get("left", {}).get("can_interface", "can_left")),
            "right": str(arms_cfg.get("right", {}).get("can_interface", "can_right")),
        }

        self.lift_driver = str(lift_cfg.get("driver", "ros_topic")).lower()
        self.lift_min_m = float(lift_cfg.get("min_height_m", 0.0))
        self.lift_max_m = float(lift_cfg.get("max_height_m", 0.69))

        self._lock = threading.RLock()
        self._connected = False
        self._enabled = {"left": False, "right": False}
        self._estopped = {"left": False, "right": False}
        self._handles: dict[str, Any] = {}
        self._effectors: dict[str, Any] = {}
        self._active_motion_mode: dict[str, str | None] = {"left": None, "right": None}
        self._active_speed_pct: dict[str, int | None] = {"left": None, "right": None}
        # When True for a side, this adapter yields CAN TX ownership to Wi-Fi teleop while staying RX read-only
        self._teleop_passthrough: dict[str, bool] = {"left": False, "right": False}
        # 100 Hz smooth CAN micro-interpolator state (only active when real hardware connects)
        self._interp_stop_evt = threading.Event()
        self._interp_thread: threading.Thread | None = None
        # side -> (q_start, q_goal, t_start, duration_s, use_quintic, last_sent_q)
        self._interp_state: dict[str, dict[str, Any]] = {}
        # Strictly separated commanded vs measured state + feedback freshness timestamps
        self._cmd_joints: dict[str, list[float]] = {
            "left": _default_fold_joints("left"),
            "right": _default_fold_joints("right"),
        }
        self._cmd_gripper_m: dict[str, float] = {
            "left": min(0.07, self.gripper_max_m),
            "right": min(0.07, self.gripper_max_m),
        }
        self._last_joints: dict[str, list[float]] = {
            "left": _default_fold_joints("left"),
            "right": _default_fold_joints("right"),
        }
        self._last_gripper_m: dict[str, float] = {
            "left": min(0.07, self.gripper_max_m),
            "right": min(0.07, self.gripper_max_m),
        }
        self._joints_feedback_ts: dict[str, float] = {"left": 0.0, "right": 0.0}
        self._gripper_feedback_ts: dict[str, float] = {"left": 0.0, "right": 0.0}
        self._last_gripper_force_n: dict[str, float] = {"left": 0.0, "right": 0.0}
        self._last_gripper_fault: dict[str, str] = {"left": "", "right": ""}
        self._lift_height_m: float = float(lift_cfg.get("presets", {}).get("table", 0.30))

    def _fk_pose_from_joints(self, joints_rad: list[float]) -> Pose6D:
        pos, rot = self._kin.fk(joints_rad)
        rx, ry, rz = R.from_matrix(rot).as_euler("xyz")
        return Pose6D(
            x=round(float(pos[0]), 4),
            y=round(float(pos[1]), 4),
            z=round(float(pos[2]), 4),
            roll=round(float(rx), 4),
            pitch=round(float(ry), 4),
            yaw=round(float(rz), 4),
        )

    def ensure_can_exclusive(self) -> list[str]:
        """Verify no Wi-Fi teleop unit or stray arm controller holds ``can_left`` / ``can_right``.

        If ``arms.auto_stop_conflicting_teleop`` is enabled (default), active user systemd
        units ``piper-left-follower`` / ``piper-right-follower`` are cleanly stopped before
        opening SocketCAN. If any conflicting service refuses to stop, or if ``auto_stop`` is
        disabled, or if a standalone ``piper_arm_trial.py`` / ``piper_single_ctrl`` process
        still holds CAN, raises ``RuntimeError`` instead of fighting on CAN.
        """
        stopped_units: list[str] = []

        # 1. Check user systemd Wi-Fi follower units
        active_units: list[str] = []
        for unit in CONFLICTING_TELEOP_UNITS:
            rc, out, _ = self._cmd_runner(["systemctl", "--user", "is-active", unit])
            if rc == 127:
                # systemctl not available on this host (e.g., macOS test host)
                active_units = []
                break
            status = out.strip().splitlines()[0].strip() if out.strip() else ""
            if rc == 0 or status in ("active", "activating", "reloading"):
                active_units.append(unit)

        if active_units:
            if not self.auto_stop_conflicting_teleop:
                raise RuntimeError(
                    "检测到互斥的 Wi-Fi 遥操服务正在运行 "
                    f"({', '.join(active_units)})，且 arms.auto_stop_conflicting_teleop=false。"
                    "请先运行 `systemctl --user stop piper-left-follower piper-right-follower` "
                    "后再接入控制台，严禁双源同时写入 CAN！"
                )
            logger.warning("Stopping conflicting Wi-Fi teleop units before opening CAN: %s", active_units)
            rc_stop, _, err_stop = self._cmd_runner(["systemctl", "--user", "stop", *active_units])
            if rc_stop != 0:
                raise RuntimeError(
                    f"自动停止 Wi-Fi 遥操服务失败 ({', '.join(active_units)}): {err_stop.strip()}"
                )
            # Re-verify units stopped cleanly
            still_active: list[str] = []
            for unit in active_units:
                rc_re, out_re, _ = self._cmd_runner(["systemctl", "--user", "is-active", unit])
                st = out_re.strip().splitlines()[0].strip() if out_re.strip() else ""
                if rc_re == 0 or st in ("active", "activating"):
                    still_active.append(unit)
            if still_active:
                raise RuntimeError(
                    f"互斥 Wi-Fi 遥操服务仍处于运行状态 ({', '.join(still_active)})，拒绝打开 CAN 总线！"
                )
            stopped_units.extend(active_units)

        # 2. Check for any standalone processes holding CAN (outside systemd)
        my_pid = os.getpid()
        conflicting_procs: list[str] = []
        for pattern in CONFLICTING_PROCESS_PATTERNS:
            rc_pg, out_pg, _ = self._cmd_runner(["pgrep", "-af", pattern])
            if rc_pg == 127:
                break
            if rc_pg != 0 or not out_pg.strip():
                continue
            for line in out_pg.strip().splitlines():
                parts = line.strip().split(None, 1)
                if not parts:
                    continue
                try:
                    pid = int(parts[0])
                except ValueError:
                    continue
                cmdline = parts[1] if len(parts) > 1 else ""
                if pid == my_pid or cmdline.startswith("pgrep "):
                    continue
                if pattern in cmdline:
                    conflicting_procs.append(f"PID {pid} ({cmdline})")

        if conflicting_procs:
            raise RuntimeError(
                "检测到冲突的机械臂 CAN 控制进程仍在运行，为防止 CAN 总线指令打架已拒绝连接: "
                + "; ".join(conflicting_procs)
            )

        return stopped_units

    def connect(self) -> None:
        """Open dual-arm hardware transport and enable actuators."""
        with self._lock:
            if self._connected:
                return
            if self.driver in ("pyagxarm", "piper_sdk"):
                self.ensure_can_exclusive()
            if self.driver == "pyagxarm":
                self._connect_pyagxarm()
            elif self.driver == "piper_sdk":
                self._connect_piper_sdk()
            elif self.driver == "piper_ros":
                self._enabled = {"left": True, "right": True}
            elif self.driver == "noop":
                self._enabled = {"left": False, "right": False}
            else:
                raise ValueError(
                    f"Unsupported arms.driver: {self.driver!r} "
                    "(expected 'pyagxarm', 'piper_sdk', 'piper_ros', or 'noop')"
                )
            self._connected = True
            logger.info("Connected PiperXHardwareAdapter using driver=%s", self.driver)

    def _connect_pyagxarm(self) -> None:
        try:
            import pyAgxArm  # type: ignore
        except ImportError as exc:
            raise RuntimeError(
                "arms.driver='pyagxarm' selected, but `pyAgxArm` is not installed on this machine. "
                "Install `pyAgxArm` on the onboard Ubuntu PC or switch arms.driver to 'piper_sdk' / 'piper_ros'."
            ) from exc

        for side, channel in self.can_channels.items():
            cfg_fn = getattr(pyAgxArm, "create_agx_arm_config", None)
            factory_cls = getattr(pyAgxArm, "AgxArmFactory", None)
            if cfg_fn is not None and factory_cls is not None:
                # Note: official pyAgxArm kwarg spelling is `firmeware_version`.
                arm_cfg = cfg_fn(
                    robot=self.pyagxarm_robot,
                    comm="can",
                    firmeware_version=self.pyagxarm_firmware,
                    interface=self.can_interface_type,
                    channel=channel,
                )
                arm = factory_cls.create_arm(arm_cfg)
            else:
                raise RuntimeError("Incompatible pyAgxArm version: missing AgxArmFactory.create_arm")

            if hasattr(arm, "connect"):
                arm.connect()

            if hasattr(arm, "set_tcp_offset"):
                try:
                    arm.set_tcp_offset([0.0, 0.0, self.tcp_offset_z_m, 0.0, 0.0, 0.0])
                except Exception as exc:
                    logger.warning("Failed to set TCP offset on %s arm: %s", side, exc)

            # Initialize AgxGripper effector once per arm instance (per pyAgxArm docs).
            effector = None
            if hasattr(arm, "init_effector") and hasattr(arm, "OPTIONS"):
                try:
                    effector_opt = arm.OPTIONS.EFFECTOR.AGX_GRIPPER
                    effector = arm.init_effector(effector_opt)
                except Exception as exc:
                    logger.warning("Failed to init AgxGripper on %s arm: %s", side, exc)

            enabled = self._ensure_pyagxarm_enabled(arm, side, apply_pre_config=True, timeout_s=3.5)

            self._handles[side] = arm
            if effector is not None:
                self._effectors[side] = effector
            self._enabled[side] = enabled
            self._estopped[side] = not enabled

        if self.smooth_interp_hz > 0.0:
            self._start_interp_thread()

    def _apply_pyagxarm_pre_enable_config(self, arm: Any, side: str) -> None:
        """Apply PiPER-X firmware parameter limits BEFORE enable() (0x475/0x477 can drop enable)."""
        if hasattr(arm, "set_auto_set_motion_mode_enabled"):
            try:
                arm.set_auto_set_motion_mode_enabled(False)
            except Exception as exc:
                logger.warning("Failed to disable auto motion-mode on %s arm: %s", side, exc)

        if hasattr(arm, "set_payload"):
            try:
                arm.set_payload(self.arm_payload)
            except Exception as exc:
                logger.warning("Failed to set payload=%s on %s arm: %s", self.arm_payload, side, exc)

        if hasattr(arm, "set_joint_acc_limits"):
            try:
                ok_acc = arm.set_joint_acc_limits(255, self.hw_max_joint_acc_rad_s2)
                logger.info(
                    "Set %s arm firmware joint acc limit=%.2f rad/s^2 (ack=%s)",
                    side,
                    self.hw_max_joint_acc_rad_s2,
                    ok_acc,
                )
            except Exception as exc:
                logger.warning("Failed to set joint acc limits on %s arm: %s", side, exc)

    def _apply_pyagxarm_mode_config(self, arm: Any, side: str) -> None:
        """Establish steady MOVE J speed percent & mode ONCE after enable()."""
        if hasattr(arm, "set_speed_percent"):
            try:
                arm.set_speed_percent(self.stream_speed_percent)
                self._active_speed_pct[side] = self.stream_speed_percent
            except Exception as exc:
                logger.warning("Failed to set stream speed percent on %s arm: %s", side, exc)

        if hasattr(arm, "set_motion_mode"):
            try:
                arm.set_motion_mode("j")
                self._active_motion_mode[side] = "j"
            except Exception as exc:
                logger.warning("Failed to set MOVE J mode on %s arm: %s", side, exc)

    def _apply_pyagxarm_smooth_config(self, arm: Any, side: str) -> None:
        """Combined helper for pre-enable limits + post-enable mode setup."""
        self._apply_pyagxarm_pre_enable_config(arm, side)
        self._apply_pyagxarm_mode_config(arm, side)

    def _start_interp_thread(self) -> None:
        if self._interp_thread is not None and self._interp_thread.is_alive():
            return
        self._interp_stop_evt.clear()
        period = 1.0 / max(20.0, self.smooth_interp_hz)

        def _loop() -> None:
            next_tick = time.monotonic()
            while not self._interp_stop_evt.is_set():
                now = time.monotonic()
                to_send: list[tuple[str, Any, list[float]]] = []
                with self._lock:
                    for side in list(self._interp_state.keys()):
                        st = self._interp_state[side]
                        handle = self._handles.get(side)
                        if (
                            handle is None
                            or self._teleop_passthrough.get(side, False)
                            or not self._enabled.get(side, False)
                            or self._estopped.get(side, False)
                        ):
                            self._interp_state.pop(side, None)
                            continue
                        dur = max(1e-3, float(st["duration"]))
                        tau = max(0.0, min(1.0, (now - float(st["t_start"])) / dur))
                        if st["quintic"]:
                            t2 = tau * tau
                            s = t2 * tau * (10.0 + tau * (-15.0 + 6.0 * tau))
                        else:
                            s = tau
                        qs = st["q_start"]
                        qg = st["q_goal"]
                        q_cur = [qs[i] + s * (qg[i] - qs[i]) for i in range(6)]
                        st["q_stream"] = q_cur
                        to_send.append((side, handle, q_cur))
                        if tau >= 1.0:
                            self._interp_state.pop(side, None)

                for side, handle, q_cur in to_send:
                    try:
                        with self._lock:
                            if (
                                self._teleop_passthrough.get(side, False)
                                or not self._enabled.get(side, False)
                                or self._estopped.get(side, False)
                            ):
                                continue
                            self._dispatch_joint_frame_locked(side, handle, q_cur)
                    except Exception as exc:
                        logger.warning("Smooth CAN interpolator error on %s arm: %s", side, exc)

                next_tick += period
                delay = next_tick - time.monotonic()
                if delay < -period:
                    next_tick = time.monotonic()
                    delay = 0.0
                if delay > 0.0:
                    self._interp_stop_evt.wait(delay)

        self._interp_thread = threading.Thread(target=_loop, name="piperx-smooth-interp", daemon=True)
        self._interp_thread.start()
        logger.info("Started %.0f Hz smooth CAN joint micro-interpolator", self.smooth_interp_hz)

    def _stop_interp_thread(self) -> None:
        self._interp_stop_evt.set()
        thr = self._interp_thread
        self._interp_thread = None
        if thr is not None and thr.is_alive():
            thr.join(timeout=0.5)
        with self._lock:
            self._interp_state.clear()

    def _dispatch_joint_frame_locked(self, side: str, handle: Any, q: list[float]) -> None:
        if self._teleop_passthrough.get(side, False):
            return
        if self.driver == "pyagxarm":
            if self._active_motion_mode.get(side) != "j" and hasattr(handle, "set_motion_mode"):
                handle.set_motion_mode("j")
                self._active_motion_mode[side] = "j"
            if hasattr(handle, "move_j"):
                handle.move_j(q)
        elif self.driver == "piper_sdk":
            if self._active_motion_mode.get(side) != "j":
                handle.MotionCtrl_2(0x01, 0x01, self.stream_speed_percent, 0x00)
                self._active_motion_mode[side] = "j"
            handle.JointCtrl(*(rad_to_mdeg(v) for v in q))

    def _connect_piper_sdk(self) -> None:
        try:
            from piper_sdk import C_PiperInterface_V2  # type: ignore
        except ImportError as exc:
            raise RuntimeError(
                "arms.driver='piper_sdk' selected, but `piper_sdk` is not installed on this machine. "
                "Install `piper_sdk` on Ubuntu or switch arms.driver to 'pyagxarm' / 'piper_ros'."
            ) from exc

        for side, channel in self.can_channels.items():
            piper = C_PiperInterface_V2(channel)
            piper.ConnectPort()
            t0 = time.monotonic()
            while not piper.EnablePiper() and (time.monotonic() - t0) < 2.0:
                time.sleep(0.05)
            piper.MotionCtrl_2(0x01, 0x01, 50, 0x00)
            self._handles[side] = piper
            self._enabled[side] = True

    def close(self) -> None:
        self._stop_interp_thread()
        with self._lock:
            # Stop any in-flight software trajectory, but DO NOT call stop_all() /
            # electronic_emergency_stop() / disable() on normal portal shutdown or
            # service restart: PiPER-X has no mechanical brakes, so cutting torque
            # while arms are raised causes immediate gravity drop.
            self._interp_state.clear()
            for side, handle in self._handles.items():
                if self.driver == "pyagxarm" and hasattr(handle, "disconnect"):
                    try:
                        handle.disconnect()
                    except Exception as exc:
                        logger.warning("Failed to disconnect %s arm: %s", side, exc)
            self._effectors.clear()
            self._handles.clear()
            self._active_motion_mode = {"left": None, "right": None}
            self._active_speed_pct = {"left": None, "right": None}
            self._connected = False

    @staticmethod
    def _is_pyagxarm_hw_estopped(arm: Any) -> bool:
        if not hasattr(arm, "get_arm_status"):
            return False
        try:
            ast = arm.get_arm_status()
            adata = getattr(ast, "msg", ast) if ast is not None else None
            if adata is not None:
                return getattr(adata, "arm_status", None) == 1
        except Exception:
            pass
        return False

    @staticmethod
    def _get_pyagxarm_ctrl_and_status(arm: Any) -> tuple[int | None, int | None]:
        if not hasattr(arm, "get_arm_status"):
            return None, None
        try:
            ast = arm.get_arm_status()
            adata = getattr(ast, "msg", ast) if ast is not None else None
            if adata is not None:
                ctrl = getattr(adata, "ctrl_mode", None)
                status = getattr(adata, "arm_status", None)
                return (int(ctrl) if ctrl is not None else None, int(status) if status is not None else None)
        except Exception:
            pass
        return None, None

    @staticmethod
    def _extract_driver_fault(dstates: list[Any], ctrl_mode: int | None, arm_status: int | None) -> str:
        parts: list[str] = []
        status_names = {
            1: "硬件急停",
            2: "逆解无解",
            3: "奇异点",
            4: "关节超限",
            5: "关节通信异常",
            6: "抱闸未开",
            7: "碰撞保护",
            8: "拖动超速",
            9: "关节异常",
            14: "主控过温",
            15: "释放电阻过温",
        }
        if arm_status is not None and arm_status != 0:
            parts.append(status_names.get(arm_status, f"状态异常({arm_status})"))
        if ctrl_mode is not None and ctrl_mode == 0:
            parts.append("待机未切CAN")
        flag_map = (
            ("collision_status", "碰撞"),
            ("stall_status", "堵转"),
            ("driver_overcurrent", "过流"),
            ("driver_error_status", "驱动错"),
            ("motor_overheating", "电机过温"),
            ("driver_overheating", "驱动过温"),
            ("voltage_too_low", "欠压"),
        )
        for idx, ds in enumerate(dstates, start=1):
            foc = getattr(getattr(ds, "msg", ds), "foc_status", None) if ds is not None else None
            if foc is None:
                continue
            j_flags = [lbl for attr, lbl in flag_map if bool(getattr(foc, attr, False))]
            if j_flags:
                parts.append(f"J{idx}:{'/'.join(j_flags)}")
        return "；".join(dict.fromkeys(parts))

    @staticmethod
    def _is_pyagxarm_drivers_enabled(arm: Any) -> bool | None:
        """Return True if all 6 motor drivers report enabled, False if any is disabled, or None if unavailable."""
        if not hasattr(arm, "get_driver_states"):
            return None
        try:
            dstates = [arm.get_driver_states(joint_index=i) for i in range(1, 7)]
            if not all(ds is not None for ds in dstates):
                return None
            return all(
                bool(
                    getattr(
                        getattr(getattr(ds, "msg", ds), "foc_status", None),
                        "driver_enable_status",
                        False,
                    )
                )
                for ds in dstates
            )
        except Exception:
            return None

    def _ensure_pyagxarm_enabled(
        self,
        arm: Any,
        side: str,
        *,
        apply_pre_config: bool = False,
        timeout_s: float = 3.5,
    ) -> bool:
        """Reliably clear latched E-Stop, apply pre-enable limits, and verify all 6 joint drivers stay enabled."""
        if apply_pre_config and hasattr(arm, "get_arm_status"):
            t_stat = time.monotonic()
            while (time.monotonic() - t_stat) < 0.50:
                stat_ok = arm.get_arm_status() is not None
                drv_ok = (not hasattr(arm, "get_driver_states")) or (
                    self._is_pyagxarm_drivers_enabled(arm) is not None
                )
                if stat_ok and drv_ok:
                    break
                time.sleep(0.02)

        ctrl0, stat0 = self._get_pyagxarm_ctrl_and_status(arm)
        # If all 6 motor drivers are already energized, in CAN mode, and NOT in hardware E-Stop
        # (e.g., across a portal restart), preserve holding torque: skip 0x475/0x477
        # firmware writes that can momentarily drop motor enable while raised.
        if (
            apply_pre_config
            and not self._estopped.get(side)
            and not self._is_pyagxarm_hw_estopped(arm)
            and (ctrl0 is None or ctrl0 == 1)
            and (stat0 is None or stat0 == 0)
            and self._is_pyagxarm_drivers_enabled(arm) is True
        ):
            if hasattr(arm, "set_auto_set_motion_mode_enabled"):
                try:
                    arm.set_auto_set_motion_mode_enabled(False)
                except Exception as exc:
                    logger.warning("Failed to disable auto motion-mode on %s arm: %s", side, exc)
            self._apply_pyagxarm_mode_config(arm, side)
            if self._is_pyagxarm_drivers_enabled(arm) is not False:
                logger.info(
                    "%s arm already enabled on connect; preserving holding torque without pre-enable reset",
                    side,
                )
                return True

        def _clear_and_reset(force: bool = False) -> None:
            ctrl_cur, stat_cur = self._get_pyagxarm_ctrl_and_status(arm)
            need_reset = force or (stat_cur is not None and stat_cur != 0) or (ctrl_cur == 0)
            if not need_reset:
                return
            if hasattr(arm, "clear_joint_error"):
                try:
                    arm.clear_joint_error(255)
                except Exception as exc:
                    logger.debug("clear_joint_error on %s arm: %s", side, exc)
            if hasattr(arm, "reset"):
                logger.info("Clearing hardware E-Stop/standby on %s arm via reset() + mode config", side)
                arm.reset()
                time.sleep(0.10)
            # Switch ctrl_mode 0 (standby) -> 1 (CAN) BEFORE/ALONGSIDE enabling drivers
            self._active_motion_mode[side] = None
            self._active_speed_pct[side] = None
            self._apply_pyagxarm_mode_config(arm, side)
            time.sleep(0.08)

        _clear_and_reset(force=bool(self._estopped.get(side)))

        if apply_pre_config:
            self._apply_pyagxarm_pre_enable_config(arm, side)
            if hasattr(arm, "get_driver_states"):
                # Allow 0x475/0x477 firmware writes to settle before energizing motors
                time.sleep(0.10)

        enabled = True
        if hasattr(arm, "enable"):
            has_driver_fb = hasattr(arm, "get_driver_states")
            t0 = time.monotonic()
            enabled = False
            attempt = 0
            while (time.monotonic() - t0) < timeout_s:
                attempt += 1
                ctrl_cur, stat_cur = self._get_pyagxarm_ctrl_and_status(arm)
                if (stat_cur is not None and stat_cur != 0) or ctrl_cur == 0:
                    _clear_and_reset(force=True)
                ok_sdk = bool(arm.enable())
                if has_driver_fb:
                    time.sleep(0.10)
                    drv_ok = self._is_pyagxarm_drivers_enabled(arm)
                    ctrl_after, stat_after = self._get_pyagxarm_ctrl_and_status(arm)
                    mode_ok = (ctrl_after is None or ctrl_after == 1) and (stat_after is None or stat_after == 0)
                    if drv_ok is True and mode_ok:
                        time.sleep(0.06)
                        if self._is_pyagxarm_drivers_enabled(arm) is not False:
                            enabled = True
                            break
                    elif drv_ok is None and ok_sdk and mode_ok:
                        enabled = True
                        break
                    elif attempt % 4 == 0:
                        self._active_motion_mode[side] = None
                        self._apply_pyagxarm_mode_config(arm, side)
                else:
                    if ok_sdk:
                        enabled = True
                        break
                    time.sleep(0.05)

        if enabled:
            self._apply_pyagxarm_mode_config(arm, side)
            # Immediately lock target to current measured joint angles so arm never jumps after recovery
            if hasattr(arm, "get_joint_angles") and hasattr(arm, "move_j"):
                try:
                    jmsg = arm.get_joint_angles()
                    vals = getattr(jmsg, "msg", jmsg)
                    if isinstance(vals, (list, tuple)) and len(vals) >= 6:
                        q_now = [float(v) for v in vals[:6]]
                        if all(math.isfinite(v) for v in q_now):
                            self._last_joints[side] = q_now
                            self._cmd_joints[side] = list(q_now)
                            arm.move_j(q_now)
                except Exception as exc:
                    logger.debug("Post-enable hold move_j on %s arm: %s", side, exc)
            if hasattr(arm, "get_driver_states"):
                time.sleep(0.06)
                if self._is_pyagxarm_drivers_enabled(arm) is False and hasattr(arm, "enable"):
                    logger.warning("%s arm driver dropped after mode config; retrying enable()", side)
                    arm.enable()
                    time.sleep(0.12)
                    drv_after = self._is_pyagxarm_drivers_enabled(arm)
                    if drv_after is False:
                        enabled = False

        if not enabled:
            logger.warning("%s arm failed to confirm all 6 drivers enabled within %.1fs", side, timeout_s)
        return enabled

    def is_teleop_passthrough(self, side: str | None = None) -> bool:
        with self._lock:
            if side is None:
                return any(self._teleop_passthrough.values())
            return bool(self._teleop_passthrough.get(side, False))

    def enter_teleop_passthrough(self, sides: tuple[str, ...] = ("left", "right")) -> None:
        """Pause all CAN TX writes for the selected arms while keeping CAN RX feedback live."""
        with self._lock:
            for s in sides:
                if s in self._teleop_passthrough:
                    self._teleop_passthrough[s] = True
                    self._interp_state.pop(s, None)

    def exit_teleop_passthrough(
        self,
        sides: tuple[str, ...] = ("left", "right"),
        *,
        hold_current: bool = True,
    ) -> tuple[bool, str]:
        """Reclaim CAN TX ownership after teleop exits, reset 0xAD mode cache, and hold in place."""
        clean_sides = tuple(s for s in sides if s in self._teleop_passthrough)
        with self._lock:
            for s in clean_sides:
                self._teleop_passthrough[s] = False
                self._interp_state.pop(s, None)
                # Force a fresh 0x151 normal MOVE J mode frame to exit piper_arm_trial's 0xAD high-follow mode
                self._active_motion_mode[s] = None
                self._active_speed_pct[s] = None
        if not hold_current or not clean_sides:
            return True, "已切回控制台控制"
        if set(clean_sides) == {"left", "right"}:
            return self.hold_all("both")
        errs: list[str] = []
        for s in clean_sides:
            ok, msg = self.hold_all(s)
            if not ok:
                errs.append(msg)
        return (len(errs) == 0, "; ".join(errs) if errs else "双臂已原地锁止保持力矩")

    def hold_all(self, side: str = "both") -> tuple[bool, str]:
        """Freeze arm motion IN PLACE with full holding torque (never cuts power or drops brakeless arms)."""
        sides = ("left", "right") if side == "both" else (side,)
        errors: list[str] = []
        with self._lock:
            for s in sides:
                self._interp_state.pop(s, None)
                handle = self._handles.get(s)
                if handle is None:
                    continue
                try:
                    q_hold = list(self._last_joints[s])
                    if self.driver == "pyagxarm":
                        if hasattr(handle, "get_joint_angles"):
                            jmsg = handle.get_joint_angles()
                            vals = getattr(jmsg, "msg", jmsg)
                            if isinstance(vals, (list, tuple)) and len(vals) >= 6:
                                parsed = [float(v) for v in vals[:6]]
                                if all(math.isfinite(v) for v in parsed):
                                    q_hold = parsed
                                    self._last_joints[s] = q_hold
                        self._cmd_joints[s] = list(q_hold)
                        if self._enabled.get(s, False) and hasattr(handle, "move_j"):
                            self._apply_pyagxarm_mode_config(handle, s)
                            handle.move_j(q_hold)
                    elif self.driver == "piper_sdk" and hasattr(handle, "JointCtrl"):
                        self._cmd_joints[s] = list(q_hold)
                        handle.JointCtrl(*(rad_to_mdeg(v) for v in q_hold))
                except Exception as exc:
                    logger.warning("Failed to hold %s arm in place: %s", s, exc)
                    errors.append(f"{s}: {exc}")
        return (len(errors) == 0, "; ".join(errors) if errors else "双臂已原地锁止保持力矩")

    def enable_all(self) -> None:
        with self._lock:
            for side, handle in self._handles.items():
                try:
                    if self.driver == "pyagxarm":
                        enabled = self._ensure_pyagxarm_enabled(
                            handle, side, apply_pre_config=False, timeout_s=3.5
                        )
                        self._enabled[side] = enabled
                        self._estopped[side] = not enabled
                        self._interp_state.pop(side, None)
                    elif self.driver == "piper_sdk":
                        handle.EmergencyStop(0x02)
                        handle.EnableArm(7)
                        handle.MotionCtrl_2(0x01, 0x01, self.stream_speed_percent, 0x00)
                        self._active_motion_mode[side] = "j"
                        self._interp_state.pop(side, None)
                        self._enabled[side] = True
                        self._estopped[side] = False
                except Exception as exc:
                    logger.warning("Failed to enable %s arm: %s", side, exc)

    def stop_all(self) -> tuple[bool, str]:
        with self._lock:
            for s in ("left", "right"):
                if self._teleop_passthrough.get(s, False):
                    self._teleop_passthrough[s] = False
                    self._active_motion_mode[s] = None
                    self._active_speed_pct[s] = None
        if self.estop_hold_position:
            return self.hold_all("both")
        errors: list[str] = []
        with self._lock:
            self._interp_state.clear()
            self._active_motion_mode = {"left": None, "right": None}
            for side, handle in self._handles.items():
                try:
                    if self.driver == "pyagxarm":
                        # Prefer damped electronic_emergency_stop() — disable()/reset() drops arms immediately!
                        if hasattr(handle, "electronic_emergency_stop"):
                            res = handle.electronic_emergency_stop()
                            if res is False:
                                errors.append(f"{side}: electronic_emergency_stop returned False")
                            else:
                                self._estopped[side] = True
                        elif hasattr(handle, "emergency_stop"):
                            res = handle.emergency_stop()
                            if res is False:
                                errors.append(f"{side}: emergency_stop returned False")
                            else:
                                self._estopped[side] = True
                        elif hasattr(handle, "disable"):
                            res = handle.disable()
                            if res is False:
                                errors.append(f"{side}: disable returned False")
                        else:
                            errors.append(f"{side}: 机械臂句柄缺少停机接口")
                    elif self.driver == "piper_sdk":
                        res = handle.EmergencyStop(0x01)
                        if res is False:
                            errors.append(f"{side}: EmergencyStop returned False")
                        else:
                            self._estopped[side] = True
                except Exception as exc:
                    logger.warning("Failed to stop %s arm: %s", side, exc)
                    errors.append(f"{side}: {exc}")
                self._enabled[side] = False
        return (len(errors) == 0, "; ".join(errors) if errors else "双臂已停机")

    def _feedback_is_fresh(self, ts: float, now: float) -> bool:
        return ts > 0.0 and (now - ts) <= self.feedback_stale_timeout_s

    def read_arm_state(self, side: str) -> HardwareArmSnapshot:
        with self._lock:
            now = time.monotonic()
            if self.driver == "piper_ros" and self._ros is not None:
                ros_js = self._ros.get_arm_joint_state(side)
                if ros_js is not None:
                    self._last_joints[side] = list(ros_js[0])
                    self._last_gripper_m[side] = float(ros_js[1])
                    self._joints_feedback_ts[side] = now
                    self._gripper_feedback_ts[side] = now
                j_ts = self._joints_feedback_ts[side]
                g_ts = self._gripper_feedback_ts[side]
                joints = list(self._last_joints[side])
                return HardwareArmSnapshot(
                    enabled=self._enabled[side],
                    joints_rad=joints,
                    gripper_width_m=self._last_gripper_m[side],
                    measured_end_pose=self._fk_pose_from_joints(joints),
                    joints_feedback_ok=self._feedback_is_fresh(j_ts, now),
                    joints_feedback_ts=j_ts,
                    gripper_feedback_ok=self._feedback_is_fresh(g_ts, now),
                    gripper_feedback_ts=g_ts,
                )

            if self.driver == "noop":
                joints = list(self._last_joints[side])
                return HardwareArmSnapshot(
                    enabled=self._enabled[side],
                    joints_rad=joints,
                    gripper_width_m=self._last_gripper_m[side],
                    measured_end_pose=self._fk_pose_from_joints(joints),
                    joints_feedback_ok=True,
                    joints_feedback_ts=now,
                    gripper_feedback_ok=True,
                    gripper_feedback_ts=now,
                )

            handle = self._handles.get(side)
            if handle is None:
                joints = list(self._last_joints[side])
                j_ts = self._joints_feedback_ts[side]
                g_ts = self._gripper_feedback_ts[side]
                return HardwareArmSnapshot(
                    enabled=self._enabled[side],
                    joints_rad=joints,
                    gripper_width_m=self._last_gripper_m[side],
                    measured_end_pose=self._fk_pose_from_joints(joints),
                    joints_feedback_ok=self._feedback_is_fresh(j_ts, now),
                    joints_feedback_ts=j_ts,
                    gripper_feedback_ok=self._feedback_is_fresh(g_ts, now),
                    gripper_feedback_ts=g_ts,
                )

            if self.driver == "pyagxarm":
                return self._read_pyagxarm(side, handle)
            if self.driver == "piper_sdk":
                return self._read_piper_sdk(side, handle)

            joints = list(self._last_joints[side])
            return HardwareArmSnapshot(
                enabled=self._enabled[side],
                joints_rad=joints,
                gripper_width_m=self._last_gripper_m[side],
                measured_end_pose=self._fk_pose_from_joints(joints),
                joints_feedback_ok=False,
                joints_feedback_ts=self._joints_feedback_ts[side],
                gripper_feedback_ok=False,
                gripper_feedback_ts=self._gripper_feedback_ts[side],
            )

    @staticmethod
    def _extract_gripper_fault(gdata: Any) -> str:
        foc = getattr(gdata, "foc_status", None)
        if foc is None:
            return ""
        flags = (
            ("motor_overheating", "电机过温"),
            ("driver_overheating", "驱动过温"),
            ("driver_overcurrent", "驱动过流"),
            ("voltage_too_low", "欠压"),
            ("sensor_status", "传感器异常"),
            ("driver_error_status", "驱动错误"),
        )
        parts = [label for attr, label in flags if bool(getattr(foc, attr, False))]
        return "、".join(parts)

    def _read_pyagxarm(self, side: str, arm: Any) -> HardwareArmSnapshot:
        now = time.monotonic()
        joints = list(self._last_joints[side])
        gw = self._last_gripper_m[side]
        gforce = self._last_gripper_force_n[side]
        gfault = self._last_gripper_fault[side]

        if hasattr(arm, "get_joint_angles"):
            msg = arm.get_joint_angles()
            vals = getattr(msg, "msg", msg)
            if isinstance(vals, (list, tuple)) and len(vals) >= 6:
                parsed = [float(v) for v in vals[:6]]
                if all(math.isfinite(v) for v in parsed):
                    joints = parsed
                    self._last_joints[side] = joints
                    self._joints_feedback_ts[side] = now

        effector = self._effectors.get(side)
        gmsg = None
        if effector is not None and hasattr(effector, "get_gripper_status"):
            gmsg = effector.get_gripper_status()
        elif hasattr(arm, "get_gripper_status"):
            gmsg = arm.get_gripper_status()

        if gmsg is not None:
            gdata = getattr(gmsg, "msg", gmsg)
            val = getattr(gdata, "value", getattr(gdata, "width", None))
            mode = getattr(gdata, "mode", "width")
            got_gripper_sample = False
            if val is not None and (mode == "width" or effector is None):
                gw = max(0.0, min(self.gripper_max_m, float(val)))
                self._last_gripper_m[side] = gw
                got_gripper_sample = True
            raw_force = getattr(gdata, "force", getattr(gdata, "effort", None))
            if raw_force is not None:
                gforce = round(abs(float(raw_force)), 3)
                self._last_gripper_force_n[side] = gforce
                got_gripper_sample = True
            gfault = self._extract_gripper_fault(gdata)
            self._last_gripper_fault[side] = gfault
            if got_gripper_sample or gfault:
                self._gripper_feedback_ts[side] = now

        ctrl_mode, arm_status = self._get_pyagxarm_ctrl_and_status(arm)
        dstates: list[Any] = []
        if hasattr(arm, "get_driver_states"):
            try:
                dstates = [arm.get_driver_states(joint_index=i) for i in range(1, 7)]
            except Exception:
                dstates = []

        driver_fault = self._extract_driver_fault(dstates, ctrl_mode, arm_status)
        if arm_status is not None and arm_status != 0:
            self._estopped[side] = (arm_status == 1)
            self._enabled[side] = False
        elif ctrl_mode == 0:
            self._enabled[side] = False
        elif dstates and all(ds is not None for ds in dstates):
            self._enabled[side] = all(
                bool(
                    getattr(
                        getattr(getattr(ds, "msg", ds), "foc_status", None),
                        "driver_enable_status",
                        False,
                    )
                )
                for ds in dstates
            )

        torques = [0.0] * 6
        if hasattr(arm, "get_motor_states"):
            try:
                for idx in range(6):
                    ms = arm.get_motor_states(joint_index=idx + 1)
                    mdata = getattr(ms, "msg", ms) if ms is not None else None
                    tval = getattr(mdata, "torque", None) if mdata is not None else None
                    if tval is not None and math.isfinite(float(tval)):
                        torques[idx] = round(float(tval), 3)
            except Exception:
                pass

        j_ts = self._joints_feedback_ts[side]
        g_ts = self._gripper_feedback_ts[side]
        # Always derive fingertip TCP pose from measured joint angles + PiperXKinematics.fk(q)
        end_pose = self._fk_pose_from_joints(joints)
        return HardwareArmSnapshot(
            enabled=self._enabled[side],
            joints_rad=joints,
            gripper_width_m=gw,
            measured_end_pose=end_pose,
            gripper_force_n=gforce,
            gripper_fault=gfault,
            joints_feedback_ok=self._feedback_is_fresh(j_ts, now),
            joints_feedback_ts=j_ts,
            gripper_feedback_ok=self._feedback_is_fresh(g_ts, now),
            gripper_feedback_ts=g_ts,
            joint_torques_nm=torques,
            driver_fault=driver_fault,
        )

    def _read_piper_sdk(self, side: str, piper: Any) -> HardwareArmSnapshot:
        now = time.monotonic()
        joints = list(self._last_joints[side])
        gw = self._last_gripper_m[side]
        gforce = self._last_gripper_force_n[side]

        jmsg = piper.GetArmJointMsgs() if hasattr(piper, "GetArmJointMsgs") else None
        js = getattr(jmsg, "joint_state", None) if jmsg is not None else None
        if js is not None:
            joints = [
                mdeg_to_rad(js.joint_1),
                mdeg_to_rad(js.joint_2),
                mdeg_to_rad(js.joint_3),
                mdeg_to_rad(js.joint_4),
                mdeg_to_rad(js.joint_5),
                mdeg_to_rad(js.joint_6),
            ]
            self._last_joints[side] = joints
            self._joints_feedback_ts[side] = now

        gmsg = piper.GetArmGripperMsgs() if hasattr(piper, "GetArmGripperMsgs") else None
        gstate = getattr(gmsg, "gripper_state", None) if gmsg is not None else None
        if gstate is not None:
            gw = max(0.0, min(self.gripper_max_m, um_to_meters(gstate.grippers_angle)))
            self._last_gripper_m[side] = gw
            raw_effort = getattr(gstate, "grippers_effort", 0)
            gforce = round(abs(float(raw_effort)) * 1e-3, 3)
            self._last_gripper_force_n[side] = gforce
            self._gripper_feedback_ts[side] = now

        j_ts = self._joints_feedback_ts[side]
        g_ts = self._gripper_feedback_ts[side]
        end_pose = self._fk_pose_from_joints(joints)
        return HardwareArmSnapshot(
            enabled=self._enabled[side],
            joints_rad=joints,
            gripper_width_m=gw,
            measured_end_pose=end_pose,
            gripper_force_n=gforce,
            gripper_fault="",
            joints_feedback_ok=self._feedback_is_fresh(j_ts, now),
            joints_feedback_ts=j_ts,
            gripper_feedback_ok=self._feedback_is_fresh(g_ts, now),
            gripper_feedback_ts=g_ts,
        )

    def send_joint_target(self, side: str, joints_rad: list[float], speed_ratio: float = 0.5) -> None:
        q = [float(v) for v in joints_rad[:6]]
        if len(q) < 6:
            raise ValueError(f"Expected 6 joint angles for {side} arm, got {len(q)}")
        speed_pct = max(5, min(100, int(round(speed_ratio * 100.0))))

        with self._lock:
            if self._teleop_passthrough.get(side, False):
                return
            self._cmd_joints[side] = q
            if self.driver == "noop":
                # Software-only mode has no physical encoder; mirror command as measured state
                self._last_joints[side] = list(q)
                self._joints_feedback_ts[side] = time.monotonic()
                return
            if self.driver == "piper_ros" and self._ros is not None:
                self._ros.publish_arm_joints(side, q, None)
                return

            handle = self._handles.get(side)
            if handle is None:
                return

            if self.driver == "pyagxarm":
                if self._interp_thread is not None and self._interp_thread.is_alive():
                    now = time.monotonic()
                    cur_st = self._interp_state.get(side)
                    if cur_st is not None:
                        q_start = list(cur_st.get("q_stream", self._last_joints[side]))
                    else:
                        q_start = list(self._last_joints[side])
                    max_dq = max(abs(q[i] - q_start[i]) for i in range(6))
                    # Continuous 20 Hz ticks (small delta) glide linearly over 50 ms without pausing;
                    # larger single-tap delta jumps use a smooth quintic S-curve over 150-350 ms.
                    is_large_jump = max_dq > 0.055
                    dur = max(0.05, min(0.35, max_dq / 0.65)) if is_large_jump else 0.05
                    self._interp_state[side] = {
                        "q_start": q_start,
                        "q_goal": list(q),
                        "q_stream": list(q_start),
                        "t_start": now,
                        "duration": dur,
                        "quintic": is_large_jump,
                    }
                    return
                # Direct synchronous fallback (when smooth interpolator thread is disabled or in unit tests)
                if self._active_speed_pct.get(side) is None and hasattr(handle, "set_speed_percent"):
                    handle.set_speed_percent(speed_pct)
                    self._active_speed_pct[side] = speed_pct
                    self._active_motion_mode[side] = None
                self._dispatch_joint_frame_locked(side, handle, q)
            elif self.driver == "piper_sdk":
                handle.MotionCtrl_2(0x01, 0x01, speed_pct, 0x00)
                handle.JointCtrl(*(rad_to_mdeg(v) for v in q))

    def send_end_pose_target(self, side: str, pose: Pose6D, speed_ratio: float = 0.5) -> None:
        speed_pct = max(5, min(100, int(round(speed_ratio * 100.0))))
        with self._lock:
            if self._teleop_passthrough.get(side, False):
                return
            handle = self._handles.get(side)
            if handle is None:
                return
            if self.driver == "pyagxarm":
                if hasattr(handle, "set_speed_percent"):
                    handle.set_speed_percent(speed_pct)
                if hasattr(handle, "move_p"):
                    handle.move_p([pose.x, pose.y, pose.z, pose.roll, pose.pitch, pose.yaw])
            elif self.driver == "piper_sdk":
                handle.MotionCtrl_2(0x01, 0x00, speed_pct, 0x00)
                handle.EndPoseCtrl(
                    meters_to_um(pose.x),
                    meters_to_um(pose.y),
                    meters_to_um(pose.z),
                    rad_to_mdeg(pose.roll),
                    rad_to_mdeg(pose.pitch),
                    rad_to_mdeg(pose.yaw),
                )

    def set_gripper(self, side: str, width_m: float, force_n: float | None = None) -> None:
        clamped = max(0.0, min(self.gripper_max_m, float(width_m)))
        eff_force = (
            self.gripper_force_n
            if force_n is None
            else max(0.5, min(3.0, float(force_n)))
        )
        with self._lock:
            if self._teleop_passthrough.get(side, False):
                return
            self._cmd_gripper_m[side] = clamped
            if self.driver == "noop":
                self._last_gripper_m[side] = clamped
                self._gripper_feedback_ts[side] = time.monotonic()
                return
            if self.driver == "piper_ros" and self._ros is not None:
                self._ros.publish_arm_joints(side, self._cmd_joints[side], clamped)
                return

            handle = self._handles.get(side)
            if handle is None:
                return
            if self.driver == "pyagxarm":
                effector = self._effectors.get(side)
                if effector is not None and hasattr(effector, "move_gripper_m"):
                    effector.move_gripper_m(value=clamped, force=eff_force)
                elif hasattr(handle, "move_gripper_m"):
                    handle.move_gripper_m(value=clamped, force=eff_force)
                elif hasattr(handle, "move_gripper"):
                    handle.move_gripper(width=clamped, force=eff_force)
            elif self.driver == "piper_sdk":
                handle.GripperCtrl(meters_to_um(clamped), int(round(eff_force * 1000.0)), 0x01, 0)

    def read_lift_height_m(self) -> float:
        with self._lock:
            if self.lift_driver == "ros_topic" and self._ros is not None:
                h = self._ros.get_lift_height_m()
                if h is not None:
                    self._lift_height_m = round(max(self.lift_min_m, min(self.lift_max_m, h)), 3)
            return self._lift_height_m

    def set_lift_height_m(self, height_m: float) -> None:
        clamped = round(max(self.lift_min_m, min(self.lift_max_m, float(height_m))), 3)
        with self._lock:
            self._lift_height_m = clamped
            if self.lift_driver == "ros_topic" and self._ros is not None:
                self._ros.publish_lift_target(clamped)
