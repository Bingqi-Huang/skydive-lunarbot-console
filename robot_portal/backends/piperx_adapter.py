"""Dual AgileX PiperX arms + Lift column hardware adapter.

Supports three arm driver backends configured via ``arms.driver``:
- ``pyagxarm`` (default): AgileX next-gen ``pyAgxArm`` over Linux SocketCAN (``can_left`` / ``can_right``)
- ``piper_sdk``: Legacy ``piper_sdk`` SocketCAN interface
- ``piper_ros``: Delegate joint commands/feedback to ``RosNavAdapter`` (for setups running ``piper_ros``)

And two lift column modes via ``lift.driver``:
- ``ros_topic`` (default): Publish/subscribe ``Float64`` height via ``RosNavAdapter``
- ``noop``: Software setpoint mirror without lift hardware I/O
"""

from __future__ import annotations

import logging
import math
import threading
import time
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any

from shared.protocol import Pose6D

if TYPE_CHECKING:
    from robot_portal.backends.ros_nav_adapter import RosNavAdapter

logger = logging.getLogger("robot_portal.piperx_adapter")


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


def _default_home_joints(side: str) -> list[float]:
    # Piper-X uses Yaw(J1)-Pitch(J2-4)-Yaw(J5)-Roll(J6), so J5=0 keeps left/right mirror-symmetric.
    return [0.55 if side == "left" else -0.55, 1.45, -1.25, 0.0, 0.0, 0.0]


class PiperXHardwareAdapter:
    """Hardware abstraction over pyAgxArm / piper_sdk / piper_ros + lift column."""

    def __init__(
        self,
        config: dict[str, Any],
        ros_adapter: RosNavAdapter | None = None,
    ) -> None:
        self.config = config
        self._ros = ros_adapter
        arms_cfg = config.get("arms", {})
        lift_cfg = config.get("lift", {})

        self.driver = str(arms_cfg.get("driver", "pyagxarm")).lower()
        self.pyagxarm_robot = str(arms_cfg.get("pyagxarm_robot", "piper_x"))
        self.pyagxarm_firmware = str(arms_cfg.get("pyagxarm_firmware", "default"))
        self.can_interface_type = str(arms_cfg.get("can_interface_type", "socketcan"))
        self.gripper_max_m = float(arms_cfg.get("gripper_max_width_m", 0.10))
        self.gripper_force_n = max(0.5, min(3.0, float(arms_cfg.get("gripper_force_n", 1.0))))

        self.can_channels = {
            "left": str(arms_cfg.get("left", {}).get("can_interface", "can_left")),
            "right": str(arms_cfg.get("right", {}).get("can_interface", "can_right")),
        }

        self.lift_driver = str(lift_cfg.get("driver", "ros_topic")).lower()
        self.lift_min_m = float(lift_cfg.get("min_height_m", 0.0))
        self.lift_max_m = float(lift_cfg.get("max_height_m", 0.5))

        self._lock = threading.RLock()
        self._connected = False
        self._enabled = {"left": False, "right": False}
        self._estopped = {"left": False, "right": False}
        self._handles: dict[str, Any] = {}
        self._effectors: dict[str, Any] = {}
        self._last_joints: dict[str, list[float]] = {
            "left": _default_home_joints("left"),
            "right": _default_home_joints("right"),
        }
        self._last_gripper_m: dict[str, float] = {
            "left": min(0.07, self.gripper_max_m),
            "right": min(0.07, self.gripper_max_m),
        }
        self._lift_height_m: float = float(lift_cfg.get("presets", {}).get("table", 0.30))

    def connect(self) -> None:
        """Open dual-arm hardware transport and enable actuators."""
        with self._lock:
            if self._connected:
                return
            if self.driver == "pyagxarm":
                self._connect_pyagxarm()
            elif self.driver == "piper_sdk":
                self._connect_piper_sdk()
            elif self.driver == "piper_ros":
                self._enabled = {"left": True, "right": True}
            else:
                raise ValueError(
                    f"Unsupported arms.driver: {self.driver!r} (expected 'pyagxarm', 'piper_sdk', or 'piper_ros')"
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

            # Initialize AgxGripper effector once per arm instance (per pyAgxArm docs).
            effector = None
            if hasattr(arm, "init_effector") and hasattr(arm, "OPTIONS"):
                try:
                    effector_opt = arm.OPTIONS.EFFECTOR.AGX_GRIPPER
                    effector = arm.init_effector(effector_opt)
                except Exception as exc:
                    logger.warning("Failed to init AgxGripper on %s arm: %s", side, exc)

            enabled = True
            if hasattr(arm, "enable"):
                t0 = time.monotonic()
                enabled = bool(arm.enable())
                while not enabled and (time.monotonic() - t0) < 2.0:
                    time.sleep(0.05)
                    enabled = bool(arm.enable())

            self._handles[side] = arm
            if effector is not None:
                self._effectors[side] = effector
            self._enabled[side] = enabled
            self._estopped[side] = False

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
        with self._lock:
            self.stop_all()
            for side, handle in self._handles.items():
                if self.driver == "pyagxarm" and hasattr(handle, "disconnect"):
                    try:
                        handle.disconnect()
                    except Exception as exc:
                        logger.warning("Failed to disconnect %s arm: %s", side, exc)
            self._effectors.clear()
            self._handles.clear()
            self._connected = False

    def enable_all(self) -> None:
        with self._lock:
            for side, handle in self._handles.items():
                try:
                    if self.driver == "pyagxarm":
                        if self._estopped.get(side) and hasattr(handle, "reset"):
                            handle.reset()
                            time.sleep(0.05)
                        enabled = True
                        if hasattr(handle, "enable"):
                            t0 = time.monotonic()
                            enabled = bool(handle.enable())
                            while not enabled and (time.monotonic() - t0) < 2.0:
                                time.sleep(0.05)
                                enabled = bool(handle.enable())
                        self._enabled[side] = enabled
                        self._estopped[side] = not enabled
                    elif self.driver == "piper_sdk":
                        handle.EmergencyStop(0x02)
                        handle.EnableArm(7)
                        handle.MotionCtrl_2(0x01, 0x01, 50, 0x00)
                        self._enabled[side] = True
                        self._estopped[side] = False
                except Exception as exc:
                    logger.warning("Failed to enable %s arm: %s", side, exc)

    def stop_all(self) -> None:
        with self._lock:
            for side, handle in self._handles.items():
                try:
                    if self.driver == "pyagxarm":
                        # Prefer damped electronic_emergency_stop() — disable()/reset() drops arms immediately!
                        if hasattr(handle, "electronic_emergency_stop"):
                            handle.electronic_emergency_stop()
                            self._estopped[side] = True
                        elif hasattr(handle, "emergency_stop"):
                            handle.emergency_stop()
                            self._estopped[side] = True
                        elif hasattr(handle, "disable"):
                            handle.disable()
                    elif self.driver == "piper_sdk":
                        handle.EmergencyStop(0x01)
                        self._estopped[side] = True
                except Exception as exc:
                    logger.warning("Failed to stop %s arm: %s", side, exc)
                self._enabled[side] = False

    def read_arm_state(self, side: str) -> HardwareArmSnapshot:
        with self._lock:
            if self.driver == "piper_ros" and self._ros is not None:
                ros_js = self._ros.get_arm_joint_state(side)
                if ros_js is not None:
                    self._last_joints[side] = ros_js[0]
                    self._last_gripper_m[side] = ros_js[1]
                return HardwareArmSnapshot(
                    enabled=self._enabled[side],
                    joints_rad=list(self._last_joints[side]),
                    gripper_width_m=self._last_gripper_m[side],
                )

            handle = self._handles.get(side)
            if handle is None:
                return HardwareArmSnapshot(
                    enabled=self._enabled[side],
                    joints_rad=list(self._last_joints[side]),
                    gripper_width_m=self._last_gripper_m[side],
                )

            if self.driver == "pyagxarm":
                return self._read_pyagxarm(side, handle)
            if self.driver == "piper_sdk":
                return self._read_piper_sdk(side, handle)

            return HardwareArmSnapshot(
                enabled=self._enabled[side],
                joints_rad=list(self._last_joints[side]),
                gripper_width_m=self._last_gripper_m[side],
            )

    def _read_pyagxarm(self, side: str, arm: Any) -> HardwareArmSnapshot:
        joints = list(self._last_joints[side])
        gw = self._last_gripper_m[side]
        end_pose: Pose6D | None = None

        if hasattr(arm, "get_joint_angles"):
            msg = arm.get_joint_angles()
            vals = getattr(msg, "msg", msg)
            if isinstance(vals, (list, tuple)) and len(vals) >= 6:
                joints = [float(v) for v in vals[:6]]
                self._last_joints[side] = joints

        effector = self._effectors.get(side)
        if effector is not None and hasattr(effector, "get_gripper_status"):
            gmsg = effector.get_gripper_status()
            gdata = getattr(gmsg, "msg", gmsg)
            val = getattr(gdata, "value", None)
            mode = getattr(gdata, "mode", "width")
            if val is not None and mode == "width":
                gw = max(0.0, min(self.gripper_max_m, float(val)))
                self._last_gripper_m[side] = gw
        elif hasattr(arm, "get_gripper_status"):
            gmsg = arm.get_gripper_status()
            gdata = getattr(gmsg, "msg", gmsg)
            width = getattr(gdata, "value", getattr(gdata, "width", None))
            if width is not None:
                gw = max(0.0, min(self.gripper_max_m, float(width)))
                self._last_gripper_m[side] = gw

        if hasattr(arm, "get_flange_pose"):
            pmsg = arm.get_flange_pose()
            pdata = getattr(pmsg, "msg", pmsg)
            if isinstance(pdata, (list, tuple)) and len(pdata) >= 6:
                end_pose = Pose6D(
                    x=float(pdata[0]),
                    y=float(pdata[1]),
                    z=float(pdata[2]),
                    roll=float(pdata[3]),
                    pitch=float(pdata[4]),
                    yaw=float(pdata[5]),
                )

        return HardwareArmSnapshot(
            enabled=self._enabled[side],
            joints_rad=joints,
            gripper_width_m=gw,
            measured_end_pose=end_pose,
        )

    def _read_piper_sdk(self, side: str, piper: Any) -> HardwareArmSnapshot:
        jmsg = piper.GetArmJointMsgs()
        js = jmsg.joint_state
        joints = [
            mdeg_to_rad(js.joint_1),
            mdeg_to_rad(js.joint_2),
            mdeg_to_rad(js.joint_3),
            mdeg_to_rad(js.joint_4),
            mdeg_to_rad(js.joint_5),
            mdeg_to_rad(js.joint_6),
        ]
        self._last_joints[side] = joints

        gmsg = piper.GetArmGripperMsgs()
        gw = max(0.0, min(self.gripper_max_m, um_to_meters(gmsg.gripper_state.grippers_angle)))
        self._last_gripper_m[side] = gw

        emsg = piper.GetArmEndPoseMsgs()
        ep = emsg.end_pose
        end_pose = Pose6D(
            x=um_to_meters(ep.X_axis),
            y=um_to_meters(ep.Y_axis),
            z=um_to_meters(ep.Z_axis),
            roll=mdeg_to_rad(ep.RX_axis),
            pitch=mdeg_to_rad(ep.RY_axis),
            yaw=mdeg_to_rad(ep.RZ_axis),
        )
        return HardwareArmSnapshot(
            enabled=self._enabled[side],
            joints_rad=joints,
            gripper_width_m=gw,
            measured_end_pose=end_pose,
        )

    def send_joint_target(self, side: str, joints_rad: list[float], speed_ratio: float = 0.5) -> None:
        q = [float(v) for v in joints_rad[:6]]
        if len(q) < 6:
            raise ValueError(f"Expected 6 joint angles for {side} arm, got {len(q)}")
        speed_pct = max(5, min(100, int(round(speed_ratio * 100.0))))

        with self._lock:
            self._last_joints[side] = q
            if self.driver == "piper_ros" and self._ros is not None:
                self._ros.publish_arm_joints(side, q, None)
                return

            handle = self._handles.get(side)
            if handle is None:
                return

            if self.driver == "pyagxarm":
                if hasattr(handle, "set_speed_percent"):
                    handle.set_speed_percent(speed_pct)
                if hasattr(handle, "move_j"):
                    handle.move_j(q)
            elif self.driver == "piper_sdk":
                handle.MotionCtrl_2(0x01, 0x01, speed_pct, 0x00)
                handle.JointCtrl(*(rad_to_mdeg(v) for v in q))

    def send_end_pose_target(self, side: str, pose: Pose6D, speed_ratio: float = 0.5) -> None:
        speed_pct = max(5, min(100, int(round(speed_ratio * 100.0))))
        with self._lock:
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

    def set_gripper(self, side: str, width_m: float) -> None:
        clamped = max(0.0, min(self.gripper_max_m, float(width_m)))
        with self._lock:
            self._last_gripper_m[side] = clamped
            if self.driver == "piper_ros" and self._ros is not None:
                self._ros.publish_arm_joints(side, self._last_joints[side], clamped)
                return

            handle = self._handles.get(side)
            if handle is None:
                return
            if self.driver == "pyagxarm":
                effector = self._effectors.get(side)
                if effector is not None and hasattr(effector, "move_gripper_m"):
                    effector.move_gripper_m(value=clamped, force=self.gripper_force_n)
                elif hasattr(handle, "move_gripper_m"):
                    handle.move_gripper_m(value=clamped, force=self.gripper_force_n)
                elif hasattr(handle, "move_gripper"):
                    handle.move_gripper(width=clamped, force=self.gripper_force_n)
            elif self.driver == "piper_sdk":
                handle.GripperCtrl(meters_to_um(clamped), int(round(self.gripper_force_n * 1000.0)), 0x01, 0)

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
