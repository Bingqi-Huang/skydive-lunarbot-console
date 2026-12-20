"""Tests for RealRobotBackend, RosNavAdapter sensor/map conversions & PiperXHardwareAdapter."""

from __future__ import annotations

import math
import struct
import time
from pathlib import Path

import cv2
import numpy as np
from fastapi.testclient import TestClient

from mac_console.main import create_console_app
from robot_portal.backends import PiperXHardwareAdapter, RealRobotBackend, RosNavAdapter
from robot_portal.backends.piperx_adapter import (
    HardwareArmSnapshot,
    mdeg_to_rad,
    meters_to_um,
    rad_to_mdeg,
    um_to_meters,
)
from robot_portal.backends.ros_nav_adapter import (
    decode_depth_image,
    decode_ros_image_to_bgr,
    laserscan_to_sectors,
    occupancy_grid_to_png,
    parse_pointcloud2_xyz,
    pointcloud_xyz_to_sectors,
    query_depth_from_array,
    render_depth_preview_jpeg,
)
from robot_portal.config import load_robot_config
from robot_portal.main import create_portal_app
from shared.protocol import (
    ArmGripperCommand,
    ArmPresetCommand,
    ArmTwistCommand,
    BaseMoveCommand,
    CommandEnvelope,
    EStopCommand,
    LiftCommand,
    NavCancelCommand,
    NavGoalCommand,
    Pose2D,
)


class FakeRosAdapter(RosNavAdapter):
    """Hardware-free RosNavAdapter recording outgoing ROS commands."""

    def __init__(self, config: dict) -> None:
        super().__init__(config)
        self.cmd_vel_history: list[tuple[float, float, float]] = []
        self.nav_goals: list[tuple[float, float, float]] = []
        self.nav_cancels: int = 0
        self.lift_targets: list[float] = []

        self._pub_cmd_vel = lambda vx, vy, wz: self.cmd_vel_history.append((vx, vy, wz))
        self._pub_nav_goal = lambda x, y, yaw: self.nav_goals.append((x, y, yaw))
        self._pub_nav_cancel = lambda: setattr(self, "nav_cancels", self.nav_cancels + 1)
        self._pub_lift = lambda h: self.lift_targets.append(h)

    def connect(self) -> None:
        self._connected = True

    def close(self) -> None:
        self._connected = False


class FakePiperXAdapter(PiperXHardwareAdapter):
    """Hardware-free dual PiperX adapter with toggleable encoder tracking."""

    def __init__(self, config: dict, ros_adapter: RosNavAdapter | None = None) -> None:
        super().__init__(config, ros_adapter=ros_adapter)
        self.joint_cmds: list[tuple[str, list[float], float]] = []
        self.gripper_cmds: list[tuple[str, float]] = []
        self.gripper_force_cmds: list[tuple[str, float, float | None]] = []
        self.sim_gripper_force_n: dict[str, float] = {"left": 0.0, "right": 0.0}
        self.sim_gripper_fault: dict[str, str] = {"left": "", "right": ""}
        self.lift_cmds: list[float] = []
        self.stop_calls: int = 0
        self.enable_calls: int = 0
        self.freeze_encoders: dict[str, bool] = {"left": False, "right": False}

    def connect(self) -> None:
        self._enabled = {"left": True, "right": True}
        self._connected = True

    def close(self) -> None:
        self.stop_all()
        self._connected = False

    def enable_all(self) -> None:
        self.enable_calls += 1
        self._enabled = {"left": True, "right": True}

    def stop_all(self) -> None:
        self.stop_calls += 1
        self._enabled = {"left": False, "right": False}

    def send_joint_target(self, side: str, joints_rad: list[float], speed_ratio: float = 0.5) -> None:
        q = [float(v) for v in joints_rad[:6]]
        self.joint_cmds.append((side, q, speed_ratio))
        if not self.freeze_encoders[side]:
            self._last_joints[side] = q

    def read_arm_state(self, side: str) -> HardwareArmSnapshot:
        return HardwareArmSnapshot(
            enabled=self._enabled[side],
            joints_rad=list(self._last_joints[side]),
            gripper_width_m=self._last_gripper_m[side],
            gripper_force_n=self.sim_gripper_force_n[side],
            gripper_fault=self.sim_gripper_fault[side],
        )

    def set_gripper(self, side: str, width_m: float, force_n: float | None = None) -> None:
        clamped = max(0.0, min(self.gripper_max_m, float(width_m)))
        self._last_gripper_m[side] = clamped
        self.gripper_cmds.append((side, clamped))
        self.gripper_force_cmds.append((side, clamped, force_n))

    def set_lift_height_m(self, height_m: float) -> None:
        super().set_lift_height_m(height_m)
        self.lift_cmds.append(self._lift_height_m)


def _make_real_cfg() -> dict:
    cfg = load_robot_config()
    cfg["backend"]["mode"] = "real"
    cfg["backend"]["ros_distro"] = "humble"
    cfg["lift"]["driver"] = "ros_topic"
    return cfg


def test_ros_sensor_and_map_conversions() -> None:
    # 1. OccupancyGrid (height=4, width=6): row 0 is ROS bottom-left -> PNG bottom row
    grid = np.full((4, 6), 0, dtype=np.int16)  # free -> 254
    grid[0, 0] = 100  # occupied at bottom-left -> 0
    grid[3, 5] = -1   # unknown at top-right -> 205
    png = occupancy_grid_to_png(grid.ravel(), width=6, height=4)
    assert png.startswith(b"\x89PNG")
    decoded = cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_GRAYSCALE)
    assert decoded.shape == (4, 6)
    assert decoded[3, 0] == 0    # flipped from row 0
    assert decoded[0, 5] == 205  # flipped from row 3
    assert decoded[2, 2] == 254

    # 2. 2D LaserScan -> 8 sectors + map XY
    n_beams = 8
    ranges = [0.35, 1.1, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0]
    pose = Pose2D(x=1.0, y=2.0, yaw=math.pi / 2.0)
    sectors, scan_xy = laserscan_to_sectors(
        ranges, angle_min=0.0, angle_increment=(2.0 * math.pi) / n_beams, robot_pose=pose, max_points=8
    )
    assert sectors == [0.35, 1.1, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0]
    assert len(scan_xy) == 8
    # Beam 0 (body +X = 0.35m) at yaw=+90deg maps to (1.0, 2.35)
    assert abs(scan_xy[0][0] - 1.0) < 1e-2 and abs(scan_xy[0][1] - 2.35) < 1e-2

    # 3. Packed PointCloud2 -> XYZ -> height-filtered 8 sectors
    pts = [
        (0.40, 0.00, 0.01),   # floor point (ignored < z_min=0.10)
        (0.50, 0.00, 2.10),   # ceiling point (ignored > z_max=1.40)
        (0.42, 0.00, 0.45),   # real obstacle straight ahead (F = idx 0)
        (0.00, 1.25, 0.55),   # obstacle to the left (L = idx 2)
    ]
    buf = b"".join(struct.pack("<ffff", x, y, z, 1.0) for x, y, z in pts)
    parsed = parse_pointcloud2_xyz(buf, point_step=16, x_offset=0, y_offset=4, z_offset=8, n_points=len(pts))
    assert parsed.shape == (4, 3)
    pc_sectors, pc_xy = pointcloud_xyz_to_sectors(parsed, Pose2D(), z_min=0.10, z_max=1.40)
    assert abs(pc_sectors[0] - 0.42) < 0.02
    assert abs(pc_sectors[2] - 1.25) < 0.02
    assert len(pc_xy) == 2

    # 4. ROS RGB + Depth decoding + 3x3 median query
    rgb = np.zeros((10, 12, 3), dtype=np.uint8)
    rgb[:, :, 0] = 200  # R channel
    bgr = decode_ros_image_to_bgr(rgb.tobytes(), 12, 10, "rgb8")
    assert bgr[0, 0, 2] == 200 and bgr[0, 0, 0] == 0

    depth_mm = np.full((20, 20), 850, dtype=np.uint16)  # 0.85 m
    depth_mm[10, 10] = 0  # invalid center pixel, neighborhood median should still recover 0.85 m
    d_m = decode_depth_image(depth_mm.tobytes(), 20, 20, "16UC1")
    q = query_depth_from_array("scene", d_m, u=0.5, v=0.5, fov_h_deg=72.0)
    assert q.valid is True and abs((q.depth_m or 0.0) - 0.85) < 1e-3

    depth_f32 = np.full((10, 10), 1.4, dtype=np.float32)
    depth_f32[0, 0] = float("nan")
    d_f32 = decode_depth_image(depth_f32.tobytes(), 10, 10, "32FC1")
    assert d_f32[0, 0] == 0.0 and abs(d_f32[5, 5] - 1.4) < 1e-5
    assert render_depth_preview_jpeg(d_f32).startswith(b"\xff\xd8")

    # 5. AgileX unit conversions
    assert rad_to_mdeg(math.radians(45.0)) == 45000
    assert abs(mdeg_to_rad(45000) - math.radians(45.0)) < 1e-6
    assert meters_to_um(0.05) == 50000
    assert abs(um_to_meters(50000) - 0.05) < 1e-9


def test_real_backend_holonomic_lidar_and_nav_coexistence() -> None:
    cfg = _make_real_cfg()
    ros = FakeRosAdapter(cfg)
    arms = FakePiperXAdapter(cfg, ros_adapter=ros)
    backend = RealRobotBackend(cfg, ros_adapter=ros, arm_adapter=arms)
    backend.start()

    # Clear scan -> full holonomic twist reaches /cmd_vel
    ros.ingest_laserscan([4.0] * 36, angle_min=0.0, angle_increment=2.0 * math.pi / 36)
    res = backend.handle_command(
        CommandEnvelope(
            request_id="b1",
            payload=BaseMoveCommand(vx=0.40, vy=0.20, wz=0.50, duration_s=0.10),
        )
    )
    assert res.ok is True
    assert len(ros.cmd_vel_history) == 1
    assert ros.cmd_vel_history[-1] == (0.40, 0.20, 0.50)

    # Front obstacle closer than 0.45 m blocks forward vx while preserving vy and wz
    front_blocked = [4.0] * 36
    front_blocked[0] = 0.25
    ros.ingest_laserscan(front_blocked, angle_min=0.0, angle_increment=2.0 * math.pi / 36)
    res2 = backend.handle_command(
        CommandEnvelope(
            request_id="b2",
            payload=BaseMoveCommand(vx=0.40, vy=0.20, wz=0.50, duration_s=0.25),
        )
    )
    assert res2.clamped is True
    vx_sent, vy_sent, wz_sent = ros.cmd_vel_history[-1]
    assert vx_sent <= 0.0 and abs(vy_sent - 0.20) < 1e-3 and abs(wz_sent - 0.50) < 1e-3

    # Wait for duration expiration -> step() emits zero cmd_vel ONCE, not repeatedly
    time.sleep(0.28)
    backend.step(0.05)
    assert ros.cmd_vel_history[-1] == (0.0, 0.0, 0.0)
    count_after_stop = len(ros.cmd_vel_history)
    backend.step(0.05)
    backend.step(0.05)
    assert len(ros.cmd_vel_history) == count_after_stop

    # Nav goal must not be fought by zero cmd_vel ticks during step()
    ros.ingest_pose(0.0, 0.0, 0.0)
    backend.handle_command(CommandEnvelope(request_id="n1", payload=NavGoalCommand(x=2.0, y=1.0, yaw=0.0, label="workbench")))
    assert ros.nav_goals == [(2.0, 1.0, 0.0)]
    count_during_nav = len(ros.cmd_vel_history)
    backend.step(0.05)
    assert len(ros.cmd_vel_history) == count_during_nav

    backend.handle_command(CommandEnvelope(request_id="n2", payload=NavCancelCommand()))
    assert ros.nav_cancels == 1
    assert ros.cmd_vel_history[-1] == (0.0, 0.0, 0.0)

    backend.close()


def test_real_backend_dual_arm_diff_ik_guards_and_estop() -> None:
    cfg = _make_real_cfg()
    ros = FakeRosAdapter(cfg)
    arms = FakePiperXAdapter(cfg, ros_adapter=ros)
    backend = RealRobotBackend(cfg, ros_adapter=ros, arm_adapter=arms)
    backend.start()

    ros.ingest_laserscan([4.0] * 36, angle_min=0.0, angle_increment=2.0 * math.pi / 36)
    s0 = backend.get_telemetry()
    assert s0.backend_mode == "real"

    # Unfold from compact physical fold posture to work-ready before Cartesian twist streaming
    backend.handle_command(CommandEnvelope(request_id="unfold_ready", payload=ArmPresetCommand(arm="both", preset="ready")))
    for _ in range(120):
        backend.step(0.05)
    s_ready = backend.get_telemetry()
    lx0 = s_ready.left_arm.end_pose.x
    rz0 = s_ready.right_arm.end_pose.z

    # Stream simultaneous differential twists for both arms
    backend.handle_command(
        CommandEnvelope(request_id="al", payload=ArmTwistCommand(arm="left", vx=0.10, duration_s=0.35))
    )
    backend.handle_command(
        CommandEnvelope(request_id="ar", payload=ArmTwistCommand(arm="right", vz=0.10, duration_s=0.35))
    )
    backend.step(0.05)
    backend.step(0.05)
    backend.step(0.05)

    s1 = backend.get_telemetry()
    assert s1.left_arm.end_pose.x > lx0 + 0.008
    assert s1.right_arm.end_pose.z > rz0 + 0.008
    sent_sides = {cmd[0] for cmd in arms.joint_cmds}
    assert sent_sides == {"left", "right"}

    # Divergence guard: freeze left encoder and drive far away -> setpoint resyncs to measured pose
    arms.freeze_encoders["left"] = True
    frozen_x = backend.get_telemetry().left_arm.end_pose.x
    backend.handle_command(
        CommandEnvelope(request_id="div", payload=ArmTwistCommand(arm="left", vx=0.20, duration_s=1.0))
    )
    for _ in range(10):
        backend.step(0.05)
    assert abs(backend._arm_setpoints["left"].x - frozen_x) < 0.065
    arms.freeze_encoders["left"] = False

    # z_floor_m guard & dual-arm minimum gap guard
    backend.handle_command(CommandEnvelope(request_id="down", payload=ArmTwistCommand(arm="left", vz=-0.20, duration_s=1.0)))
    for _ in range(40):
        backend.step(0.05)
    assert backend.get_telemetry().left_arm.end_pose.z >= cfg["arms"]["left"]["z_floor_m"] - 1e-3

    backend.handle_command(CommandEnvelope(request_id="pr0", payload=ArmPresetCommand(arm="both", preset="home")))
    backend.step(0.05)
    backend.handle_command(CommandEnvelope(request_id="gap", payload=ArmTwistCommand(arm="left", vy=-0.20, duration_s=1.0)))
    for _ in range(30):
        backend.step(0.05)
    assert backend.get_telemetry().safety.dual_arm_gap_m >= cfg["safety"]["dual_arm_min_gap_m"] - 0.015

    # Presets, force-threshold gripper, lift, and E-Stop
    backend.handle_command(CommandEnvelope(request_id="pr", payload=ArmPresetCommand(arm="both", preset="home")))
    backend.handle_command(CommandEnvelope(request_id="go", payload=ArmGripperCommand(arm="left", action="open")))
    backend.handle_command(CommandEnvelope(request_id="gr", payload=ArmGripperCommand(arm="left", action="close", force_n=1.5)))
    backend.handle_command(CommandEnvelope(request_id="lf", payload=LiftCommand(mode="preset", preset="high")))
    assert arms.gripper_force_cmds[-1][0] == "left"
    assert arms.gripper_force_cmds[-1][1] < 0.10
    assert arms.gripper_force_cmds[-1][2] == 1.5
    assert ros.lift_targets[-1] == 0.60
    assert backend.get_telemetry().lift.height_m == 0.60

    backend.handle_command(CommandEnvelope(request_id="es", payload=EStopCommand(engage=True, reason="test")))
    assert arms.stop_calls >= 1
    assert ros.cmd_vel_history[-1] == (0.0, 0.0, 0.0)
    assert backend.get_telemetry().safety.estop_active is True

    backend.close()


def test_real_backend_portal_and_console_fastapi_smoke(tmp_path: Path) -> None:
    cfg = _make_real_cfg()
    ros = FakeRosAdapter(cfg)
    arms = FakePiperXAdapter(cfg, ros_adapter=ros)
    real_backend = RealRobotBackend(cfg, ros_adapter=ros, arm_adapter=arms)

    # Seed ROS map + RGB + 16UC1 depth
    grid = np.zeros((16, 16), dtype=np.int16)
    grid[0, :] = 100
    ros.ingest_map(grid.ravel(), width=16, height=16, resolution=0.05, origin_x=-0.4, origin_y=-0.4)

    bgr = np.full((64, 64, 3), 210, dtype=np.uint8)
    ros.ingest_camera_rgb("scene", bgr)
    depth_mm = np.full((64, 64), 1200, dtype=np.uint16)
    ros.ingest_camera_depth("scene", depth_mm.tobytes(), width=64, height=64, encoding="16UC1")

    portal_app = create_portal_app(backend=real_backend)
    with TestClient(portal_app) as p_client:
        health = p_client.get("/api/health").json()
        assert health["ok"] is True and health["backend_mode"] == "real"
        assert p_client.get("/api/map/image").content.startswith(b"\x89PNG")
        assert p_client.get("/api/cameras/scene/snapshot").content.startswith(b"\xff\xd8")
        dq = p_client.get("/api/cameras/scene/depth_at?u=0.5&v=0.5").json()
        assert dq["valid"] is True and abs(dq["depth_m"] - 1.2) < 1e-3

    console_app = create_console_app(direct_backend=real_backend, data_dir=tmp_path)
    with TestClient(console_app) as c_client:
        state = c_client.get("/api/state").json()
        assert state["telemetry"]["backend_mode"] == "real"
        lm = c_client.post(
            "/api/semantics/annotate",
            json={"name": "real_workbench", "mode": "camera_click", "camera_id": "scene", "u": 0.5, "v": 0.5},
        ).json()
        assert lm["name"] == "real_workbench"


def test_pyagxarm_adapter_uses_official_effector_and_damped_estop(monkeypatch) -> None:
    import sys
    import types
    from types import SimpleNamespace

    created: dict[str, dict] = {}
    calls: dict[str, list] = {}

    class FakeEffector:
        def __init__(self, side: str) -> None:
            self.side = side
            self.width_m = 0.06

        def get_gripper_status(self):
            return SimpleNamespace(msg=SimpleNamespace(value=self.width_m, mode="width", force=1.0))

        def move_gripper_m(self, value: float = 0.0, force: float = 1.0) -> None:
            calls.setdefault("move_gripper_m", []).append((self.side, value, force))
            self.width_m = value

    class FakeArm:
        OPTIONS = SimpleNamespace(EFFECTOR=SimpleNamespace(AGX_GRIPPER="agx_gripper"))

        def __init__(self, cfg: dict) -> None:
            self.cfg = cfg
            self.side = cfg["channel"]
            self.effector = FakeEffector(self.side)
            self._connected = False
            self._enabled = False

        def connect(self) -> None:
            self._connected = True

        def set_tcp_offset(self, pose: list[float]) -> None:
            calls.setdefault("set_tcp_offset", []).append((self.side, list(pose)))

        def disconnect(self) -> None:
            calls.setdefault("disconnect", []).append(self.side)
            self._connected = False

        def init_effector(self, effector_type: str):
            calls.setdefault("init_effector", []).append((self.side, effector_type))
            return self.effector

        def enable(self) -> bool:
            calls.setdefault("enable", []).append(self.side)
            self._enabled = True
            return True

        def reset(self) -> None:
            calls.setdefault("reset", []).append(self.side)
            self._enabled = False

        def electronic_emergency_stop(self) -> None:
            calls.setdefault("electronic_emergency_stop", []).append(self.side)
            self._enabled = False

        def disable(self) -> None:
            raise AssertionError("Must use electronic_emergency_stop() rather than dropping arm via disable()")

        def get_joint_angles(self):
            return SimpleNamespace(msg=[0.55 if "left" in self.side else -0.55, 1.45, -1.25, 0.0, 0.0, 0.0])

        def get_flange_pose(self):
            return SimpleNamespace(msg=[0.33, 0.20 if "left" in self.side else -0.20, 0.39, 0.0, 0.0, 0.0])

    fake_mod = types.ModuleType("pyAgxArm")

    def create_agx_arm_config(robot, comm="can", firmeware_version="default", interface="socketcan", channel="can0"):
        cfg = {
            "robot": robot,
            "comm": comm,
            "firmeware_version": firmeware_version,
            "interface": interface,
            "channel": channel,
        }
        created[channel] = cfg
        return cfg

    class FakeFactory:
        @staticmethod
        def create_arm(cfg):
            return FakeArm(cfg)

    fake_mod.create_agx_arm_config = create_agx_arm_config
    fake_mod.AgxArmFactory = FakeFactory
    monkeypatch.setitem(sys.modules, "pyAgxArm", fake_mod)

    cfg = _make_real_cfg()
    adapter = PiperXHardwareAdapter(cfg, cmd_runner=lambda _cmd: (127, "", "not installed"))
    assert adapter.gripper_max_m == 0.10
    adapter.connect()

    assert created["can_left"]["robot"] == "piper_x"
    assert created["can_left"]["firmeware_version"] == "default"
    assert created["can_left"]["interface"] == "socketcan"
    assert ("can_left", [0.0, 0.0, 0.1425, 0.0, 0.0, 0.0]) in calls["set_tcp_offset"]
    assert ("can_right", [0.0, 0.0, 0.1425, 0.0, 0.0, 0.0]) in calls["set_tcp_offset"]
    assert ("can_left", "agx_gripper") in calls["init_effector"]
    assert ("can_right", "agx_gripper") in calls["init_effector"]

    # Gripper uses 0-100 mm via effector.move_gripper_m & reads .msg.value
    adapter.set_gripper("left", 0.10)
    assert calls["move_gripper_m"][-1] == ("can_left", 0.10, 1.2)
    adapter.set_gripper("left", 0.04, force_n=2.2)
    assert calls["move_gripper_m"][-1] == ("can_left", 0.04, 2.2)
    snap = adapter.read_arm_state("left")
    assert snap.gripper_width_m == 0.04 and snap.enabled is True

    # E-Stop calls damped electronic_emergency_stop(), never disable()
    adapter.stop_all()
    assert set(calls["electronic_emergency_stop"]) == {"can_left", "can_right"}

    # Re-enable after estop resets before enabling
    adapter.enable_all()
    assert set(calls["reset"]) == {"can_left", "can_right"}
    assert adapter.read_arm_state("left").enabled is True

    # Graceful close() must disconnect WITHOUT calling electronic_emergency_stop() or disable()
    # so raised arms keep holding torque across a portal service restart.
    estop_count_before_close = len(calls["electronic_emergency_stop"])
    adapter.close()
    assert set(calls["disconnect"]) == {"can_left", "can_right"}
    assert len(calls["electronic_emergency_stop"]) == estop_count_before_close


def test_official_piperx_presets_mirror_symmetric_and_in_workspace() -> None:
    cfg = _make_real_cfg()
    ros = FakeRosAdapter(cfg)
    arms = FakePiperXAdapter(cfg, ros_adapter=ros)
    backend = RealRobotBackend(cfg, ros_adapter=ros, arm_adapter=arms)
    backend.start()

    # Startup defaults to compact folded posture, mirror-symmetric with 40.2 cm base_link gap
    fold_t = backend.get_telemetry()
    assert fold_t.left_arm.posture_state == "folded"
    assert fold_t.right_arm.posture_state == "folded"
    assert abs(fold_t.left_arm.end_pose.x - fold_t.right_arm.end_pose.x) < 1e-3
    assert abs(fold_t.left_arm.end_pose.y + fold_t.right_arm.end_pose.y) < 1e-3
    assert abs(fold_t.left_arm.end_pose.z - fold_t.right_arm.end_pose.z) < 1e-3
    assert abs(fold_t.left_arm.end_pose.x - 0.2022) < 2e-3
    assert abs(fold_t.left_arm.end_pose.z - 0.0747) < 2e-3
    assert abs(fold_t.safety.dual_arm_gap_m - 0.402) < 2e-3

    # Smooth unfold to ready (home) preset -> high manipulability, mirror-symmetric fingertip TCP
    r_ready = backend.handle_command(CommandEnvelope(request_id="ready", payload=ArmPresetCommand(arm="both", preset="ready")))
    assert r_ready.ok is True
    for _ in range(120):
        backend.step(0.05)
        t = backend.get_telemetry()
        if t.left_arm.posture_state == "ready" and t.right_arm.posture_state == "ready":
            break
    # Sync final waypoint into telemetry
    backend.step(0.05)
    ready_t = backend.get_telemetry()
    assert ready_t.left_arm.posture_state == "ready"
    assert ready_t.right_arm.posture_state == "ready"
    assert abs(ready_t.left_arm.end_pose.x - ready_t.right_arm.end_pose.x) < 1e-3
    assert abs(ready_t.left_arm.end_pose.y + ready_t.right_arm.end_pose.y) < 1e-3
    assert abs(ready_t.left_arm.end_pose.z - ready_t.right_arm.end_pose.z) < 1e-3
    assert abs(ready_t.left_arm.end_pose.x - 0.4702) < 2e-3
    assert ready_t.left_arm.min_singular_value >= 0.13

    # Smooth fold/stow preset stays inside left/right workspace bounds with safe clearance
    r_stow = backend.handle_command(CommandEnvelope(request_id="stow", payload=ArmPresetCommand(arm="both", preset="stow")))
    assert r_stow.ok is True
    for _ in range(120):
        backend.step(0.05)
        t = backend.get_telemetry()
        if t.left_arm.posture_state == "folded" and t.right_arm.posture_state == "folded":
            break
    backend.step(0.05)
    stow_t = backend.get_telemetry()
    assert stow_t.left_arm.posture_state == "folded"
    for side, arm_state in (("left", stow_t.left_arm), ("right", stow_t.right_arm)):
        ws_min = cfg["arms"][side]["workspace_min"]
        ws_max = cfg["arms"][side]["workspace_max"]
        assert ws_min[0] <= arm_state.end_pose.x <= ws_max[0]
        assert ws_min[1] <= arm_state.end_pose.y <= ws_max[1]
        assert ws_min[2] <= arm_state.end_pose.z <= ws_max[2]
    assert stow_t.safety.dual_arm_gap_m > cfg["safety"]["dual_arm_min_gap_m"]
    backend.close()


def test_real_mode_never_imports_mujoco() -> None:
    """Real backend startup must never import or initialize MuJoCo (zero GPU/CPU overhead on robot PC)."""
    import os
    import subprocess
    import sys

    env = dict(os.environ)
    env["LUNARBOT_BACKEND"] = "real"
    code = (
        "import sys; "
        "from robot_portal.config import load_robot_config; "
        "from robot_portal.backends import RealRobotBackend; "
        "from robot_portal.main import create_portal_app; "
        "cfg = load_robot_config(); "
        "cfg['backend']['mode'] = 'real'; "
        "cfg['backend']['nav_driver'] = 'ros'; "
        "cfg['arms']['driver'] = 'noop'; "
        "cfg['lift']['driver'] = 'noop'; "
        "b = RealRobotBackend(cfg); "
        "app = create_portal_app(backend=b); "
        "b.step(0.05); "
        "b.close(); "
        "bad = [m for m in sys.modules if m == 'mujoco' or m.startswith('mujoco.') or 'mujoco_sim' in m or 'mock_backend' in m]; "
        "assert not bad, f'Unexpected MuJoCo/Mock modules loaded in real mode: {bad}'; "
        "print('OK_NO_MUJOCO')"
    )
    proc = subprocess.run([sys.executable, "-c", code], env=env, capture_output=True, text=True, check=True)
    assert "OK_NO_MUJOCO" in proc.stdout


def test_ros_nav_adapter_base_status_initial_pose_and_camera_dedup() -> None:
    """RosNavAdapter exposes base status & /initialpose, and disables duplicate camera subs when camera_hw is active."""
    from shared.protocol import NavInitialPoseCommand

    cfg = _make_real_cfg()
    cfg["backend"]["nav_driver"] = "ros"
    cfg["backend"]["camera_driver"] = "ros_realsense"
    ros = RosNavAdapter(cfg)
    assert ros.subscribe_cameras is True

    # Before any telemetry arrives, base is reported offline
    assert ros.get_base_status()["online"] is False

    # Ingest Ranger SystemState (including decivolt normalization safeguard)
    ros.ingest_base_status(vehicle_state=0, control_mode=1, fault_code=0, battery_voltage_v=551.0)
    bstat = ros.get_base_status()
    assert bstat["online"] is True
    assert bstat["control_mode"] == "can"
    assert bstat["fault_code"] == 0
    assert abs(bstat["battery_voltage_v"] - 55.1) < 1e-6

    # Wire initialpose publisher hook and verify through RealRobotBackend
    published_init: list[tuple[float, float, float]] = []
    ros._pub_initial_pose = lambda x, y, yaw: published_init.append((x, y, yaw))
    ros.connect = lambda: None  # type: ignore[method-assign]
    ros.close = lambda: None  # type: ignore[method-assign]

    arms = FakePiperXAdapter(cfg, ros_adapter=ros)
    backend = RealRobotBackend(cfg, ros_adapter=ros, arm_adapter=arms)
    # RealRobotBackend automatically disables duplicate camera subscriptions on RosNavAdapter
    assert ros.subscribe_cameras is False
    backend.camera_hw = None  # Avoid requiring live rclpy in unit test
    backend.start()

    telem = backend.get_telemetry()
    assert telem.base.online is True
    assert telem.base.control_mode == "can"
    assert abs(telem.base.battery_voltage_v - 55.1) < 1e-6

    receipt = backend.handle_command(
        CommandEnvelope(request_id="init-1", payload=NavInitialPoseCommand(x=1.25, y=-0.5, yaw=0.75))
    )
    assert receipt.ok is True
    assert published_init == [(1.25, -0.5, 0.75)]
    backend.close()


def test_real_backend_odom_deadband_suppresses_stationary_wheel_jitter() -> None:
    """Small rf2o laser-odometry velocity jitter when stationary must not spin or steer digital-twin wheels."""
    cfg = _make_real_cfg()
    ros = FakeRosAdapter(cfg)
    arms = FakePiperXAdapter(cfg, ros_adapter=ros)
    backend = RealRobotBackend(cfg, ros_adapter=ros, arm_adapter=arms)
    backend.start()

    # Typical stationary rf2o jitter (~0.012 m/s, ~0.014 rad/s)
    for vx, vy, wz in ((0.012, 0.0, -0.014), (-0.011, 0.005, 0.012), (0.008, -0.004, -0.009)):
        ros.ingest_odom(0.0, 0.0, 0.0, vx, vy, wz)
        backend.step(0.05)

    telem = backend.get_telemetry()
    assert telem.base.vx == 0.0 and telem.base.vy == 0.0 and telem.base.wz == 0.0
    assert telem.base.steering_mode == "idle"
    assert telem.base.wheel_steering_rad == [0.0, 0.0, 0.0, 0.0]
    assert telem.base.wheel_spin_rad == [0.0, 0.0, 0.0, 0.0]

    # Real motion above deadband still updates wheel kinematics normally
    ros.ingest_odom(0.05, 0.0, 0.0, 0.25, 0.0, 0.0)
    backend.step(0.05)
    telem_moving = backend.get_telemetry()
    assert abs(telem_moving.base.vx - 0.25) < 1e-3
    assert any(abs(s) > 0.01 for s in telem_moving.base.wheel_spin_rad)
    backend.close()


def test_ros_nav_adapter_map_save_list_select_and_reset(tmp_path: Path) -> None:
    """RosNavAdapter supports saving live /map to PGM+YAML, listing, switching to Nav2, and resetting SLAM."""
    ran_cmds: list[list[str]] = []

    def fake_runner(cmd: list[str]) -> tuple[int, str, str]:
        ran_cmds.append(list(cmd))
        return 0, "", ""

    cfg = _make_real_cfg()
    cfg["backend"]["nav_driver"] = "ros"
    cfg["ros"]["maps_dir"] = str(tmp_path)
    ros = RosNavAdapter(cfg, cmd_runner=fake_runner)
    ros.connect = lambda: None  # type: ignore[method-assign]
    ros.close = lambda: None  # type: ignore[method-assign]
    arms = FakePiperXAdapter(cfg, ros_adapter=ros)
    backend = RealRobotBackend(cfg, ros_adapter=ros, arm_adapter=arms)
    backend.camera_hw = None
    backend.start()

    # Seed a live Cartographer OccupancyGrid
    grid = np.zeros((20, 24), dtype=np.int16)
    grid[0, :] = 100
    grid[10, 10] = -1
    ros.ingest_map(grid.ravel(), width=24, height=20, resolution=0.05, origin_x=-0.6, origin_y=-0.5)

    # 1. Save map -> PGM + YAML written, shows up in list_remote_maps()
    save_res = backend.finish_mapping("lab_hall")
    assert save_res["ok"] is True
    assert (tmp_path / "lab_hall.pgm").is_file()
    assert (tmp_path / "lab_hall.yaml").is_file()
    maps = backend.list_remote_maps()
    assert [m.name for m in maps] == ["lab_hall"]

    # 2. Select map with start_nav=True -> updates default.yaml symlink and restarts Nav2
    sel_res = backend.select_remote_map("lab_hall", start_nav=True)
    assert sel_res["ok"] is True
    assert (tmp_path / "default.yaml").is_symlink()
    assert (tmp_path / "default.yaml").resolve() == (tmp_path / "lab_hall.yaml").resolve()
    assert ran_cmds[-1] == ["sudo", "-n", "/usr/bin/systemctl", "restart", "lunarbot-nav2.service"]
    # default.yaml symlink must not duplicate the map entry in list_remote_maps()
    assert [m.name for m in backend.list_remote_maps()] == ["lab_hall"]

    # 3. Reset live map -> restarts lunarbot-slam.service and bumps map version
    ver_before = backend.get_map_meta().version
    reset_res = backend.reset_live_map()
    assert reset_res["ok"] is True
    assert ran_cmds[-1] == ["sudo", "-n", "/usr/bin/systemctl", "restart", "lunarbot-slam.service"]
    assert backend.get_map_meta().version == ver_before + 1
    backend.close()


def test_ros_nav_adapter_auto_can_enable_on_standby_and_rx_stall_guard() -> None:
    """Auto re-enable CAN (0x421) only on clean standby (never in RC/fault), and flag stalled can0 RX offline."""
    cfg = _make_real_cfg()
    cfg["backend"]["nav_driver"] = "ros"
    cfg["ros"]["base_stale_timeout_s"] = 0.5
    enabled_ifaces: list[str] = []
    rx_counter = [100]

    ros = RosNavAdapter(
        cfg,
        can_enable_fn=lambda iface: (enabled_ifaces.append(iface) or True),
        can_rx_reader=lambda _iface: rx_counter[0],
    )

    # 1. While physical remote controller (RC, mode=3) is in control, NEVER send 0x421
    ros.ingest_base_status(vehicle_state=0, control_mode=3, fault_code=0, battery_voltage_v=55.0)
    assert enabled_ifaces == []
    assert ros.get_base_status()["online"] is True
    assert ros.get_base_status()["control_mode"] == "rc"
    assert "遥控器" in ros.get_nav_runtime_status()["status_text"]

    # 2. When remote SWB flips back to CAN -> Ranger enters standby (mode=0) -> auto send 0x421 once
    ros.ingest_base_status(vehicle_state=0, control_mode=0, fault_code=0, battery_voltage_v=55.0)
    assert enabled_ifaces == ["can0"]
    # Rate-limited: immediate duplicate standby frame does not spam 0x421
    ros.ingest_base_status(vehicle_state=0, control_mode=0, fault_code=0, battery_voltage_v=55.0)
    assert enabled_ifaces == ["can0"]

    # 3. Never send 0x421 if fault_code or vehicle_state is non-zero
    ros._last_can_enable_sent_mono = 0.0
    ros.ingest_base_status(vehicle_state=1, control_mode=0, fault_code=0, battery_voltage_v=55.0)
    assert enabled_ifaces == ["can0"]

    # 4. If kernel can0 rx_packets freezes past base_stale_timeout_s, base reports offline even if ROS replays stale msgs
    ros.ingest_base_status(vehicle_state=0, control_mode=1, fault_code=0, battery_voltage_v=55.0)
    assert ros.get_base_status()["online"] is True
    ros._last_can_rx_advance_mono = time.monotonic() - 1.0  # simulate stalled rx_packets > 0.5s
    bstat_stalled = ros.get_base_status()
    assert bstat_stalled["online"] is False
    assert bstat_stalled["control_mode"] == "offline"
    assert "CAN" in ros.get_nav_runtime_status()["status_text"]

    # Once rx_packets advances again, base immediately recovers online
    rx_counter[0] = 105
    assert ros.get_base_status()["online"] is True


def test_real_backend_smooth_base_accel_and_relaxed_real_self_collision() -> None:
    """Real config smoothly ramps base accel/decel (instant E-Stop) and avoids folded-arm vibration false collisions."""
    cfg = load_robot_config("configs/lunarbot-mini.real.yaml")
    cfg["lift"]["driver"] = "noop"
    cfg["arms"]["driver"] = "noop"
    ros = FakeRosAdapter(cfg)
    arms = FakePiperXAdapter(cfg, ros_adapter=ros)
    backend = RealRobotBackend(cfg, ros_adapter=ros, arm_adapter=arms)
    backend.camera_hw = None
    backend.start()

    # 1. Exact real folded resting angles (with J1=-0.15 rad + vibration) must NOT trigger self-collision
    arms._last_joints["left"] = [-0.030, -0.038, 0.042, 0.639, -0.031, -0.006]
    arms._last_joints["right"] = [-0.153, -0.038, 0.043, 0.635, -0.127, 0.061]
    backend.step(0.05)
    t_fold = backend.get_telemetry()
    assert t_fold.safety.self_collision_active is False
    assert t_fold.safety.collision_pairs == []

    # 2. Forward S-curve: soft start (no 20 Hz double-counting) and gentle zero-undershoot deceleration
    ros.ingest_laserscan([4.0] * 36, angle_min=0.0, angle_increment=2.0 * math.pi / 36)
    rec = backend.handle_command(
        CommandEnvelope(request_id="ramp1", payload=BaseMoveCommand(vx=0.35, vy=0.0, wz=0.0, duration_s=1.0))
    )
    assert rec.ok is True
    v_first = ros.cmd_vel_history[-1][0]
    assert 0.0 < v_first < 0.02  # S-curve starts with tiny jerk-limited velocity increment
    for idx in range(10):
        # Simulate 20 Hz frontend streaming: must NOT double-count acceleration
        backend.handle_command(
            CommandEnvelope(request_id=f"hold_{idx}", payload=BaseMoveCommand(vx=0.35, vy=0.0, wz=0.0, duration_s=1.0))
        )
        backend.step(0.05)
    v_mid = ros.cmd_vel_history[-1][0]
    assert v_first < v_mid < 0.25
    for idx in range(25):
        backend.handle_command(
            CommandEnvelope(request_id=f"hold2_{idx}", payload=BaseMoveCommand(vx=0.35, vy=0.0, wz=0.0, duration_s=1.0))
        )
        backend.step(0.05)
    assert abs(ros.cmd_vel_history[-1][0] - 0.35) < 1e-3

    # 3. Normal stop button glides smoothly to 0.0 with gentle decel and zero undershoot
    backend.handle_command(CommandEnvelope(request_id="ramp_stop", payload=BaseMoveCommand(vx=0.0, vy=0.0, wz=0.0)))
    dec_samples = []
    for _ in range(35):
        backend.step(0.05)
        dec_samples.append(ros.cmd_vel_history[-1][0])
    assert dec_samples[0] > 0.30  # Gentle start of deceleration (no sudden brake slam)
    assert min(dec_samples) >= 0.0  # Zero negative undershoot
    assert ros.cmd_vel_history[-1] == (0.0, 0.0, 0.0)

    # 4. Lateral (crab) motion pre-aligns 4WIS pods at 0 mm/s CAN speed, then S-curve ramps and settles
    ros.cmd_vel_history.clear()
    backend.handle_command(
        CommandEnvelope(request_id="lat0", payload=BaseMoveCommand(vx=0.0, vy=0.25, wz=0.0, duration_s=1.0))
    )
    # Initial tick sends sub-LSB hint (0.0005 -> int16(0.5)==0 mm/s on CAN) so wheels turn to +90 deg at standstill
    assert ros.cmd_vel_history[-1] == (0.0, 0.0005, 0.0)
    assert backend.get_telemetry().base.vy == 0.0
    for idx in range(10):
        backend.handle_command(
            CommandEnvelope(request_id=f"lat_a_{idx}", payload=BaseMoveCommand(vx=0.0, vy=0.25, wz=0.0, duration_s=1.0))
        )
        backend.step(0.05)
    # After 0.45s pre-align, lateral velocity begins smooth S-curve ramp
    assert 0.0005 < ros.cmd_vel_history[-1][1] < 0.10
    for idx in range(35):
        backend.handle_command(
            CommandEnvelope(request_id=f"lat_b_{idx}", payload=BaseMoveCommand(vx=0.0, vy=0.25, wz=0.0, duration_s=1.0))
        )
        backend.step(0.05)
    assert abs(ros.cmd_vel_history[-1][1] - 0.25) < 1e-3

    # Release lateral -> S-curve decel to 0 -> standstill settle in +90 deg mode -> clean (0, 0, 0)
    backend.handle_command(CommandEnvelope(request_id="lat_stop", payload=BaseMoveCommand(vx=0.0, vy=0.0, wz=0.0)))
    lat_dec = []
    for _ in range(45):
        backend.step(0.05)
        lat_dec.append(ros.cmd_vel_history[-1])
    assert lat_dec[0][1] > 0.20
    assert (0.0, 0.0005, 0.0) in lat_dec  # Standstill settle held before straightening wheels
    assert ros.cmd_vel_history[-1] == (0.0, 0.0, 0.0)

    # 5. In-place spin pre-aligns +/-45 deg pods at 0 mrad/s CAN speed, then S-curve ramps & settles
    ros.cmd_vel_history.clear()
    backend.handle_command(
        CommandEnvelope(request_id="spin0", payload=BaseMoveCommand(vx=0.0, vy=0.0, wz=0.56, duration_s=1.0))
    )
    assert ros.cmd_vel_history[-1] == (0.0, 0.0, 0.0005)
    for idx in range(45):
        backend.handle_command(
            CommandEnvelope(request_id=f"spin_{idx}", payload=BaseMoveCommand(vx=0.0, vy=0.0, wz=0.56, duration_s=1.0))
        )
        backend.step(0.05)
    assert abs(ros.cmd_vel_history[-1][2] - 0.56) < 1e-3

    # 6. E-Stop bypasses deceleration & settle and zeroes immediately
    backend.engage_estop("test_instant")
    assert ros.cmd_vel_history[-1] == (0.0, 0.0, 0.0)
    backend.close()
