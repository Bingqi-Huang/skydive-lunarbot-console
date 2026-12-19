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
        )

    def set_gripper(self, side: str, width_m: float) -> None:
        clamped = max(0.0, min(self.gripper_max_m, float(width_m)))
        self._last_gripper_m[side] = clamped
        self.gripper_cmds.append((side, clamped))

    def set_lift_height_m(self, height_m: float) -> None:
        super().set_lift_height_m(height_m)
        self.lift_cmds.append(self._lift_height_m)


def _make_real_cfg() -> dict:
    cfg = load_robot_config()
    cfg["backend"]["mode"] = "real"
    cfg["backend"]["ros_distro"] = "humble"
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
    lx0 = s0.left_arm.end_pose.x
    rz0 = s0.right_arm.end_pose.z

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

    # Presets, gripper, lift, and E-Stop
    backend.handle_command(CommandEnvelope(request_id="pr", payload=ArmPresetCommand(arm="both", preset="home")))
    backend.handle_command(CommandEnvelope(request_id="gr", payload=ArmGripperCommand(arm="left", action="close")))
    backend.handle_command(CommandEnvelope(request_id="lf", payload=LiftCommand(mode="preset", preset="high")))
    assert arms.gripper_cmds[-1] == ("left", 0.012)
    assert arms.lift_cmds[-1] == 0.45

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
    adapter = PiperXHardwareAdapter(cfg)
    assert adapter.gripper_max_m == 0.10
    adapter.connect()

    assert created["can_left"]["robot"] == "piper_x"
    assert created["can_left"]["firmeware_version"] == "default"
    assert created["can_left"]["interface"] == "socketcan"
    assert ("can_left", "agx_gripper") in calls["init_effector"]
    assert ("can_right", "agx_gripper") in calls["init_effector"]

    # Gripper uses 0-100 mm via effector.move_gripper_m & reads .msg.value
    adapter.set_gripper("left", 0.10)
    assert calls["move_gripper_m"][-1] == ("can_left", 0.10, 1.0)
    snap = adapter.read_arm_state("left")
    assert snap.gripper_width_m == 0.10 and snap.enabled is True

    # E-Stop calls damped electronic_emergency_stop(), never disable()
    adapter.stop_all()
    assert set(calls["electronic_emergency_stop"]) == {"can_left", "can_right"}

    # Re-enable after estop resets before enabling
    adapter.enable_all()
    assert set(calls["reset"]) == {"can_left", "can_right"}
    assert adapter.read_arm_state("left").enabled is True

    adapter.close()
    assert set(calls["disconnect"]) == {"can_left", "can_right"}


def test_official_piperx_presets_mirror_symmetric_and_in_workspace() -> None:
    cfg = _make_real_cfg()
    ros = FakeRosAdapter(cfg)
    arms = FakePiperXAdapter(cfg, ros_adapter=ros)
    backend = RealRobotBackend(cfg, ros_adapter=ros, arm_adapter=arms)
    backend.start()

    home_t = backend.get_telemetry()
    assert abs(home_t.left_arm.end_pose.x - home_t.right_arm.end_pose.x) < 1e-3
    assert abs(home_t.left_arm.end_pose.y + home_t.right_arm.end_pose.y) < 1e-3
    assert abs(home_t.left_arm.end_pose.z - home_t.right_arm.end_pose.z) < 1e-3
    assert abs(home_t.left_arm.end_pose.x - 0.3299) < 2e-3

    # Stow preset stays inside left/right workspace bounds with safe clearance
    backend.handle_command(CommandEnvelope(request_id="stow", payload=ArmPresetCommand(arm="both", preset="stow")))
    stow_t = backend.get_telemetry()
    for side, arm_state in (("left", stow_t.left_arm), ("right", stow_t.right_arm)):
        ws_min = cfg["arms"][side]["workspace_min"]
        ws_max = cfg["arms"][side]["workspace_max"]
        assert ws_min[0] <= arm_state.end_pose.x <= ws_max[0]
        assert ws_min[1] <= arm_state.end_pose.y <= ws_max[1]
        assert ws_min[2] <= arm_state.end_pose.z <= ws_max[2]
    assert stow_t.safety.dual_arm_gap_m > cfg["safety"]["dual_arm_min_gap_m"]
    backend.close()
