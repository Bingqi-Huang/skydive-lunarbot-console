"""Tests for real-robot deployment config, systemd unit, shell scripts, docs, and read-only preflight."""

from __future__ import annotations

import configparser
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import pytest
from fastapi.testclient import TestClient

from robot_portal.backends.base import RobotBackend
from robot_portal.backends.ros_nav_adapter import render_placeholder_jpeg
from robot_portal.config import load_robot_config
from robot_portal.kinematics import PiperXKinematics, WholeRobotCollisionChecker
from robot_portal.main import create_portal_app
from scripts.preflight_real_robot import (
    TestClientPortalProbeClient,
    format_report_table,
    is_placeholder_jpeg,
    run_preflight,
)
from shared.protocol import (
    ActionReceipt,
    ArmState,
    BaseState,
    CommandEnvelope,
    DepthQueryResponse,
    LiftAxisState,
    LiftState,
    NavState,
    OccupancyMapMeta,
    RemoteMapInfo,
    SafetyState,
    TelemetryFrame,
)

REPO_ROOT = Path(__file__).resolve().parent.parent

SHELL_SCRIPTS = [
    REPO_ROOT / "deploy" / "portal" / "run_portal_venv.sh",
    REPO_ROOT / "deploy" / "nav" / "setup_base_can.sh",
    REPO_ROOT / "deploy" / "nav" / "start_base_lidar.sh",
    REPO_ROOT / "deploy" / "nav" / "start_cartographer.sh",
    REPO_ROOT / "deploy" / "nav" / "start_nav2.sh",
    REPO_ROOT / "deploy" / "nav" / "save_map.sh",
    REPO_ROOT / "scripts" / "install_nav_service.sh",
    REPO_ROOT / "scripts" / "prepare_onboard_wheels.sh",
    REPO_ROOT / "scripts" / "install_all_services.sh",
    REPO_ROOT / "scripts" / "run_mac_real_console.sh",
]


def _make_live_jpeg(seed: int = 42, width: int = 320, height: int = 240) -> bytes:
    rng = np.random.default_rng(seed)
    img = rng.integers(20, 235, size=(height, width, 3), dtype=np.uint8)
    ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
    assert ok
    return buf.tobytes()


class FakeRealPortalBackend(RobotBackend):
    """Configurable in-process fake real-robot backend to verify preflight pass & fail paths."""

    def __init__(
        self,
        *,
        backend_mode: str = "real",
        connected: bool = True,
        remote_maps: list[RemoteMapInfo] | None = None,
        camera_jpegs: dict[str, bytes] | None = None,
        depth_valid: dict[str, bool] | None = None,
        depth_m: float = 1.15,
        lift_online: bool = True,
        lift_initialized: bool = True,
        lift_left_h: float = 0.25,
        lift_right_h: float = 0.25,
        lift_left_fault: bool = False,
        lift_right_fault: bool = False,
        left_joints: list[float] | None = None,
        right_joints: list[float] | None = None,
        left_gripper_fault: str | None = None,
        right_gripper_fault: str | None = None,
        self_collision_active: bool = False,
    ) -> None:
        self.backend_mode = backend_mode
        self.connected = connected
        self.remote_maps = (
            [RemoteMapInfo(id="map-1", name="lab_floor", map_time="2026-12-19 09:00:00")]
            if remote_maps is None
            else remote_maps
        )
        self.camera_jpegs = camera_jpegs or {
            "scene": _make_live_jpeg(1),
            "left_wrist": _make_live_jpeg(2),
            "right_wrist": _make_live_jpeg(3),
        }
        self.depth_valid = depth_valid or {
            "scene": True,
            "left_wrist": True,
            "right_wrist": True,
        }
        self.depth_m = depth_m
        self.lift_online = lift_online
        self.lift_initialized = lift_initialized
        self.lift_left_h = lift_left_h
        self.lift_right_h = lift_right_h
        self.lift_left_fault = lift_left_fault
        self.lift_right_fault = lift_right_fault
        self.left_joints = left_joints if left_joints is not None else [0.0, 0.0, 0.0, 0.64, 0.0, 0.0]
        self.right_joints = right_joints if right_joints is not None else [0.0, 0.0, 0.0, 0.64, 0.0, 0.0]
        self.left_gripper_fault = left_gripper_fault
        self.right_gripper_fault = right_gripper_fault
        self.self_collision_active = self_collision_active

        # Audit counters to guarantee strictly read-only preflight
        self.commands_received: list[CommandEnvelope] = []
        self.estop_called: bool = False
        self.release_estop_called: bool = False

    def start(self) -> None:
        pass

    def close(self) -> None:
        pass

    def step(self, dt: float) -> None:
        pass

    def handle_command(self, envelope: CommandEnvelope) -> ActionReceipt:
        self.commands_received.append(envelope)
        return ActionReceipt(request_id=envelope.request_id, ok=True, cmd=envelope.payload.cmd, message="unexpected")

    def engage_estop(self, reason: str = "operator") -> dict[str, Any]:
        self.estop_called = True
        return {"ok": True}

    def release_estop(self) -> None:
        self.release_estop_called = True

    def get_telemetry(self) -> TelemetryFrame:
        return TelemetryFrame(
            timestamp_ms=int(time.time() * 1000),
            backend_mode=self.backend_mode,  # type: ignore[arg-type]
            connected=self.connected,
            base=BaseState(online=self.connected),
            left_arm=ArmState(
                side="left",
                enabled=False,
                joints_rad=list(self.left_joints),
                gripper_fault=self.left_gripper_fault,
            ),
            right_arm=ArmState(
                side="right",
                enabled=False,
                joints_rad=list(self.right_joints),
                gripper_fault=self.right_gripper_fault,
            ),
            lift=LiftState(
                height_m=0.5 * (self.lift_left_h + self.lift_right_h),
                min_m=0.0,
                max_m=0.69,
                online=self.lift_online,
                initialized=self.lift_initialized,
                left=LiftAxisState(
                    online=self.lift_online,
                    initialized=self.lift_initialized,
                    height_m=self.lift_left_h,
                    target_m=self.lift_left_h,
                    fault=self.lift_left_fault,
                    fault_text="over_load" if self.lift_left_fault else "",
                ),
                right=LiftAxisState(
                    online=self.lift_online,
                    initialized=self.lift_initialized,
                    height_m=self.lift_right_h,
                    target_m=self.lift_right_h,
                    fault=self.lift_right_fault,
                    fault_text="encode_err" if self.lift_right_fault else "",
                ),
            ),
            nav=NavState(active_map_name="lab_floor"),
            safety=SafetyState(
                estop_active=False,
                self_collision_active=self.self_collision_active,
                collision_pairs=["left_arm:right_arm"] if self.self_collision_active else [],
            ),
        )

    def get_map_meta(self) -> OccupancyMapMeta:
        return OccupancyMapMeta(width=100, height=100, resolution=0.05, origin_x=-2.5, origin_y=-2.5)

    def get_map_png(self) -> bytes:
        return b"\x89PNG\r\n\x1a\n"

    def list_remote_maps(self) -> list[RemoteMapInfo]:
        return list(self.remote_maps)

    def get_camera_jpeg(self, camera_id: str, depth: bool = False) -> bytes:
        return self.camera_jpegs[camera_id]

    def query_depth(self, camera_id: str, u: float, v: float) -> DepthQueryResponse:
        if not self.depth_valid.get(camera_id, False):
            return DepthQueryResponse(camera_id=camera_id, u=u, v=v, valid=False)
        return DepthQueryResponse(
            camera_id=camera_id,
            u=u,
            v=v,
            depth_m=self.depth_m,
            point_cam_xyz=[0.0, 0.0, self.depth_m],
            valid=True,
        )


def test_real_config_loads_and_matches_hardware_topology(monkeypatch: pytest.MonkeyPatch) -> None:
    for var in (
        "LUNARBOT_CONFIG",
        "PORTAL_HOST",
        "PORTAL_PORT",
        "MAC_CONSOLE_HOST",
        "MAC_CONSOLE_PORT",
        "LUNARBOT_BACKEND",
        "LUNARBOT_NAV_DRIVER",
        "LUNARBOT_NAVIS_HOST",
        "LUNARBOT_ARMS_DRIVER",
        "LUNARBOT_LIFT_DRIVER",
    ):
        monkeypatch.delenv(var, raising=False)

    cfg_path = REPO_ROOT / "configs" / "lunarbot-mini.real.yaml"
    assert cfg_path.is_file()
    cfg = load_robot_config(cfg_path)

    # Network & backend
    assert cfg["network"]["portal_host"] == "0.0.0.0"
    assert cfg["network"]["portal_port"] == 8100
    assert cfg["backend"]["mode"] == "real"
    assert cfg["backend"]["nav_driver"] == "navis"
    assert cfg["backend"]["camera_driver"] == "ros_realsense"
    assert cfg["backend"]["ros_distro"] == "humble"

    # Navis
    assert cfg["navis"]["host"] == "192.168.1.102"
    assert cfg["navis"]["http_port"] == 80
    assert cfg["navis"]["api_prefix"] == "/apiUrl"
    assert cfg["navis"]["ws_port"] == 9090
    assert cfg["navis"]["username"] == "agilex"
    assert cfg["navis"]["password_encoded"] == "NTdhMTE5NGNiMDczY2U4YjNiYjM2NWU0YjgwNWE5YWU="
    assert cfg["navis"]["auto_mapping_on_explore"] is True

    # Lift
    assert cfg["lift"]["driver"] == "ids850pro_ros2"
    assert cfg["lift"]["min_height_m"] == pytest.approx(0.0)
    assert cfg["lift"]["max_height_m"] == pytest.approx(0.69)
    assert cfg["lift"]["left_namespace"] == "/lift/left/ids850pro"
    assert cfg["lift"]["right_namespace"] == "/lift/right/ids850pro"
    assert cfg["lift"]["presets"] == {"travel": 0.0, "table": 0.40, "high": 0.60}

    # Arms
    assert cfg["arms"]["driver"] == "pyagxarm"
    assert cfg["arms"]["pyagxarm_robot"] == "piper_x"
    assert cfg["arms"]["tcp_offset_z_m"] == pytest.approx(0.1425)
    assert cfg["arms"]["gripper_force_n"] == pytest.approx(1.2)
    assert cfg["arms"]["presets"]["fold"] == [0.0, 0.0, 0.0, 0.64, 0.0, 0.0]
    assert cfg["arms"]["mount_left_in_base_link"] == [0.4155, 0.201, 0.111998]
    assert cfg["arms"]["mount_right_in_base_link"] == [0.4155, -0.201, 0.111998]
    assert cfg["arms"]["left"]["can_interface"] == "can_left"
    assert cfg["arms"]["right"]["can_interface"] == "can_right"

    # Cameras
    cams = cfg["cameras"]
    assert cams["scene"]["width"] == 1280 and cams["scene"]["height"] == 720
    assert cams["scene"]["rgb_topic"] == "/camera_f/color/image_raw"
    assert cams["scene"]["depth_topic"] == "/camera_f/aligned_depth_to_color/image_raw"
    assert cams["left_wrist"]["width"] == 848 and cams["left_wrist"]["height"] == 480
    assert cams["left_wrist"]["rgb_topic"] == "/camera_l/color/image_raw"
    assert cams["left_wrist"]["depth_topic"] == "/camera_l/aligned_depth_to_color/image_raw"
    assert cams["right_wrist"]["width"] == 848 and cams["right_wrist"]["height"] == 480
    assert cams["right_wrist"]["rgb_topic"] == "/camera_r/color/image_raw"
    assert cams["right_wrist"]["depth_topic"] == "/camera_r/aligned_depth_to_color/image_raw"

    # Kinematics & self-collision checker initialize cleanly from this config
    kin = PiperXKinematics.from_config(cfg)
    checker = WholeRobotCollisionChecker(cfg, kin)
    fold_q = kin.get_preset_joints("left", "fold")
    # PiperXKinematics applies a 0.5 deg (~0.0087 rad) soft joint-limit margin on J2/J3 boundaries
    assert np.allclose(fold_q, [0.0, 0.0, 0.0, 0.64, 0.0, 0.0], atol=0.01)
    assert fold_q[3] == pytest.approx(0.64)
    assert checker.compute_dual_arm_tcp_gap(fold_q, kin.get_preset_joints("right", "fold")) > 0.08


@pytest.mark.parametrize("script_path", SHELL_SCRIPTS, ids=lambda p: p.name)
def test_shell_scripts_pass_bash_syntax_check(script_path: Path) -> None:
    assert script_path.is_file()
    res = subprocess.run(["bash", "-n", str(script_path)], capture_output=True, text=True, check=False)
    assert res.returncode == 0, f"bash -n failed for {script_path}:\n{res.stderr}"


def test_run_portal_venv_dry_run() -> None:
    script = REPO_ROOT / "deploy" / "portal" / "run_portal_venv.sh"
    res = subprocess.run(["bash", str(script), "--dry-run"], capture_output=True, text=True, check=False)
    assert res.returncode == 0, res.stderr
    out = res.stdout
    assert "ROS_DOMAIN_ID=222" in out
    assert "ROS_LOCALHOST_ONLY=1" in out
    assert "LUNARBOT_BACKEND=real" in out
    assert "configs/lunarbot-mini.real.yaml" in out
    assert "/opt/ros/humble/setup.bash" in out
    assert "agilex_ws/install/setup.bash" in out
    assert "ids850pro_ws/install/local_setup.bash" in out
    assert ".venv-portal/bin/python" in out
    assert "-m robot_portal.main" in out


def test_prepare_onboard_wheels_dry_run_and_no_mujoco() -> None:
    script = REPO_ROOT / "scripts" / "prepare_onboard_wheels.sh"

    res_dl = subprocess.run(
        ["bash", str(script), "--download-only", "--dry-run"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert res_dl.returncode == 0, res_dl.stderr
    assert "manylinux2014_x86_64" in res_dl.stdout
    assert "--python-version 3.10" in res_dl.stdout
    assert "fastapi" in res_dl.stdout
    assert "opencv-python-headless" in res_dl.stdout
    # Ensure mujoco is never requested for download
    for line in res_dl.stdout.splitlines():
        if line.strip().startswith("| "):
            assert "mujoco" not in line.lower()

    res_sync = subprocess.run(
        ["bash", str(script), "--sync", "--dry-run"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert res_sync.returncode == 0, res_sync.stderr
    assert "lunarbot-mini-pc" in res_sync.stdout
    assert "--system-site-packages" in res_sync.stdout
    assert "--no-index" in res_sync.stdout
    assert "--find-links" in res_sync.stdout


def test_install_all_services_dry_run_safety_defaults() -> None:
    script = REPO_ROOT / "scripts" / "install_all_services.sh"

    # Default (safety-first: --no-start)
    res_default = subprocess.run(
        ["bash", str(script), "--dry-run"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert res_default.returncode == 0, res_default.stderr
    out = res_default.stdout
    for unit in (
        "lunarbot-arms-can.service",
        "lunarbot-base-can.service",
        "lunarbot-base-lidar.service",
        "lunarbot-slam.service",
        "lunarbot-nav2.service",
        "lunarbot-cameras.service",
        "lunarbot-lift.service",
        "lunarbot-lift-rezero.service",
        "lunarbot-portal.service",
    ):
        assert unit in out
    assert "started=0" in out
    assert "systemctl restart lunarbot-portal.service" not in out

    # Explicit --no-start
    res_no_start = subprocess.run(
        ["bash", str(script), "--no-start", "--dry-run"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert res_no_start.returncode == 0, res_no_start.stderr
    assert "started=0" in res_no_start.stdout

    # Explicit --start prints safety warning and restart commands
    res_start = subprocess.run(
        ["bash", str(script), "--start", "--dry-run"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert res_start.returncode == 0, res_start.stderr
    assert "SAFETY WARNING" in res_start.stdout
    assert "started=1" in res_start.stdout
    assert "systemctl restart lunarbot-portal.service" in res_start.stdout


def test_run_mac_real_console_dry_run() -> None:
    script = REPO_ROOT / "scripts" / "run_mac_real_console.sh"
    res = subprocess.run(["bash", str(script), "--dry-run"], capture_output=True, text=True, check=False)
    assert res.returncode == 0, res.stderr
    out = res.stdout
    assert "PORTAL_HOST=192.168.1.148" in out
    assert "PORTAL_PORT=8100" in out
    assert "http://127.0.0.1:8000" in out
    assert "configs/lunarbot-mini.real.yaml" in out
    assert "mac_console.main" in out


def test_lunarbot_portal_systemd_unit_ini() -> None:
    unit_path = REPO_ROOT / "deploy" / "portal" / "lunarbot-portal.service"
    assert unit_path.is_file()

    parser = configparser.ConfigParser(interpolation=None, strict=False)
    parser.read(unit_path, encoding="utf-8")

    assert set(parser.sections()) == {"Unit", "Service", "Install"}

    after_tokens = set(parser.get("Unit", "After").split())
    wants_tokens = set(parser.get("Unit", "Wants").split())
    expected_deps = {
        "lunarbot-base-can.service",
        "lunarbot-base-lidar.service",
        "lunarbot-slam.service",
        "lunarbot-arms-can.service",
        "lunarbot-cameras.service",
        "lunarbot-lift.service",
    }
    assert "network-online.target" in after_tokens
    assert expected_deps.issubset(after_tokens)
    assert expected_deps.issubset(wants_tokens)

    assert parser.get("Service", "User") == "agilex"
    assert parser.get("Service", "Restart") == "on-failure"
    assert parser.get("Service", "RestartSec") == "3"
    assert parser.get("Service", "ExecStart").endswith("deploy/portal/run_portal_venv.sh")
    assert parser.get("Install", "WantedBy") == "multi-user.target"


def test_lunarbot_nav_systemd_units_and_installer_dry_run() -> None:
    nav_dir = REPO_ROOT / "deploy" / "nav"
    for unit_name in (
        "lunarbot-base-can.service",
        "lunarbot-base-lidar.service",
        "lunarbot-slam.service",
        "lunarbot-nav2.service",
    ):
        unit_path = nav_dir / unit_name
        assert unit_path.is_file(), f"Missing {unit_name}"
        parser = configparser.ConfigParser(interpolation=None, strict=False)
        parser.read(unit_path, encoding="utf-8")
        assert set(parser.sections()) == {"Unit", "Service", "Install"}

    # Verify SLAM and Nav2 mutually conflict so both never drive /map or TF simultaneously
    slam_ini = configparser.ConfigParser(interpolation=None, strict=False)
    slam_ini.read(nav_dir / "lunarbot-slam.service", encoding="utf-8")
    assert "lunarbot-nav2.service" in slam_ini.get("Unit", "Conflicts")

    nav2_ini = configparser.ConfigParser(interpolation=None, strict=False)
    nav2_ini.read(nav_dir / "lunarbot-nav2.service", encoding="utf-8")
    assert "lunarbot-slam.service" in nav2_ini.get("Unit", "Conflicts")

    installer = REPO_ROOT / "scripts" / "install_nav_service.sh"
    res = subprocess.run(["bash", str(installer), "--dry-run"], capture_output=True, text=True, check=False)
    assert res.returncode == 0, res.stderr
    assert "lunarbot-base-can.service" in res.stdout
    assert "lunarbot-base-lidar.service" in res.stdout
    assert "lunarbot-slam.service" in res.stdout
    assert "lunarbot-nav2.service" in res.stdout


def test_preflight_all_pass_and_strictly_read_only() -> None:
    backend = FakeRealPortalBackend()
    app = create_portal_app(backend)

    with TestClient(app) as client:
        probe = TestClientPortalProbeClient(client)
        report = run_preflight(probe, portal_url="http://192.168.1.148:8100", expected_mode="real")

    assert report.passed is True
    assert len(report.checks) == 5
    assert all(c.passed for c in report.checks), [c for c in report.checks if not c.passed]

    # Strictly read-only invariant
    assert backend.commands_received == []
    assert backend.estop_called is False
    assert backend.release_estop_called is False

    table = format_report_table(report)
    assert "ALL 5 CHECKS PASSED" in table
    assert "1. Portal Health" in table
    assert "5. Dual PiPER-X Arms" in table


def test_preflight_detects_each_failure_mode() -> None:
    # 1. Wrong backend_mode
    b_mode = FakeRealPortalBackend(backend_mode="mock")
    with TestClient(create_portal_app(b_mode)) as client:
        rep = run_preflight(TestClientPortalProbeClient(client), expected_mode="real")
    assert rep.passed is False
    assert rep.checks[0].passed is False
    assert all(c.passed for c in rep.checks[1:])

    # 2. Navis disconnected / empty remote maps
    b_navis = FakeRealPortalBackend(connected=False, remote_maps=[])
    with TestClient(create_portal_app(b_navis)) as client:
        rep = run_preflight(TestClientPortalProbeClient(client), expected_mode="real")
    assert rep.passed is False
    assert rep.checks[1].passed is False
    assert "connected=False" in rep.checks[1].summary

    # 3. Camera placeholder JPEG & invalid depth
    ph_jpg = render_placeholder_jpeg("left_wrist", "WAITING FOR ROS2 REALSENSE RGB")
    assert is_placeholder_jpeg("left_wrist", ph_jpg)[0] is True
    b_cam = FakeRealPortalBackend(
        camera_jpegs={
            "scene": _make_live_jpeg(10),
            "left_wrist": ph_jpg,
            "right_wrist": _make_live_jpeg(11),
        },
        depth_valid={"scene": True, "left_wrist": True, "right_wrist": False},
    )
    with TestClient(create_portal_app(b_cam)) as client:
        rep = run_preflight(TestClientPortalProbeClient(client), expected_mode="real")
    assert rep.passed is False
    assert rep.checks[2].passed is False
    assert "left_wrist" in rep.checks[2].summary
    assert "right_wrist" in rep.checks[2].summary

    # 4. Lift uninitialized / fault / out of range
    b_lift = FakeRealPortalBackend(lift_initialized=False, lift_left_fault=True, lift_right_h=0.85)
    with TestClient(create_portal_app(b_lift)) as client:
        rep = run_preflight(TestClientPortalProbeClient(client), expected_mode="real")
    assert rep.passed is False
    assert rep.checks[3].passed is False
    assert "initialized=False" in rep.checks[3].summary
    assert "fault=True" in rep.checks[3].summary

    # 5. Arm gripper fault, self collision, implausible joints
    b_arm = FakeRealPortalBackend(
        left_joints=[9.5, 0.0, 0.0, 0.64, 0.0, 0.0],
        right_gripper_fault="motor_overcurrent",
        self_collision_active=True,
    )
    with TestClient(create_portal_app(b_arm)) as client:
        rep = run_preflight(TestClientPortalProbeClient(client), expected_mode="real")
    assert rep.passed is False
    assert rep.checks[4].passed is False
    assert "motor_overcurrent" in rep.checks[4].summary
    assert "self_collision_active=True" in rep.checks[4].summary


def test_preflight_cli_mock_check_smoke() -> None:
    script = REPO_ROOT / "scripts" / "preflight_real_robot.py"
    res = subprocess.run(
        [sys.executable, str(script), "--mock-check"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert res.returncode == 0, res.stderr
    assert "ALL 5 CHECKS PASSED" in res.stdout
    assert "1. Portal Health" in res.stdout
    assert "2. Navis Host" in res.stdout
    assert "3. 3x RealSense Cameras" in res.stdout
    assert "4. Dual Lift Columns" in res.stdout
    assert "5. Dual PiPER-X Arms" in res.stdout


def test_real_bringup_doc_follows_device_naming_rules() -> None:
    doc = REPO_ROOT / "docs" / "hardware" / "real-bringup.md"
    assert doc.is_file()
    text = doc.read_text(encoding="utf-8")
    for required in (
        "车载路由器（`192.168.1.129`）",
        "主工控机（`192.168.1.148`）",
        "Navis 导航主机（`192.168.1.102`）",
        "激光雷达（`192.168.1.200`）",
        "主臂遥操电脑",
        "configs/lunarbot-mini.real.yaml",
        "scripts/prepare_onboard_wheels.sh",
        "scripts/install_all_services.sh",
        "scripts/preflight_real_robot.py",
        "scripts/run_mac_real_console.sh",
    ):
        assert required in text, f"Missing expected phrase in real-bringup.md: {required}"
