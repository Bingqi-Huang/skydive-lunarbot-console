"""End-to-end FastAPI tests covering robot_portal + mac_console + MockRobotBackend."""

from __future__ import annotations

from pathlib import Path

from fastapi.testclient import TestClient

from mac_console.main import create_console_app
from robot_portal.backends import MockRobotBackend
from robot_portal.config import load_robot_config
from robot_portal.main import create_portal_app


def test_robot_portal_endpoints() -> None:
    cfg = load_robot_config()
    portal_app = create_portal_app(MockRobotBackend(cfg))
    with TestClient(portal_app) as client:
        assert client.get("/api/health").json()["ok"] is True

        meta = client.get("/api/map/meta").json()
        assert meta["width"] == 240 and meta["height"] == 200

        map_png = client.get("/api/map/image")
        assert map_png.status_code == 200
        assert map_png.content.startswith(b"\x89PNG")

        snap_rgb = client.get("/api/cameras/scene/snapshot")
        assert snap_rgb.status_code == 200
        assert snap_rgb.content.startswith(b"\xff\xd8")

        snap_depth = client.get("/api/cameras/left_wrist/snapshot?depth=true")
        assert snap_depth.status_code == 200
        assert snap_depth.content.startswith(b"\xff\xd8")

        depth_at = client.get("/api/cameras/scene/depth_at?u=0.5&v=0.6").json()
        assert depth_at["valid"] is True and depth_at["depth_m"] > 0.1


def test_mac_console_full_workflow(tmp_path: Path) -> None:
    cfg = load_robot_config()
    backend = MockRobotBackend(cfg)
    app = create_console_app(direct_backend=backend, data_dir=tmp_path)

    with TestClient(app) as client:
        # 1. Health & initial state
        h = client.get("/api/health").json()
        assert h["ok"] is True and h["portal_connected"] is True

        s0 = client.get("/api/state").json()
        x0 = s0["telemetry"]["base"]["pose"]["x"]
        y0 = s0["telemetry"]["base"]["pose"]["y"]
        yaw0 = s0["telemetry"]["base"]["pose"]["yaw"]

        # 2. Base continuous holonomic velocity (simultaneous vx, vy, wz)
        r_base = client.post(
            "/api/command",
            json={
                "request_id": "t1",
                "payload": {"cmd": "base_move", "vx": 0.30, "vy": 0.20, "wz": 0.50, "duration_s": 0.30},
            },
        ).json()
        assert r_base["ok"] is True
        backend.step(0.05)
        backend.step(0.05)
        s1 = client.get("/api/state").json()
        assert s1["telemetry"]["base"]["steering_mode"] == "holonomic"
        assert s1["telemetry"]["base"]["pose"]["x"] != x0
        assert s1["telemetry"]["base"]["pose"]["y"] != y0
        assert s1["telemetry"]["base"]["pose"]["yaw"] != yaw0

        # Stop immediately on zero velocity
        client.post(
            "/api/command",
            json={"request_id": "t1_stop", "payload": {"cmd": "base_move", "vx": 0.0, "vy": 0.0, "wz": 0.0}},
        )
        assert client.get("/api/state").json()["telemetry"]["base"]["steering_mode"] == "idle"

        # 3. Unfold from compact real fold posture to ready, then test simultaneous differential twist + gripper + lift
        r_unfold = client.post(
            "/api/command",
            json={"request_id": "t2_ready", "payload": {"cmd": "arm_preset", "arm": "both", "preset": "ready"}},
        ).json()
        assert r_unfold["ok"] is True
        for _ in range(120):
            backend.step(0.05)
        s_ready = client.get("/api/state").json()
        lx0 = s_ready["telemetry"]["left_arm"]["end_pose"]["x"]
        rz0 = s_ready["telemetry"]["right_arm"]["end_pose"]["z"]
        r_arm_l = client.post(
            "/api/command",
            json={"request_id": "t2_l", "payload": {"cmd": "arm_twist", "arm": "left", "vx": 0.10, "duration_s": 0.3}},
        ).json()
        r_arm_r = client.post(
            "/api/command",
            json={"request_id": "t2_r", "payload": {"cmd": "arm_twist", "arm": "right", "vz": 0.10, "duration_s": 0.3}},
        ).json()
        assert r_arm_l["ok"] is True and r_arm_r["ok"] is True
        backend.step(0.05)
        backend.step(0.05)
        s_arms = client.get("/api/state").json()
        assert s_arms["telemetry"]["left_arm"]["end_pose"]["x"] > lx0 + 0.005
        assert s_arms["telemetry"]["right_arm"]["end_pose"]["z"] > rz0 + 0.005

        r_grip = client.post(
            "/api/command",
            json={"request_id": "t3", "payload": {"cmd": "arm_gripper", "arm": "left", "action": "close"}},
        ).json()
        assert r_grip["ok"] is True

        r_lift = client.post(
            "/api/command",
            json={"request_id": "t4", "payload": {"cmd": "lift", "mode": "step", "delta_m": 0.05}},
        ).json()
        assert r_lift["ok"] is True

        # 4. Unified semantic annotation (without source) + map bundle save/load
        lm = client.post(
            "/api/semantics/annotate",
            json={"name": "实验桌", "mode": "camera_click", "camera_id": "scene", "u": 0.5, "v": 0.65},
        ).json()
        assert lm["name"] == "实验桌"
        assert len(client.get("/api/semantics").json()) == 1

        saved = client.post("/api/maps/save", json={"name": "lab_test"}).json()
        assert saved["landmark_count"] == 1
        assert len(client.get("/api/maps").json()) == 1

        # 5. Autonomous nav goal + cancel
        r_nav = client.post(
            "/api/command",
            json={"request_id": "t5", "payload": {"cmd": "nav_goal", "x": -1.5, "y": -2.5, "label": "空地"}},
        ).json()
        assert r_nav["ok"] is True
        assert client.get("/api/state").json()["telemetry"]["nav"]["status"] == "navigating"

        r_cancel = client.post(
            "/api/command",
            json={"request_id": "t6", "payload": {"cmd": "nav_cancel"}},
        ).json()
        assert r_cancel["ok"] is True

        # 6. Page 4 voice tool bus simulation
        v_tag = client.post("/api/voice/simulate", json={"text": "记住前方是茶水间"}).json()
        assert v_tag["tool_called"] == "annotate_semantic_landmark"

        # 7. E-Stop blocks movement until released
        assert client.post("/api/estop").json()["estop_active"] is True
        r_blocked = client.post(
            "/api/command",
            json={"request_id": "t7", "payload": {"cmd": "base_move", "vx": 0.2}},
        ).json()
        assert r_blocked["ok"] is False
        assert client.post("/api/estop/release").json()["estop_active"] is False

        # 8. Browser WebSocket streaming command updates telemetry & receives console_state
        with client.websocket_connect("/ws/console") as ws:
            ws.send_json({"request_id": "stream", "payload": {"cmd": "base_move", "vx": 0.25, "vy": -0.15, "wz": 0.3}})
            msg = ws.receive_json()
            assert msg["type"] == "console_state"
            assert len(msg["landmarks"]) == 2
