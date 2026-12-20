"""Comprehensive unit & integration tests for NavisAdapter, OnlineOccupancyMapper, and E2E portal/console."""

from __future__ import annotations

import asyncio
import base64
import json
import math
import struct
import threading
import time
from pathlib import Path
from typing import Any

import cv2
import httpx
import numpy as np
import websockets
from fastapi.testclient import TestClient

from mac_console.main import create_console_app
from robot_portal.backends import MockRobotBackend, NavisAdapter, OnlineOccupancyMapper, RealRobotBackend
from robot_portal.config import load_robot_config
from robot_portal.main import create_portal_app
from shared.protocol import (
    BaseMoveCommand,
    CommandEnvelope,
    NavCancelCommand,
    NavGoalCommand,
    NavInitialPoseCommand,
    Pose2D,
    RobotModeCommand,
)


def _make_sample_png(width: int = 40, height: int = 30) -> bytes:
    img = np.full((height, width), 254, dtype=np.uint8)
    img[:2, :] = 0
    img[-2:, :] = 0
    img[:, :2] = 0
    img[:, -2:] = 0
    ok, buf = cv2.imencode(".png", img)
    assert ok
    return buf.tobytes()


class FakeNavisHttp:
    """In-memory mock transport emulating Navis /apiUrl HTTP endpoints."""

    def __init__(self) -> None:
        self.valid_token = "tok-initial"
        self.login_calls: list[dict[str, Any]] = []
        self.slam_ops: list[dict[str, Any]] = []
        self.realtime_tasks: list[dict[str, Any]] = []
        self.initial_poses: list[dict[str, Any]] = []
        self.map_list_queries: list[dict[str, str]] = []
        self.force_403_once: bool = False
        self.maps: dict[str, dict[str, Any]] = {
            "xbt": {
                "id": "2",
                "mapName": "xbt",
                "mapTime": "2026-12-10 16:38:37",
                "tasks": ["21"],
                "mapInfo": {
                    "gridWidth": 40,
                    "gridHeight": 30,
                    "originX": -1.0,
                    "originY": -0.75,
                    "resolution": 0.05,
                },
                "png": _make_sample_png(40, 30),
            },
            "agx": {
                "id": "0",
                "mapName": "agx",
                "mapTime": "2026-11-04 11:59:43",
                "tasks": [],
                "mapInfo": {
                    "gridWidth": 40,
                    "gridHeight": 30,
                    "originX": -2.0,
                    "originY": -1.5,
                    "resolution": 0.05,
                },
                "png": _make_sample_png(40, 30),
            },
        }

    def client(self) -> httpx.Client:
        return httpx.Client(
            base_url="http://127.0.0.1/apiUrl",
            transport=httpx.MockTransport(self._handle),
            timeout=5.0,
        )

    def _handle(self, request: httpx.Request) -> httpx.Response:
        path = request.url.path
        if path.startswith("/apiUrl"):
            path = path[len("/apiUrl") :]

        if path == "/user/passport/login":
            body = json.loads(request.content.decode("utf-8"))
            self.login_calls.append(body)
            self.valid_token = f"tok-{len(self.login_calls)}"
            return httpx.Response(200, json={"success": True, "code": 0, "msg": "success", "data": self.valid_token})

        auth = request.headers.get("Authorization", "")
        if self.force_403_once:
            self.force_403_once = False
            return httpx.Response(403, json={"success": False, "code": 403, "msg": "token expired"})
        if auth != self.valid_token:
            return httpx.Response(401, json={"success": False, "code": 401, "msg": "unauthorized"})

        if path == "/map_list":
            q = dict(request.url.params)
            self.map_list_queries.append(q)
            # Match real Navis behavior: omitting sortType or reverse returns code 400!
            if "sortType" not in q or "reverse" not in q:
                return httpx.Response(200, json={"success": False, "code": 400, "msg": "missing sortType/reverse"})
            items = [
                {"id": m["id"], "mapName": m["mapName"], "mapTime": m["mapTime"], "tasks": m["tasks"]}
                for m in self.maps.values()
            ]
            return httpx.Response(
                200,
                json={"success": True, "code": 0, "msg": "success", "data": {"total": len(items), "mapList": items}},
            )

        if path == "/map_info":
            name = request.url.params.get("mapName", "")
            m = self.maps.get(name)
            if m is None:
                return httpx.Response(200, json={"success": False, "code": 404, "msg": "map not found"})
            return httpx.Response(
                200,
                json={"success": True, "code": 0, "msg": "success", "data": {"mapInfo": m["mapInfo"], "tasks": m["tasks"]}},
            )

        if path == "/downloadpng":
            name = request.url.params.get("mapName", "")
            m = self.maps.get(name)
            if m is None:
                return httpx.Response(404, json={"success": False, "code": 404, "msg": "not found"})
            return httpx.Response(200, content=m["png"], headers={"content-type": "image/png"})

        if path == "/slam_operate":
            body = json.loads(request.content.decode("utf-8"))
            self.slam_ops.append(body)
            # Simulate Navis saving a new map when map_2d runs
            if body.get("idType") == "map_2d" and body.get("fileName"):
                fname = str(body["fileName"])
                if fname not in self.maps:
                    self.maps[fname] = {
                        "id": str(len(self.maps)),
                        "mapName": fname,
                        "mapTime": "2026-12-19 15:00:00",
                        "tasks": [],
                        "mapInfo": {
                            "gridWidth": 40,
                            "gridHeight": 30,
                            "originX": -1.0,
                            "originY": -0.75,
                            "resolution": 0.05,
                        },
                        "png": _make_sample_png(40, 30),
                    }
            return httpx.Response(200, json={"success": True, "code": 0, "msg": "success", "data": {}})

        if path == "/realtime_task":
            body = json.loads(request.content.decode("utf-8"))
            self.realtime_tasks.append(body)
            return httpx.Response(200, json={"success": True, "code": 0, "msg": "success", "data": {}})

        if path == "/initialpose":
            body = json.loads(request.content.decode("utf-8"))
            self.initial_poses.append(body)
            return httpx.Response(200, json={"success": True, "code": 0, "msg": "success", "data": {}})

        return httpx.Response(404, json={"success": False, "code": 404, "msg": f"unknown path {path}"})


class FakeNavisWsServer:
    """Ephemeral local asyncio WebSocket server mimicking Navis :9090 rosbridge."""

    def __init__(self) -> None:
        self.port: int = 0
        self.received: list[dict[str, Any]] = []
        self.pings: list[dict[str, Any]] = []
        self.publishes: list[dict[str, Any]] = []
        self._clients: set[Any] = set()
        self._loop: asyncio.AbstractEventLoop | None = None
        self._thread: threading.Thread | None = None
        self._ready = threading.Event()
        self._stop_fut: asyncio.Future[None] | None = None

    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        assert self._ready.wait(timeout=5.0)

    def stop(self) -> None:
        loop = self._loop
        if loop is not None and self._stop_fut is not None and not self._stop_fut.done():
            loop.call_soon_threadsafe(self._stop_fut.set_result, None)
        if self._thread is not None:
            self._thread.join(timeout=3.0)

    def broadcast(self, msg: dict[str, Any]) -> None:
        loop = self._loop
        if loop is None:
            return
        raw = json.dumps(msg)

        async def _send_all() -> None:
            for ws in list(self._clients):
                try:
                    await ws.send(raw)
                except Exception:
                    pass

        asyncio.run_coroutine_threadsafe(_send_all(), loop).result(timeout=2.0)

    def _run(self) -> None:
        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)
        self._loop = loop
        loop.run_until_complete(self._serve())
        loop.close()

    async def _serve(self) -> None:
        assert self._loop is not None
        self._stop_fut = self._loop.create_future()

        async def _handler(ws: Any) -> None:
            self._clients.add(ws)
            try:
                async for raw in ws:
                    msg = json.loads(raw)
                    self.received.append(msg)
                    op = msg.get("op")
                    if op == "ping":
                        self.pings.append(msg)
                        await ws.send(
                            json.dumps(
                                {
                                    "op": "pong",
                                    "timeStamp": msg.get("timeStamp"),
                                    "serverTime": int(time.time() * 1000),
                                }
                            )
                        )
                    elif op == "publish":
                        self.publishes.append(msg)
            except Exception:
                pass
            finally:
                self._clients.discard(ws)

        async with websockets.serve(_handler, "127.0.0.1", 0) as server:
            sock = server.sockets[0]
            self.port = sock.getsockname()[1]
            self._ready.set()
            await self._stop_fut


def _make_navis_cfg(ws_port: int = 9090, *, ping_interval_s: float = 0.25) -> dict[str, Any]:
    cfg = load_robot_config()
    cfg["backend"]["mode"] = "real"
    cfg["backend"]["nav_driver"] = "navis"
    cfg["arms"]["driver"] = "noop"
    cfg["lift"]["driver"] = "noop"
    cfg["navis"] = {
        "host": "127.0.0.1",
        "http_port": 80,
        "api_prefix": "/apiUrl",
        "ws_port": ws_port,
        "username": "agilex",
        "password_encoded": "NTdhMTE5NGNiMDczY2U4YjNiYjM2NWU0YjgwNWE5YWU=",
        "default_map_name": "",
        "auto_mapping_on_explore": True,
        "ping_interval_s": ping_interval_s,
    }
    return cfg


def test_navis_http_auth_relogin_maps_and_nav_goal_degrees() -> None:
    fake_http = FakeNavisHttp()
    cfg = _make_navis_cfg()
    adapter = NavisAdapter(cfg, http_client=fake_http.client())

    # 1. Login + map_list (must send sortType=&reverse=)
    maps = adapter.list_remote_maps()
    assert len(fake_http.login_calls) == 1
    assert [m["name"] for m in maps] == ["xbt", "agx"]
    assert fake_http.map_list_queries[-1]["sortType"] == ""
    assert fake_http.map_list_queries[-1]["reverse"] == ""

    # 2. Auto re-login on 403
    fake_http.force_403_once = True
    maps_retry = adapter.list_remote_maps()
    assert len(maps_retry) == 2
    assert len(fake_http.login_calls) == 2

    # 3. select_map fetches map_info + downloadpng and bumps version
    ver_before = adapter.get_map_meta().version
    sel = adapter.select_map("xbt", start_nav=True)
    assert sel["ok"] is True and sel["started_nav"] is True
    meta = adapter.get_map_meta()
    assert meta.width == 40 and meta.height == 30 and meta.origin_x == -1.0 and meta.version > ver_before
    assert adapter.get_map_png().startswith(b"\x89PNG")
    assert fake_http.slam_ops[-1] == {
        "opType": "start",
        "idType": "navigation",
        "fileName": "xbt",
        "mapOperate": False,
    }

    # 4. realtime_task converts radians yaw -> DEGREES theta!
    adapter.publish_nav_goal(1.5, -2.0, math.pi / 2.0)
    assert len(fake_http.realtime_tasks) == 1
    task = fake_http.realtime_tasks[-1]
    assert task["loopTime"] == 1 and task["mode"] == "point"
    pos = task["points"][0]["position"]
    assert pos["x"] == 1.5 and pos["y"] == -2.0
    assert abs(pos["theta"] - 90.0) < 1e-2

    # 5. set_initial_pose hits HTTP /initialpose
    init_res = adapter.set_initial_pose(0.4, -0.8, math.pi / 3.0)
    assert init_res["ok"] is True and init_res["http_ok"] is True
    assert fake_http.initial_poses[-1] == {"x": 0.4, "y": -0.8, "z": 0}
    adapter.close()


def test_navis_ws_heartbeat_virtual_joy_cancel_and_initialpose() -> None:
    ws_server = FakeNavisWsServer()
    ws_server.start()
    fake_http = FakeNavisHttp()
    cfg = _make_navis_cfg(ws_port=ws_server.port, ping_interval_s=0.18)
    adapter = NavisAdapter(cfg, http_client=fake_http.client())

    try:
        adapter.connect()
        deadline = time.monotonic() + 3.0
        while not adapter.is_connected() and time.monotonic() < deadline:
            time.sleep(0.03)
        assert adapter.is_connected()

        # Wait for at least 2 ping heartbeats (initial + periodic)
        deadline = time.monotonic() + 2.0
        while len(ws_server.pings) < 2 and time.monotonic() < deadline:
            time.sleep(0.04)
        assert len(ws_server.pings) >= 2
        assert all(p.get("id") and p.get("timeStamp") for p in ws_server.pings)

        # Velocity goes to /run_management/virtual_joy AND triggers non-blocking record_and_map in mapping mode
        adapter.publish_cmd_vel(0.35, -0.15, 0.25)
        deadline = time.monotonic() + 2.0
        while not any(p.get("topic") == "/run_management/virtual_joy" for p in ws_server.publishes):
            assert time.monotonic() < deadline
            time.sleep(0.02)
        joy_msgs = [p for p in ws_server.publishes if p.get("topic") == "/run_management/virtual_joy"]
        assert joy_msgs[-1]["msg"]["linear"]["x"] == 0.35
        assert joy_msgs[-1]["msg"]["linear"]["y"] == -0.15
        assert joy_msgs[-1]["msg"]["angular"]["z"] == 0.25

        # Auto-mapping should have started record_and_map in background
        deadline = time.monotonic() + 2.0
        while not any(op.get("idType") == "record_and_map" for op in fake_http.slam_ops):
            assert time.monotonic() < deadline
            time.sleep(0.02)

        # set_initial_pose publishes WS /initialpose with valid quaternion for yaw=90deg
        adapter.set_initial_pose(1.2, 2.3, math.pi / 2.0)
        deadline = time.monotonic() + 2.0
        while not any(p.get("topic") == "/initialpose" for p in ws_server.publishes):
            assert time.monotonic() < deadline
            time.sleep(0.02)
        init_ws = [p for p in ws_server.publishes if p.get("topic") == "/initialpose"][-1]["msg"]
        assert init_ws["header"]["frame_id"] == "map"
        ori = init_ws["pose"]["pose"]["orientation"]
        assert abs(ori["z"] - math.sin(math.pi / 4.0)) < 1e-4
        assert abs(ori["w"] - math.cos(math.pi / 4.0)) < 1e-4

        # cancel_nav publishes empty GoalID + zero virtual_joy
        adapter.cancel_nav()
        deadline = time.monotonic() + 2.0
        while not any(p.get("topic") == "/run_management/navi_task/cancel" for p in ws_server.publishes):
            assert time.monotonic() < deadline
            time.sleep(0.02)
        cancel_msg = [p for p in ws_server.publishes if p.get("topic") == "/run_management/navi_task/cancel"][-1]["msg"]
        assert cancel_msg == {"stamp": {"secs": 0, "nsecs": 0}, "id": ""}
        last_joy = [p for p in ws_server.publishes if p.get("topic") == "/run_management/virtual_joy"][-1]["msg"]
        assert last_joy["linear"]["x"] == 0.0 and last_joy["angular"]["z"] == 0.0

        # Live WS broadcast telemetry updates adapter state
        ws_server.broadcast(
            {
                "op": "publish",
                "topic": "/dash_board/robot_status",
                "msg": {
                    "linear_velocity": 0.22,
                    "angular_velocity": -0.1,
                    "base_state": 0,
                    "control_mode": 1,
                    "fault_code": 0,
                },
            }
        )
        ws_server.broadcast(
            {
                "op": "publish",
                "topic": "/interface_management/BMS_status",
                "msg": {"SOC": 84, "batteryVoltage": 49.6},
            }
        )
        deadline = time.monotonic() + 2.0
        while adapter.get_battery_pct() != 84.0 and time.monotonic() < deadline:
            time.sleep(0.02)
        bstat = adapter.get_base_status()
        assert bstat["online"] is True
        assert bstat["control_mode"] == "can"
        assert bstat["battery_voltage_v"] == 49.6
        assert adapter.get_battery_pct() == 84.0
    finally:
        adapter.close()
        ws_server.stop()


def test_navis_telemetry_parsing_all_topics() -> None:
    fake_http = FakeNavisHttp()
    mapper = OnlineOccupancyMapper(min_render_interval_s=0.0)
    adapter = NavisAdapter(_make_navis_cfg(), http_client=fake_http.client(), mapper=mapper)

    # 1. robot_status (interface_management & dash_board) + BMS_status
    adapter.ingest_ws_message(
        {
            "op": "publish",
            "topic": "/interface_management/robot_status",
            "msg": {"linear_velocity": 0.4, "angular_velocity": 0.2, "base_state": 0, "control_mode": 3, "fault_code": 12},
        }
    )
    adapter.ingest_ws_message(
        {
            "op": "publish",
            "topic": "/interface_management/BMS_status",
            "msg": {"SOC": 73.5, "batteryVoltage": 47.8},
        }
    )
    bstat = adapter.get_base_status()
    assert bstat["online"] is True
    assert bstat["control_mode"] == "remote"
    assert bstat["fault_code"] == 12
    assert bstat["battery_voltage_v"] == 47.8
    assert adapter.get_battery_pct() == 73.5

    # 2. /odom -> pose + 3-DoF twist
    qz, qw = math.sin(math.pi / 4.0), math.cos(math.pi / 4.0)
    adapter.ingest_ws_message(
        {
            "op": "publish",
            "topic": "/odom",
            "msg": {
                "pose": {"pose": {"position": {"x": 1.25, "y": -0.5}, "orientation": {"x": 0, "y": 0, "z": qz, "w": qw}}},
                "twist": {"twist": {"linear": {"x": 0.3, "y": -0.1}, "angular": {"z": 0.2}}},
            },
        }
    )
    pose = adapter.get_base_pose()
    assert abs(pose.x - 1.25) < 1e-3 and abs(pose.y + 0.5) < 1e-3 and abs(pose.yaw - math.pi / 2.0) < 1e-3
    assert adapter.get_base_odom_vel() == (0.3, -0.1, 0.2)

    # 3. /scan_info (three-in-one)
    adapter.ingest_ws_message(
        {
            "op": "publish",
            "topic": "/scan_info",
            "msg": {
                "odom_pose": {"position": {"x": 2.0, "y": 1.0}, "orientation": {"x": 0, "y": 0, "z": 0, "w": 1}},
                "scan": {
                    "angle_min": 0.0,
                    "angle_increment": math.pi / 4.0,
                    "range_min": 0.15,
                    "range_max": 8.0,
                    "ranges": [0.55, None, 2.0, 2.5, 3.0, 3.5, 4.0, 4.5],
                },
            },
        }
    )
    sectors, pts = adapter.get_lidar_state()
    assert abs(sectors[0] - 0.55) < 0.02
    assert abs(sectors[2] - 2.0) < 0.02
    assert len(pts) == 7  # None skipped

    # 4. /points_raw (base64 packed PointCloud2)
    raw_pts = [
        (0.38, 0.0, 0.5),  # Front obstacle
        (0.0, 1.15, 0.4),  # Left obstacle
        (0.30, 0.0, 0.02), # Floor ignored
    ]
    buf = b"".join(struct.pack("<ffff", x, y, z, 1.0) for x, y, z in raw_pts)
    adapter.ingest_ws_message(
        {
            "op": "publish",
            "topic": "/points_raw",
            "msg": {
                "width": len(raw_pts),
                "height": 1,
                "point_step": 16,
                "is_bigendian": False,
                "fields": [
                    {"name": "x", "offset": 0},
                    {"name": "y", "offset": 4},
                    {"name": "z", "offset": 8},
                ],
                "data": base64.b64encode(buf).decode("ascii"),
            },
        }
    )
    pc_sectors, pc_pts = adapter.get_lidar_state()
    assert abs(pc_sectors[0] - 0.38) < 0.02
    assert abs(pc_sectors[2] - 1.15) < 0.02
    assert len(pc_pts) == 2

    # 5. /run_management/global_status + visual_path + localization_lost + map_progress + slam_status
    adapter.ingest_ws_message(
        {
            "op": "publish",
            "topic": "/run_management/global_status",
            "msg": {"map_name": "xbt", "status": 1, "text": "moving to target"},
        }
    )
    adapter.ingest_ws_message(
        {
            "op": "publish",
            "topic": "/run_management/task_progress",
            "msg": {"data": 0.65},
        }
    )
    adapter.ingest_ws_message(
        {
            "op": "publish",
            "topic": "/run_management/visual_path",
            "msg": {
                "poses": [
                    {"pose": {"position": {"x": 0.0, "y": 0.0}}},
                    {"pose": {"position": {"x": 1.0, "y": 0.5}}},
                    {"pose": {"position": {"x": 2.0, "y": 1.0}}},
                ]
            },
        }
    )
    adapter.ingest_ws_message({"op": "publish", "topic": "/localization_lost", "msg": {"data": True}})
    adapter.ingest_ws_message({"op": "publish", "topic": "/map_progress", "msg": {"data": 82}})
    adapter.ingest_ws_message(
        {"op": "publish", "topic": "/slam_status", "msg": {"record": {"state": True, "name": "live1"}}}
    )

    nstat = adapter.get_nav_runtime_status()
    assert nstat["status"] == "navigating"
    assert nstat["status_text"] == "moving to target"
    assert nstat["active_map_name"] == "xbt"
    assert nstat["localization_lost"] is True
    assert nstat["mapping_active"] is True
    assert nstat["map_progress_pct"] == 82
    assert abs(nstat["progress"] - 0.65) < 1e-4
    assert adapter.get_nav_path() == [[0.0, 0.0], [1.0, 0.5], [2.0, 1.0]]
    adapter.close()


def test_online_occupancy_mapper_incremental_updates_and_mode_switch() -> None:
    fake_http = FakeNavisHttp()
    mapper = OnlineOccupancyMapper(resolution=0.05, initial_size_m=10.0, min_render_interval_s=0.0)
    adapter = NavisAdapter(_make_navis_cfg(), http_client=fake_http.client(), mapper=mapper)

    # Starts in mapping/live mode with unknown (205) map
    v0 = adapter.get_map_meta().version
    png0 = adapter.get_map_png()
    img0 = cv2.imdecode(np.frombuffer(png0, np.uint8), cv2.IMREAD_GRAYSCALE)
    assert np.all(img0 == 205)

    # Feed pose + LaserScan wall at x=+2.0m ahead -> free ray + occupied wall appear and map_version bumps
    adapter.ingest_ws_message(
        {
            "op": "publish",
            "topic": "/odom_raw",
            "msg": {
                "pose": {"pose": {"position": {"x": 0.0, "y": 0.0}, "orientation": {"x": 0, "y": 0, "z": 0, "w": 1}}},
                "twist": {"twist": {"linear": {"x": 0.0, "y": 0.0}, "angular": {"z": 0.0}}},
            },
        }
    )
    ranges = [2.0] * 36
    adapter.ingest_ws_message(
        {
            "op": "publish",
            "topic": "/scan",
            "msg": {
                "angle_min": 0.0,
                "angle_increment": 2.0 * math.pi / 36.0,
                "range_min": 0.15,
                "range_max": 8.0,
                "ranges": ranges,
            },
        }
    )

    v1 = adapter.get_map_meta().version
    assert v1 > v0
    img1 = cv2.imdecode(np.frombuffer(adapter.get_map_png(), np.uint8), cv2.IMREAD_GRAYSCALE)
    assert np.any(img1 == 254), "Expected raycast free cells (254)"
    assert np.any(img1 == 0), "Expected occupied obstacle wall cells (0)"

    # Reset live map clears pixels back to unknown and bumps version
    reset_res = adapter.reset_live_map()
    assert reset_res["ok"] is True and adapter.get_map_meta().version > v1
    img_reset = cv2.imdecode(np.frombuffer(adapter.get_map_png(), np.uint8), cv2.IMREAD_GRAYSCALE)
    assert np.all(img_reset == 205)

    # Switching to nav mode loads Navis remote map PNG seamlessly
    mode_nav = adapter.set_robot_mode("nav", map_name="xbt")
    assert mode_nav["ok"] is True
    assert adapter.get_map_meta().width == 40
    assert adapter.get_nav_runtime_status()["active_map_name"] == "xbt"

    # Switching back to mapping & finish_and_save_mapping stops record_and_map, triggers map_2d, reloads saved map
    adapter.set_robot_mode("mapping", map_name="lab_new")
    assert adapter.get_map_meta().width == 200  # 10m / 0.05m live mapper
    fin = adapter.finish_and_save_mapping("lab_new")
    assert fin["ok"] is True and fin["loaded_remote"] is True
    assert any(op["opType"] == "stop" and op["idType"] == "record_and_map" for op in fake_http.slam_ops)
    assert any(op["opType"] == "start" and op["idType"] == "map_2d" for op in fake_http.slam_ops)
    assert adapter.get_nav_runtime_status()["active_map_name"] == "lab_new"
    adapter.close()


def test_real_backend_navis_portal_and_console_e2e(tmp_path: Path) -> None:
    ws_server = FakeNavisWsServer()
    ws_server.start()
    fake_http = FakeNavisHttp()
    cfg = _make_navis_cfg(ws_port=ws_server.port, ping_interval_s=0.25)
    mapper = OnlineOccupancyMapper(resolution=0.05, initial_size_m=10.0, min_render_interval_s=0.0)
    navis = NavisAdapter(cfg, http_client=fake_http.client(), mapper=mapper)
    backend = RealRobotBackend(cfg, ros_adapter=navis)

    try:
        # Verify arms.driver="noop" works cleanly without pyAgxArm/CAN
        assert backend.arms_hw.driver == "noop"

        portal_app = create_portal_app(backend=backend)
        with TestClient(portal_app) as p_client:
            # Wait for WS connect
            deadline = time.monotonic() + 3.0
            while not navis.is_connected() and time.monotonic() < deadline:
                time.sleep(0.03)

            # Health & camera placeholder JPEG fallback works standalone
            assert p_client.get("/api/health").json()["backend_mode"] == "real"
            assert p_client.get("/api/cameras/scene/snapshot").content.startswith(b"\xff\xd8")
            assert p_client.get("/api/cameras/scene/depth_at?u=0.5&v=0.5").json()["valid"] is False

            # Portal remote map endpoints (both /api/* and /* aliases)
            rmaps = p_client.get("/api/maps/remote").json()
            assert [m["name"] for m in rmaps] == ["xbt", "agx"]
            assert len(p_client.get("/maps/remote").json()) == 2

            sel = p_client.post("/api/maps/remote/select", json={"map_name": "xbt", "start_nav": True}).json()
            assert sel["ok"] is True and sel["started_nav"] is True
            assert p_client.get("/api/map/meta").json()["width"] == 40
            assert p_client.get("/api/map/image").content.startswith(b"\x89PNG")

            # Reset live map & finish mapping endpoints
            rst = p_client.post("/api/mapping/reset").json()
            assert rst["ok"] is True
            fin = p_client.post("/api/mapping/finish", json={"map_name": "portal_saved"}).json()
            assert fin["ok"] is True and fin["loaded_remote"] is True

        # Re-open backend with mac_console direct_backend E2E
        navis2 = NavisAdapter(cfg, http_client=fake_http.client(), mapper=OnlineOccupancyMapper(min_render_interval_s=0.0))
        backend2 = RealRobotBackend(cfg, ros_adapter=navis2)
        backend2.start()
        try:
            console_app = create_console_app(direct_backend=backend2, data_dir=tmp_path)
            with TestClient(console_app) as c_client:
                # Inject live chassis status & localization_lost via WS ingestion
                navis2.ingest_ws_message(
                    {
                        "op": "publish",
                        "topic": "/interface_management/robot_status",
                        "msg": {"linear_velocity": 0.15, "angular_velocity": 0.05, "base_state": 0, "control_mode": 1, "fault_code": 0},
                    }
                )
                navis2.ingest_ws_message(
                    {
                        "op": "publish",
                        "topic": "/interface_management/BMS_status",
                        "msg": {"SOC": 88, "batteryVoltage": 50.1},
                    }
                )
                navis2.ingest_ws_message({"op": "publish", "topic": "/localization_lost", "msg": {"data": True}})
                backend2.step(0.05)

                state = c_client.get("/api/state").json()["telemetry"]
                assert state["base"]["online"] is True
                assert state["base"]["control_mode"] == "can"
                assert state["base"]["battery_voltage_v"] == 50.1
                assert state["battery_pct"] == 88.0
                assert state["nav"]["localization_lost"] is True

                # Remote maps via mac_console proxy
                c_maps = c_client.get("/api/maps/remote").json()
                assert any(m["name"] == "xbt" for m in c_maps)
                c_sel = c_client.post("/api/maps/remote/select", json={"map_name": "xbt", "start_nav": True}).json()
                assert c_sel["ok"] is True

                # NavInitialPoseCommand & NavGoalCommand via /api/command
                r_init = c_client.post(
                    "/api/command",
                    json={"request_id": "i1", "payload": {"cmd": "nav_initial_pose", "x": 0.5, "y": -0.2, "yaw": 0.5}},
                ).json()
                assert r_init["ok"] is True
                assert fake_http.initial_poses[-1] == {"x": 0.5, "y": -0.2, "z": 0}

                r_goal = c_client.post(
                    "/api/command",
                    json={"request_id": "g1", "payload": {"cmd": "nav_goal", "x": 1.0, "y": 2.0, "yaw": math.pi}},
                ).json()
                assert r_goal["ok"] is True
                assert abs(fake_http.realtime_tasks[-1]["points"][0]["position"]["theta"] - 180.0) < 1e-2

                r_mode = c_client.post(
                    "/api/command",
                    json={"request_id": "m1", "payload": {"cmd": "robot_mode", "mode": "mapping"}},
                ).json()
                assert r_mode["ok"] is True

                r_reset = c_client.post("/api/mapping/reset").json()
                assert r_reset["ok"] is True
                r_finish = c_client.post("/api/mapping/finish", json={"map_name": "console_saved"}).json()
                assert r_finish["ok"] is True
        finally:
            backend2.close()
    finally:
        ws_server.stop()


def test_mock_backend_parity_for_nav_initial_pose_and_remote_maps() -> None:
    cfg = load_robot_config()
    mock = MockRobotBackend(cfg)
    assert mock.list_remote_maps() == []

    r_init = mock.handle_command(
        CommandEnvelope(request_id="mi1", payload=NavInitialPoseCommand(x=1.2, y=-0.8, yaw=0.75))
    )
    assert r_init.ok is True
    telem = mock.get_telemetry()
    assert abs(telem.base.pose.x - 1.2) < 1e-3
    assert abs(telem.base.pose.y + 0.8) < 1e-3
    assert abs(telem.base.pose.yaw - 0.75) < 1e-3
    assert telem.base.online is True
    assert telem.nav.localization_lost is False

    r_mode = mock.handle_command(
        CommandEnvelope(request_id="mm1", payload=RobotModeCommand(mode="nav", map_name="mock_lab"))
    )
    assert r_mode.ok is True
    assert mock.get_telemetry().nav.active_map_name == "mock_lab"
    assert mock.get_telemetry().robot_mode == "nav"

    # Also ensure nav_driver="navis" is instantiated automatically by RealRobotBackend(cfg)
    nav_cfg = _make_navis_cfg()
    rb = RealRobotBackend(nav_cfg)
    assert isinstance(rb.ros, NavisAdapter)
    rb.ros.close()
