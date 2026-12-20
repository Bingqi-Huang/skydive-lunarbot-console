"""Async client bridging mac_console to onboard robot_portal (remote WS/HTTP or in-process backend)."""

from __future__ import annotations

import asyncio
import inspect
import json
import logging
import time
from typing import Any, AsyncIterator, Optional

import httpx
import websockets

from robot_portal.backends.base import RobotBackend
from shared.protocol import (
    ActionReceipt,
    CommandEnvelope,
    DepthQueryResponse,
    HeartbeatPing,
    OccupancyMapMeta,
    PortalRoutes,
    RemoteMapInfo,
    TelemetryFrame,
)

logger = logging.getLogger("mac_console.portal_client")


class PortalClient:
    """Maintains low-latency WS command/telemetry link and HTTP stream proxy to robot_portal."""

    def __init__(
        self,
        *,
        portal_host: str = "127.0.0.1",
        portal_port: int = 8100,
        direct_backend: Optional[RobotBackend] = None,
    ) -> None:
        self.base_http = f"http://{portal_host}:{portal_port}"
        self.base_ws = f"ws://{portal_host}:{portal_port}{PortalRoutes.WS_CONTROL}"
        self._direct = direct_backend

        self._http: Optional[httpx.AsyncClient] = None
        self._ws = None
        self._connected: bool = direct_backend is not None
        self._latest_telemetry: Optional[TelemetryFrame] = (
            direct_backend.get_telemetry() if direct_backend is not None else None
        )
        self._pending: dict[str, asyncio.Future[ActionReceipt]] = {}
        self._tasks: list[asyncio.Task] = []
        self._stop_evt = asyncio.Event()

    @property
    def connected(self) -> bool:
        return self._connected

    def latest_telemetry(self) -> TelemetryFrame:
        if self._direct is not None:
            self._latest_telemetry = self._direct.get_telemetry()
            return self._latest_telemetry
        if self._latest_telemetry is not None:
            frame = self._latest_telemetry.model_copy(deep=True)
            frame.connected = self._connected
            return frame
        return TelemetryFrame(
            timestamp_ms=int(time.time() * 1000),
            connected=False,
            action_state="ERROR",
            last_action_summary="等待连接机载 robot_portal...",
        )

    async def start(self) -> None:
        self._stop_evt.clear()
        if self._direct is not None:
            self._tasks.append(asyncio.create_task(self._direct_sim_loop()))
            return
        self._http = httpx.AsyncClient(base_url=self.base_http, timeout=5.0, trust_env=False)
        self._tasks.append(asyncio.create_task(self._ws_reconnect_loop()))
        self._tasks.append(asyncio.create_task(self._heartbeat_loop()))

    async def stop(self) -> None:
        self._stop_evt.set()
        for t in self._tasks:
            t.cancel()
            try:
                await t
            except asyncio.CancelledError:
                pass
        self._tasks.clear()
        if self._ws is not None:
            try:
                await self._ws.close()
            except Exception:
                pass
            self._ws = None
        if self._http is not None:
            await self._http.aclose()
            self._http = None

    async def _direct_sim_loop(self) -> None:
        assert self._direct is not None
        while not self._stop_evt.is_set():
            self._direct.step(0.05)
            await asyncio.sleep(0.05)

    async def _ws_reconnect_loop(self) -> None:
        ws_kwargs: dict[str, Any] = {"ping_interval": None, "max_size": 4 * 1024 * 1024}
        if "proxy" in inspect.signature(websockets.connect).parameters:
            ws_kwargs["proxy"] = None
        while not self._stop_evt.is_set():
            try:
                async with websockets.connect(self.base_ws, **ws_kwargs) as ws:
                    self._ws = ws
                    self._connected = True
                    logger.info("Connected to robot_portal WS at %s", self.base_ws)
                    async for msg in ws:
                        data = json.loads(msg)
                        msg_type = data.get("type")
                        if msg_type == "telemetry":
                            self._latest_telemetry = TelemetryFrame.model_validate(data)
                        elif msg_type == "receipt":
                            receipt = ActionReceipt.model_validate(data)
                            fut = self._pending.pop(receipt.request_id, None)
                            if fut is not None and not fut.done():
                                fut.set_result(receipt)
            except asyncio.CancelledError:
                break
            except Exception as exc:
                self._connected = False
                self._ws = None
                for fut in list(self._pending.values()):
                    if not fut.done():
                        fut.set_exception(ConnectionError(f"Portal disconnected: {exc}"))
                self._pending.clear()
                logger.warning("Portal WS disconnected (%s), retrying in 1s...", exc)
                await asyncio.sleep(1.0)

    async def _heartbeat_loop(self) -> None:
        while not self._stop_evt.is_set():
            if self._ws is not None and self._connected:
                try:
                    ping = CommandEnvelope(
                        request_id="hb",
                        payload=HeartbeatPing(client_ts_ms=int(time.time() * 1000)),
                    )
                    await self._ws.send(ping.model_dump_json())
                except Exception:
                    pass
            await asyncio.sleep(0.10)

    async def send_stream(self, envelope: CommandEnvelope) -> None:
        """Fire-and-forget low-latency streaming send for 20 Hz velocity/twist commands."""
        if self._direct is not None:
            self._direct.handle_command(envelope)
            return
        if self._ws is None or not self._connected:
            return
        try:
            await self._ws.send(envelope.model_dump_json())
        except Exception:
            pass

    async def send_command(self, envelope: CommandEnvelope, timeout: float = 4.0) -> ActionReceipt:
        if self._direct is not None:
            if envelope.payload.cmd in ("nav_goal", "robot_mode", "nav_initial_pose"):
                return await asyncio.to_thread(self._direct.handle_command, envelope)
            return self._direct.handle_command(envelope)
        if self._ws is None or not self._connected:
            return ActionReceipt(
                request_id=envelope.request_id,
                ok=False,
                cmd=envelope.payload.cmd,
                message="未连接到机载 robot_portal",
            )
        loop = asyncio.get_running_loop()
        fut: asyncio.Future[ActionReceipt] = loop.create_future()
        self._pending[envelope.request_id] = fut
        try:
            await self._ws.send(envelope.model_dump_json())
            return await asyncio.wait_for(fut, timeout=timeout)
        except asyncio.TimeoutError:
            self._pending.pop(envelope.request_id, None)
            return ActionReceipt(
                request_id=envelope.request_id,
                ok=False,
                cmd=envelope.payload.cmd,
                message="机载执行回执超时",
            )

    async def engage_estop(self, reason: str = "operator") -> dict:
        if self._direct is not None:
            self._direct.engage_estop(reason)
            return {"ok": True, "estop_active": True}
        assert self._http is not None
        resp = await self._http.post(PortalRoutes.ESTOP, params={"reason": reason})
        resp.raise_for_status()
        return resp.json()

    async def release_estop(self) -> dict:
        if self._direct is not None:
            self._direct.release_estop()
            return {"ok": True, "estop_active": False}
        assert self._http is not None
        resp = await self._http.post(PortalRoutes.ESTOP_RELEASE)
        resp.raise_for_status()
        return resp.json()

    async def get_map_meta(self) -> OccupancyMapMeta:
        if self._direct is not None:
            return self._direct.get_map_meta()
        assert self._http is not None
        resp = await self._http.get(PortalRoutes.MAP_META)
        resp.raise_for_status()
        return OccupancyMapMeta.model_validate(resp.json())

    async def get_map_png(self) -> bytes:
        if self._direct is not None:
            return self._direct.get_map_png()
        assert self._http is not None
        resp = await self._http.get(PortalRoutes.MAP_IMAGE)
        resp.raise_for_status()
        return resp.content

    async def list_remote_maps(self) -> list[RemoteMapInfo]:
        if self._direct is not None:
            return await asyncio.to_thread(self._direct.list_remote_maps)
        assert self._http is not None
        resp = await self._http.get(PortalRoutes.MAPS_REMOTE, timeout=10.0)
        resp.raise_for_status()
        return [RemoteMapInfo.model_validate(item) for item in resp.json()]

    async def select_remote_map(self, map_name: str, start_nav: bool = False) -> dict:
        if self._direct is not None:
            return await asyncio.to_thread(self._direct.select_remote_map, map_name, start_nav)
        assert self._http is not None
        resp = await self._http.post(
            PortalRoutes.MAPS_REMOTE_SELECT,
            json={"map_name": map_name, "start_nav": start_nav},
            timeout=15.0,
        )
        resp.raise_for_status()
        return resp.json()

    async def finish_mapping(self, map_name: str) -> dict:
        if self._direct is not None:
            return await asyncio.to_thread(self._direct.finish_mapping, map_name)
        assert self._http is not None
        resp = await self._http.post(
            PortalRoutes.MAPPING_FINISH,
            json={"map_name": map_name},
            timeout=20.0,
        )
        resp.raise_for_status()
        return resp.json()

    async def reset_live_map(self) -> dict:
        if self._direct is not None:
            return await asyncio.to_thread(self._direct.reset_live_map)
        assert self._http is not None
        resp = await self._http.post(PortalRoutes.MAPPING_RESET, timeout=10.0)
        resp.raise_for_status()
        return resp.json()

    async def get_camera_snapshot(self, camera_id: str, depth: bool = False) -> bytes:
        if self._direct is not None:
            return await asyncio.to_thread(self._direct.get_camera_jpeg, camera_id, depth=depth)
        assert self._http is not None
        path = PortalRoutes.CAMERA_SNAPSHOT.format(camera_id=camera_id)
        resp = await self._http.get(path, params={"depth": depth})
        resp.raise_for_status()
        return resp.content

    async def query_depth(self, camera_id: str, u: float, v: float) -> DepthQueryResponse:
        if self._direct is not None:
            return await asyncio.to_thread(self._direct.query_depth, camera_id, u, v)
        assert self._http is not None
        path = PortalRoutes.CAMERA_DEPTH_AT.format(camera_id=camera_id)
        resp = await self._http.get(path, params={"u": u, "v": v})
        resp.raise_for_status()
        return DepthQueryResponse.model_validate(resp.json())

    async def stream_mjpeg(
        self, camera_id: str, depth: bool = False, request: Any = None
    ) -> AsyncIterator[bytes]:
        if self._direct is not None:
            boundary = b"--frame\r\nContent-Type: image/jpeg\r\n\r\n"
            interval = 1.0 / (8.0 if depth else 10.0)
            try:
                while True:
                    if request is not None and await request.is_disconnected():
                        break
                    jpg = await asyncio.to_thread(self._direct.get_stream_camera_jpeg, camera_id, depth=depth)
                    if request is not None and await request.is_disconnected():
                        break
                    yield boundary + jpg + b"\r\n"
                    await asyncio.sleep(interval)
            except asyncio.CancelledError:
                return
            return

        route = PortalRoutes.STREAM_DEPTH if depth else PortalRoutes.STREAM_RGB
        url = self.base_http + route.format(camera_id=camera_id)
        timeout = httpx.Timeout(connect=3.0, read=4.0, write=5.0, pool=5.0)
        reconnected = False
        try:
            async with httpx.AsyncClient(timeout=timeout, trust_env=False) as stream_client:
                while True:
                    if request is not None and await request.is_disconnected():
                        return
                    try:
                        async with stream_client.stream("GET", url) as resp:
                            if resp.status_code != 200:
                                await asyncio.sleep(0.6)
                                continue
                            if reconnected:
                                # Ensure multipart boundary re-syncs cleanly after upstream drop
                                yield b"\r\n"
                            async for chunk in resp.aiter_bytes():
                                if request is not None and await request.is_disconnected():
                                    return
                                if chunk:
                                    yield chunk
                    except asyncio.CancelledError:
                        return
                    except (httpx.HTTPError, OSError):
                        pass
                    reconnected = True
                    if request is not None and await request.is_disconnected():
                        return
                    await asyncio.sleep(0.5)
        except asyncio.CancelledError:
            return
