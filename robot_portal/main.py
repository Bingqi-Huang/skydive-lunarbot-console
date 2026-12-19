"""FastAPI onboard robot_portal server (Control WS + MJPEG video + on-demand depth + map REST)."""

from __future__ import annotations

import asyncio
import logging
from contextlib import asynccontextmanager
from typing import AsyncIterator

from fastapi import FastAPI, HTTPException, Query, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import Response, StreamingResponse

from robot_portal.backends import MockRobotBackend, RealRobotBackend, RobotBackend
from robot_portal.config import load_robot_config
from shared.protocol import (
    ActionReceipt,
    CAMERA_IDS,
    CommandEnvelope,
    DepthQueryResponse,
    OccupancyMapMeta,
    PortalRoutes,
)

logger = logging.getLogger("robot_portal")


def create_portal_app(backend: RobotBackend | None = None) -> FastAPI:
    config = load_robot_config()
    if backend is None:
        mode = str(config.get("backend", {}).get("mode", "mock")).lower()
        if mode == "mock":
            backend = MockRobotBackend(config)
        elif mode == "real":
            backend = RealRobotBackend(config)
        else:
            raise ValueError(f"Unsupported backend.mode: {mode!r} (expected 'mock' or 'real')")

    @asynccontextmanager
    async def lifespan(_app: FastAPI) -> AsyncIterator[None]:
        backend.start()
        stop_evt = asyncio.Event()

        async def _sim_loop() -> None:
            dt = 0.05  # 20 Hz internal loop
            while not stop_evt.is_set():
                backend.step(dt)
                await asyncio.sleep(dt)

        task = asyncio.create_task(_sim_loop())
        try:
            yield
        finally:
            stop_evt.set()
            task.cancel()
            try:
                await task
            except asyncio.CancelledError:
                pass
            backend.close()

    app = FastAPI(title="Skydive-LunarBot Robot Portal", version="0.1.0", lifespan=lifespan)
    app.state.backend = backend
    app.state.config = config

    app.add_middleware(
        CORSMiddleware,
        allow_origins=["*"],
        allow_methods=["*"],
        allow_headers=["*"],
    )

    @app.get(PortalRoutes.HEALTH)
    async def health() -> dict:
        telem = backend.get_telemetry()
        return {
            "ok": True,
            "backend_mode": telem.backend_mode,
            "estop_active": telem.safety.estop_active,
            "cameras": list(CAMERA_IDS),
        }

    @app.post(PortalRoutes.ESTOP)
    async def engage_estop(reason: str = "http_estop") -> dict:
        backend.engage_estop(reason)
        return {"ok": True, "estop_active": True}

    @app.post(PortalRoutes.ESTOP_RELEASE)
    async def release_estop() -> dict:
        backend.release_estop()
        return {"ok": True, "estop_active": False}

    @app.get(PortalRoutes.MAP_META, response_model=OccupancyMapMeta)
    async def map_meta() -> OccupancyMapMeta:
        return backend.get_map_meta()

    @app.get(PortalRoutes.MAP_IMAGE)
    async def map_image() -> Response:
        return Response(content=backend.get_map_png(), media_type="image/png")

    @app.get(PortalRoutes.CAMERA_SNAPSHOT)
    async def camera_snapshot(camera_id: str, depth: bool = False) -> Response:
        if camera_id not in CAMERA_IDS:
            raise HTTPException(status_code=404, detail=f"Unknown camera: {camera_id}")
        jpg = backend.get_camera_jpeg(camera_id, depth=depth)
        return Response(content=jpg, media_type="image/jpeg")

    @app.get(PortalRoutes.CAMERA_DEPTH_AT, response_model=DepthQueryResponse)
    async def camera_depth_at(
        camera_id: str,
        u: float = Query(..., ge=0.0, le=1.0),
        v: float = Query(..., ge=0.0, le=1.0),
    ) -> DepthQueryResponse:
        if camera_id not in CAMERA_IDS:
            raise HTTPException(status_code=404, detail=f"Unknown camera: {camera_id}")
        return backend.query_depth(camera_id, u, v)

    async def _mjpeg_generator(camera_id: str, depth: bool) -> AsyncIterator[bytes]:
        boundary = b"--frame\r\nContent-Type: image/jpeg\r\n\r\n"
        interval = 1.0 / (10.0 if depth else 15.0)
        while True:
            jpg = backend.get_camera_jpeg(camera_id, depth=depth)
            yield boundary + jpg + b"\r\n"
            await asyncio.sleep(interval)

    @app.get(PortalRoutes.STREAM_RGB)
    async def stream_rgb(camera_id: str) -> StreamingResponse:
        if camera_id not in CAMERA_IDS:
            raise HTTPException(status_code=404, detail=f"Unknown camera: {camera_id}")
        return StreamingResponse(
            _mjpeg_generator(camera_id, depth=False),
            media_type="multipart/x-mixed-replace; boundary=frame",
        )

    @app.get(PortalRoutes.STREAM_DEPTH)
    async def stream_depth(camera_id: str) -> StreamingResponse:
        if camera_id not in CAMERA_IDS:
            raise HTTPException(status_code=404, detail=f"Unknown camera: {camera_id}")
        return StreamingResponse(
            _mjpeg_generator(camera_id, depth=True),
            media_type="multipart/x-mixed-replace; boundary=frame",
        )

    @app.websocket(PortalRoutes.WS_CONTROL)
    async def ws_control(websocket: WebSocket) -> None:
        await websocket.accept()
        stop_evt = asyncio.Event()

        async def _push_telemetry() -> None:
            while not stop_evt.is_set():
                frame = backend.get_telemetry()
                await websocket.send_text(frame.model_dump_json())
                await asyncio.sleep(1.0 / 15.0)

        push_task = asyncio.create_task(_push_telemetry())
        try:
            while True:
                raw = await websocket.receive_json()
                try:
                    envelope = CommandEnvelope.model_validate(raw)
                    receipt = backend.handle_command(envelope)
                except Exception as exc:
                    receipt = ActionReceipt(
                        request_id=str(raw.get("request_id", "invalid")),
                        ok=False,
                        cmd=str(raw.get("payload", {}).get("cmd", "unknown")),
                        message=f"指令解析失败: {exc}",
                    )
                await websocket.send_text(receipt.model_dump_json())
        except WebSocketDisconnect:
            logger.info("Control client disconnected")
        finally:
            stop_evt.set()
            push_task.cancel()
            try:
                await push_task
            except asyncio.CancelledError:
                pass

    return app


app = create_portal_app()


def run() -> None:
    import uvicorn

    cfg = load_robot_config()
    net = cfg.get("network", {})
    uvicorn.run(
        "robot_portal.main:app",
        host=str(net.get("portal_host", "127.0.0.1")),
        port=int(net.get("portal_port", 8100)),
        reload=False,
    )


if __name__ == "__main__":
    run()
