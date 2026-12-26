"""FastAPI onboard robot_portal server (Control WS + MJPEG video + on-demand depth + map REST)."""

from __future__ import annotations

import asyncio
import logging
import time
from contextlib import asynccontextmanager
from typing import AsyncIterator

from fastapi import FastAPI, HTTPException, Query, Request, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import Response, StreamingResponse
from pydantic import BaseModel

from robot_portal.backends.base import RobotBackend
from robot_portal.config import load_robot_config
from shared.protocol import (
    ActionReceipt,
    CAMERA_IDS,
    CommandEnvelope,
    DepthQueryResponse,
    OccupancyMapMeta,
    PortalRoutes,
    RemoteMapInfo,
)

logger = logging.getLogger("robot_portal")
if not logger.handlers:
    _handler = logging.StreamHandler()
    _handler.setFormatter(logging.Formatter("%(levelname)s [%(name)s] %(message)s"))
    logger.addHandler(_handler)
logger.setLevel(logging.INFO)


class SelectRemoteMapRequest(BaseModel):
    map_name: str
    start_nav: bool = False


class FinishMappingRequest(BaseModel):
    map_name: str


def create_portal_app(backend: RobotBackend | None = None) -> FastAPI:
    config = load_robot_config()
    if backend is None:
        mode = str(config.get("backend", {}).get("mode", "mock")).lower()
        if mode == "mock":
            from robot_portal.backends.mock_backend import MockRobotBackend

            backend = MockRobotBackend(config)
        elif mode == "real":
            from robot_portal.backends.real_backend import RealRobotBackend

            backend = RealRobotBackend(config)
        else:
            raise ValueError(f"Unsupported backend.mode: {mode!r} (expected 'mock' or 'real')")

    @asynccontextmanager
    async def lifespan(_app: FastAPI) -> AsyncIterator[None]:
        backend.start()
        stop_evt = asyncio.Event()
        _app.state.control_loop_alive = True
        _app.state.control_loop_fault = None
        _app.state.last_step_mono = time.monotonic()

        async def _sim_loop() -> None:
            dt = 0.05  # 20 Hz monotonic fixed-rate control loop
            next_tick = time.monotonic()
            try:
                while not stop_evt.is_set():
                    try:
                        backend.step(dt)
                        _app.state.last_step_mono = time.monotonic()
                    except Exception as exc:
                        logger.exception("Fatal error in 20 Hz control loop; latching fault and engaging E-Stop")
                        fault_reason = f"{type(exc).__name__}: {exc}"
                        _app.state.control_loop_alive = False
                        _app.state.control_loop_fault = fault_reason
                        try:
                            backend.latch_control_loop_fault(fault_reason)
                        except Exception:
                            logger.exception("Fail-safe latch_control_loop_fault raised during control loop fault")
                            try:
                                backend.engage_estop(f"control_loop_fault: {exc}")
                            except Exception:
                                logger.exception("Fail-safe engage_estop also raised during control loop fault")
                        return

                    next_tick += dt
                    now = time.monotonic()
                    delay = next_tick - now
                    if delay < -dt:
                        # Catch up clock reference after transient stall without burst-stepping
                        next_tick = now
                        delay = 0.0
                    await asyncio.sleep(max(0.0, delay))
            finally:
                _app.state.control_loop_alive = False

        task = asyncio.create_task(_sim_loop())
        _app.state.control_loop_task = task
        try:
            yield
        finally:
            stop_evt.set()
            task.cancel()
            try:
                await task
            except asyncio.CancelledError:
                pass
            except Exception:
                logger.exception("Control loop task terminated with exception during shutdown")
            finally:
                try:
                    backend.close()
                except Exception:
                    logger.exception("backend.close() failed during portal shutdown")

    app = FastAPI(title="Skydive-LunarBot Robot Portal", version="0.1.0", lifespan=lifespan)
    app.state.backend = backend
    app.state.config = config
    app.state.control_loop_alive = False
    app.state.control_loop_fault = None
    app.state.last_step_mono = 0.0
    app.state.control_loop_task = None

    app.add_middleware(
        CORSMiddleware,
        allow_origins=["*"],
        allow_methods=["*"],
        allow_headers=["*"],
    )

    @app.get(PortalRoutes.HEALTH)
    async def health() -> dict:
        telem = backend.get_telemetry()
        loop_task = app.state.control_loop_task
        fault = app.state.control_loop_fault or backend.control_loop_fault
        loop_alive = bool(
            app.state.control_loop_alive
            and fault is None
            and (loop_task is None or not loop_task.done())
        )
        return {
            "ok": loop_alive,
            "control_loop_alive": loop_alive,
            "fault": fault,
            "backend_mode": telem.backend_mode,
            "estop_active": telem.safety.estop_active,
            "cameras": list(CAMERA_IDS),
        }

    @app.post(PortalRoutes.ESTOP)
    async def engage_estop(reason: str = "http_estop") -> dict:
        res = await asyncio.to_thread(backend.engage_estop, reason)
        if isinstance(res, dict):
            return {
                "ok": bool(res.get("ok", True)),
                "estop_active": True,
                "stop_results": res.get("stop_results", {}),
                "errors": res.get("errors", []),
            }
        return {"ok": True, "estop_active": True}

    @app.post(PortalRoutes.ESTOP_RELEASE)
    async def release_estop() -> dict:
        fault = app.state.control_loop_fault or backend.control_loop_fault
        if fault is not None:
            return {
                "ok": False,
                "estop_active": True,
                "message": f"控制循环故障锁定，无法解除急停: {fault}",
            }
        released = await asyncio.to_thread(backend.release_estop)
        if released is False:
            fault_now = app.state.control_loop_fault or backend.control_loop_fault
            if fault_now is not None:
                deny_msg = f"控制循环故障锁定，无法解除急停: {fault_now}"
            else:
                deny_msg = str(
                    getattr(backend, "_last_action_summary", "") or "急停仍在执行中，暂不可解除急停"
                )
            return {
                "ok": False,
                "estop_active": True,
                "message": deny_msg,
            }
        return {"ok": True, "estop_active": False}

    @app.get(PortalRoutes.MAP_META, response_model=OccupancyMapMeta)
    async def map_meta() -> OccupancyMapMeta:
        return backend.get_map_meta()

    @app.get(PortalRoutes.MAP_IMAGE)
    async def map_image() -> Response:
        return Response(content=backend.get_map_png(), media_type="image/png")

    @app.get(PortalRoutes.MAPS_REMOTE, response_model=list[RemoteMapInfo])
    @app.get("/maps/remote", response_model=list[RemoteMapInfo], include_in_schema=False)
    async def list_remote_maps() -> list[RemoteMapInfo]:
        try:
            return await asyncio.to_thread(backend.list_remote_maps)
        except Exception as exc:
            logger.warning("Failed to list remote maps: %s", exc)
            return []

    @app.post(PortalRoutes.MAPS_REMOTE_SELECT)
    @app.post("/maps/remote/select", include_in_schema=False)
    async def select_remote_map(req: SelectRemoteMapRequest) -> dict:
        try:
            return await asyncio.to_thread(backend.select_remote_map, req.map_name, req.start_nav)
        except Exception as exc:
            logger.warning("Failed to select remote map %s: %s", req.map_name, exc)
            return {"ok": False, "message": f"加载机载地图失败: {exc}"}

    @app.post(PortalRoutes.MAPPING_FINISH)
    @app.post("/mapping/finish", include_in_schema=False)
    async def finish_mapping(req: FinishMappingRequest) -> dict:
        try:
            return await asyncio.to_thread(backend.finish_mapping, req.map_name)
        except Exception as exc:
            logger.warning("Failed to finish mapping %s: %s", req.map_name, exc)
            return {"ok": False, "message": f"保存建图失败: {exc}"}

    @app.post(PortalRoutes.MAPPING_RESET)
    @app.post("/mapping/reset", include_in_schema=False)
    async def reset_live_map() -> dict:
        try:
            return await asyncio.to_thread(backend.reset_live_map)
        except Exception as exc:
            logger.warning("Failed to reset live map: %s", exc)
            return {"ok": False, "message": f"重置实时地图失败: {exc}"}

    @app.get(PortalRoutes.CAMERA_SNAPSHOT)
    async def camera_snapshot(camera_id: str, depth: bool = False) -> Response:
        if camera_id not in CAMERA_IDS:
            raise HTTPException(status_code=404, detail=f"Unknown camera: {camera_id}")
        jpg = await asyncio.to_thread(backend.get_camera_jpeg, camera_id, depth=depth)
        return Response(content=jpg, media_type="image/jpeg")

    @app.get(PortalRoutes.CAMERA_DEPTH_AT, response_model=DepthQueryResponse)
    async def camera_depth_at(
        camera_id: str,
        u: float = Query(..., ge=0.0, le=1.0),
        v: float = Query(..., ge=0.0, le=1.0),
    ) -> DepthQueryResponse:
        if camera_id not in CAMERA_IDS:
            raise HTTPException(status_code=404, detail=f"Unknown camera: {camera_id}")
        return await asyncio.to_thread(backend.query_depth, camera_id, u, v)

    async def _mjpeg_generator(request: Request, camera_id: str, depth: bool) -> AsyncIterator[bytes]:
        boundary = b"--frame\r\nContent-Type: image/jpeg\r\n\r\n"
        interval = 1.0 / (8.0 if depth else 10.0)
        try:
            while True:
                if await request.is_disconnected():
                    break
                jpg = await asyncio.to_thread(backend.get_stream_camera_jpeg, camera_id, depth=depth)
                if await request.is_disconnected():
                    break
                yield boundary + jpg + b"\r\n"
                await asyncio.sleep(interval)
        except asyncio.CancelledError:
            return

    _mjpeg_headers = {
        "Cache-Control": "no-store, no-cache, must-revalidate, max-age=0",
        "Pragma": "no-cache",
    }

    @app.get(PortalRoutes.STREAM_RGB)
    async def stream_rgb(camera_id: str, request: Request) -> StreamingResponse:
        if camera_id not in CAMERA_IDS:
            raise HTTPException(status_code=404, detail=f"Unknown camera: {camera_id}")
        return StreamingResponse(
            _mjpeg_generator(request, camera_id, depth=False),
            media_type="multipart/x-mixed-replace; boundary=frame",
            headers=_mjpeg_headers,
        )

    @app.get(PortalRoutes.STREAM_DEPTH)
    async def stream_depth(camera_id: str, request: Request) -> StreamingResponse:
        if camera_id not in CAMERA_IDS:
            raise HTTPException(status_code=404, detail=f"Unknown camera: {camera_id}")
        return StreamingResponse(
            _mjpeg_generator(request, camera_id, depth=True),
            media_type="multipart/x-mixed-replace; boundary=frame",
            headers=_mjpeg_headers,
        )

    @app.websocket(PortalRoutes.WS_CONTROL)
    async def ws_control(websocket: WebSocket) -> None:
        await websocket.accept()
        stop_evt = asyncio.Event()
        send_lock = asyncio.Lock()
        pending_tasks: set[asyncio.Task[None]] = set()

        async def _safe_send(text: str) -> None:
            if stop_evt.is_set():
                return
            async with send_lock:
                if not stop_evt.is_set():
                    await websocket.send_text(text)

        async def _push_telemetry() -> None:
            while not stop_evt.is_set():
                try:
                    frame = backend.get_telemetry()
                    await _safe_send(frame.model_dump_json())
                except Exception:
                    break
                await asyncio.sleep(1.0 / 15.0)

        async def _dispatch_async(env: CommandEnvelope) -> None:
            try:
                rec = await asyncio.to_thread(backend.handle_command, env)
            except Exception as exc:
                rec = ActionReceipt(
                    request_id=env.request_id,
                    ok=False,
                    cmd=env.payload.cmd,
                    message=f"指令执行失败: {exc}",
                )
            try:
                await _safe_send(rec.model_dump_json())
            except Exception:
                pass

        _ASYNC_CMDS = {"nav_goal", "nav_cancel", "nav_initial_pose", "robot_mode", "lift", "arm_preset", "arm_base_yaw", "arm_teleop", "estop"}

        push_task = asyncio.create_task(_push_telemetry())
        try:
            while True:
                raw = await websocket.receive_json()
                try:
                    envelope = CommandEnvelope.model_validate(raw)
                except Exception as exc:
                    receipt = ActionReceipt(
                        request_id=str(raw.get("request_id", "invalid")),
                        ok=False,
                        cmd=str(raw.get("payload", {}).get("cmd", "unknown")),
                        message=f"指令解析失败: {exc}",
                    )
                    await _safe_send(receipt.model_dump_json())
                    continue

                cmd_name = envelope.payload.cmd
                # Always service heartbeat inline immediately so slow RPCs can never starve the watchdog
                if cmd_name == "heartbeat":
                    receipt = backend.handle_command(envelope)
                    await _safe_send(receipt.model_dump_json())
                    continue

                # Latch E-Stop safety state immediately before running off-loop hardware stops
                if cmd_name == "estop" and getattr(envelope.payload, "engage", True):
                    safety = getattr(backend, "safety", None)
                    if safety is not None:
                        safety.engage_estop(getattr(envelope.payload, "reason", "ws_estop"))

                # Fault-locked control loop refuses all motion & estop-release commands
                # (allow only heartbeat, estop engage, nav_cancel, and lift stop)
                fault = app.state.control_loop_fault or backend.control_loop_fault
                if fault is not None:
                    is_estop_engage = cmd_name == "estop" and bool(getattr(envelope.payload, "engage", True))
                    is_lift_stop = cmd_name == "lift" and getattr(envelope.payload, "mode", None) == "stop"
                    if cmd_name != "nav_cancel" and not is_estop_engage and not is_lift_stop:
                        msg = (
                            f"控制循环故障锁定，无法解除急停: {fault}"
                            if cmd_name == "estop"
                            else f"控制循环故障已锁定，拒绝执行运动指令: {fault}"
                        )
                        receipt = ActionReceipt(
                            request_id=envelope.request_id,
                            ok=False,
                            cmd=cmd_name,
                            message=msg,
                        )
                        await _safe_send(receipt.model_dump_json())
                        continue

                if cmd_name in _ASYNC_CMDS:
                    t = asyncio.create_task(_dispatch_async(envelope))
                    pending_tasks.add(t)
                    t.add_done_callback(pending_tasks.discard)
                else:
                    receipt = backend.handle_command(envelope)
                    await _safe_send(receipt.model_dump_json())
        except WebSocketDisconnect:
            logger.info("Control client disconnected")
        finally:
            stop_evt.set()
            push_task.cancel()
            for t in list(pending_tasks):
                t.cancel()
            await asyncio.gather(push_task, *pending_tasks, return_exceptions=True)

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
        timeout_graceful_shutdown=3,
    )


if __name__ == "__main__":
    run()
