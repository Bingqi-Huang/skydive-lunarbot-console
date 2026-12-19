"""Mac-side FastAPI single-port orchestrator serving the 4-page Web Console and API."""

from __future__ import annotations

import asyncio
import json
import logging
from contextlib import asynccontextmanager
from pathlib import Path
from typing import AsyncIterator, Optional

from fastapi import FastAPI, HTTPException, Query, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse, Response, StreamingResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

from mac_console.action_gate import ActionGate
from mac_console.portal_client import PortalClient
from mac_console.semantic_map import SemanticMapStore, project_annotation_to_map
from mac_console.voice_bus import VoiceInteractionBus, VoiceSimulateRequest
from robot_portal.backends.base import RobotBackend
from robot_portal.config import REPO_ROOT, load_robot_config
from shared.protocol import (
    ActionReceipt,
    AnnotateSemanticRequest,
    CAMERA_IDS,
    CommandEnvelope,
    DepthQueryResponse,
    EStopCommand,
    OccupancyMapMeta,
    SavedMapSummary,
    SemanticLandmark,
)

logger = logging.getLogger("mac_console")

WEB_DIST_DIR = REPO_ROOT / "mac_console" / "web_dist"


class SaveMapRequest(BaseModel):
    name: str


def create_console_app(
    *,
    direct_backend: Optional[RobotBackend] = None,
    data_dir: Optional[Path] = None,
) -> FastAPI:
    config = load_robot_config()
    net = config.get("network", {})
    portal = PortalClient(
        portal_host=str(net.get("portal_host", "127.0.0.1")),
        portal_port=int(net.get("portal_port", 8100)),
        direct_backend=direct_backend,
    )
    gate = ActionGate()
    semantics = SemanticMapStore(data_dir or (REPO_ROOT / "mac_console" / "data"))

    async def _dispatch_command(envelope: CommandEnvelope) -> ActionReceipt:
        cmd_name = envelope.payload.cmd
        if isinstance(envelope.payload, EStopCommand):
            receipt = await gate.execute_locked(lambda: portal.send_command(envelope), bypass_lock=True)
            gate.set_estop(envelope.payload.engage, receipt.message)
            return receipt

        is_stream = cmd_name in ("heartbeat", "base_move", "arm_twist", "nav_cancel")
        record_hist = cmd_name not in ("heartbeat", "base_move", "arm_twist")
        return await gate.execute_locked(
            lambda: portal.send_command(envelope),
            bypass_lock=is_stream,
            record_history=record_hist,
        )

    async def _annotate_semantic(req: AnnotateSemanticRequest) -> SemanticLandmark:
        telem = portal.latest_telemetry()
        depth_resp: Optional[DepthQueryResponse] = None
        if req.mode == "camera_click" and req.u is not None and req.v is not None:
            try:
                depth_resp = await portal.query_depth(req.camera_id, req.u, req.v)
            except Exception:
                depth_resp = None

        cam_cfg = config.get("cameras", {}).get(req.camera_id, {})
        mx, my, mz = project_annotation_to_map(
            req,
            telem.base.pose,
            telem.lidar.sectors_m,
            depth_resp=depth_resp,
            camera_cfg=cam_cfg,
        )
        snapshot_bytes: Optional[bytes] = None
        try:
            snapshot_bytes = await portal.get_camera_snapshot(req.camera_id, depth=False)
        except Exception:
            snapshot_bytes = None

        return semantics.add_landmark(
            name=req.name,
            x=mx,
            y=my,
            z=mz,
            yaw=telem.base.pose.yaw,
            category=req.category,
            source=req.source,
            note=req.note,
            snapshot_bytes=snapshot_bytes,
        )

    voice_bus = VoiceInteractionBus(semantics, _dispatch_command, _annotate_semantic)

    @asynccontextmanager
    async def lifespan(_app: FastAPI) -> AsyncIterator[None]:
        await portal.start()
        try:
            yield
        finally:
            await portal.stop()

    app = FastAPI(title="Skydive-LunarBot Mac Console", version="0.1.0", lifespan=lifespan)
    app.state.portal = portal
    app.state.gate = gate
    app.state.semantics = semantics
    app.state.config = config

    app.add_middleware(
        CORSMiddleware,
        allow_origins=["*"],
        allow_methods=["*"],
        allow_headers=["*"],
    )

    @app.get("/api/health")
    async def health() -> dict:
        telem = portal.latest_telemetry()
        return {
            "ok": True,
            "portal_connected": portal.connected,
            "backend_mode": telem.backend_mode,
            "action_state": gate.state,
            "landmark_count": len(semantics.list_landmarks()),
        }

    @app.get("/api/state")
    async def get_state() -> dict:
        telem = portal.latest_telemetry()
        if telem.safety.estop_active:
            telem.action_state = "ESTOP"
        elif gate.state == "BUSY":
            telem.action_state = "BUSY"
        return {
            "telemetry": telem.model_dump(),
            "landmarks": [lm.model_dump() for lm in semantics.list_landmarks()],
            "history": gate.get_history(),
        }

    @app.post("/api/command", response_model=ActionReceipt)
    async def send_command(envelope: CommandEnvelope) -> ActionReceipt:
        if not envelope.request_id or envelope.request_id == "req":
            envelope.request_id = gate.new_request_id()
        return await _dispatch_command(envelope)

    @app.post("/api/estop")
    async def engage_estop(reason: str = "operator_ui") -> dict:
        res = await portal.engage_estop(reason)
        gate.set_estop(True, f"急停已触发 ({reason})")
        return res

    @app.post("/api/estop/release")
    async def release_estop() -> dict:
        res = await portal.release_estop()
        gate.set_estop(False, "急停已解除")
        return res

    # --- Camera MJPEG Proxy & Depth Query ---
    @app.get("/streams/{camera_id}/rgb")
    async def proxy_rgb(camera_id: str) -> StreamingResponse:
        if camera_id not in CAMERA_IDS:
            raise HTTPException(status_code=404, detail=f"Unknown camera: {camera_id}")
        return StreamingResponse(
            portal.stream_mjpeg(camera_id, depth=False),
            media_type="multipart/x-mixed-replace; boundary=frame",
        )

    @app.get("/streams/{camera_id}/depth")
    async def proxy_depth(camera_id: str) -> StreamingResponse:
        if camera_id not in CAMERA_IDS:
            raise HTTPException(status_code=404, detail=f"Unknown camera: {camera_id}")
        return StreamingResponse(
            portal.stream_mjpeg(camera_id, depth=True),
            media_type="multipart/x-mixed-replace; boundary=frame",
        )

    @app.get("/api/cameras/{camera_id}/snapshot")
    async def camera_snapshot(camera_id: str, depth: bool = False) -> Response:
        if camera_id not in CAMERA_IDS:
            raise HTTPException(status_code=404, detail=f"Unknown camera: {camera_id}")
        jpg = await portal.get_camera_snapshot(camera_id, depth=depth)
        return Response(content=jpg, media_type="image/jpeg")

    @app.get("/api/cameras/{camera_id}/depth_at", response_model=DepthQueryResponse)
    async def camera_depth_at(
        camera_id: str,
        u: float = Query(..., ge=0.0, le=1.0),
        v: float = Query(..., ge=0.0, le=1.0),
    ) -> DepthQueryResponse:
        if camera_id not in CAMERA_IDS:
            raise HTTPException(status_code=404, detail=f"Unknown camera: {camera_id}")
        return await portal.query_depth(camera_id, u, v)

    # --- Occupancy Map & Saved Bundles ---
    @app.get("/api/map/meta", response_model=OccupancyMapMeta)
    async def map_meta() -> OccupancyMapMeta:
        _, override_meta = semantics.get_override_map()
        if override_meta is not None:
            return override_meta
        return await portal.get_map_meta()

    @app.get("/api/map/image")
    async def map_image() -> Response:
        override_png, _ = semantics.get_override_map()
        if override_png is not None:
            return Response(content=override_png, media_type="image/png")
        png = await portal.get_map_png()
        return Response(content=png, media_type="image/png")

    @app.get("/api/maps", response_model=list[SavedMapSummary])
    async def list_maps() -> list[SavedMapSummary]:
        return semantics.list_bundles()

    @app.post("/api/maps/save", response_model=SavedMapSummary)
    async def save_map(req: SaveMapRequest) -> SavedMapSummary:
        meta = await portal.get_map_meta()
        png = await portal.get_map_png()
        return semantics.save_bundle(req.name, png, meta)

    @app.post("/api/maps/load/{name}", response_model=SavedMapSummary)
    async def load_map(name: str) -> SavedMapSummary:
        try:
            return semantics.load_bundle(name)
        except FileNotFoundError as exc:
            raise HTTPException(status_code=404, detail=str(exc)) from exc

    @app.post("/api/maps/live")
    async def use_live_map() -> dict:
        semantics.clear_override_map()
        return {"ok": True}

    # --- Semantic Landmarks ---
    @app.get("/api/semantics", response_model=list[SemanticLandmark])
    async def list_semantics() -> list[SemanticLandmark]:
        return semantics.list_landmarks()

    @app.post("/api/semantics/annotate", response_model=SemanticLandmark)
    async def annotate_semantic(req: AnnotateSemanticRequest) -> SemanticLandmark:
        return await _annotate_semantic(req)

    @app.delete("/api/semantics/{landmark_id}")
    async def delete_semantic(landmark_id: str) -> dict:
        ok = semantics.delete_landmark(landmark_id)
        if not ok:
            raise HTTPException(status_code=404, detail="Landmark not found")
        return {"ok": True}

    @app.get("/api/semantics/snapshots/{filename}")
    async def semantic_snapshot(filename: str) -> FileResponse:
        path = semantics.get_snapshot_path(filename)
        if path is None:
            raise HTTPException(status_code=404, detail="Snapshot not found")
        return FileResponse(path, media_type="image/jpeg")

    # --- Page 4 Voice & Tool Bus (Reserved) ---
    @app.get("/api/voice/status")
    async def voice_status() -> dict:
        return voice_bus.status()

    @app.post("/api/voice/simulate")
    async def voice_simulate(req: VoiceSimulateRequest) -> dict:
        return await voice_bus.handle_simulated_utterance(req.text)

    # --- Unified Browser WebSocket ---
    @app.websocket("/ws/console")
    async def ws_console(websocket: WebSocket) -> None:
        await websocket.accept()
        stop_evt = asyncio.Event()

        async def _push() -> None:
            while not stop_evt.is_set():
                telem = portal.latest_telemetry()
                if telem.safety.estop_active:
                    telem.action_state = "ESTOP"
                elif gate.state == "BUSY":
                    telem.action_state = "BUSY"
                payload = {
                    "type": "console_state",
                    "telemetry": telem.model_dump(),
                    "landmarks": [lm.model_dump() for lm in semantics.list_landmarks()],
                    "history": gate.get_history()[:12],
                }
                await websocket.send_text(json.dumps(payload, ensure_ascii=False))
                await asyncio.sleep(1.0 / 12.0)

        push_task = asyncio.create_task(_push())
        try:
            while True:
                raw = await websocket.receive_json()
                envelope = CommandEnvelope.model_validate(raw)
                if envelope.request_id == "stream" and envelope.payload.cmd in ("base_move", "arm_twist"):
                    await portal.send_stream(envelope)
                    continue
                if not envelope.request_id or envelope.request_id == "req":
                    envelope.request_id = gate.new_request_id()
                receipt = await _dispatch_command(envelope)
                await websocket.send_text(receipt.model_dump_json())
        except WebSocketDisconnect:
            pass
        finally:
            stop_evt.set()
            push_task.cancel()
            try:
                await push_task
            except asyncio.CancelledError:
                pass

    # --- Serve compiled frontend SPA if built ---
    if WEB_DIST_DIR.exists() and (WEB_DIST_DIR / "index.html").exists():
        assets_dir = WEB_DIST_DIR / "assets"
        if assets_dir.exists():
            app.mount("/assets", StaticFiles(directory=str(assets_dir)), name="assets")

        @app.get("/{full_path:path}")
        async def serve_spa(full_path: str) -> FileResponse:
            candidate = WEB_DIST_DIR / full_path
            if full_path and candidate.is_file():
                return FileResponse(candidate)
            return FileResponse(WEB_DIST_DIR / "index.html")

    return app


app = create_console_app()


def run() -> None:
    import uvicorn

    cfg = load_robot_config()
    net = cfg.get("network", {})
    uvicorn.run(
        "mac_console.main:app",
        host=str(net.get("mac_console_host", "127.0.0.1")),
        port=int(net.get("mac_console_port", 8000)),
        reload=False,
    )


if __name__ == "__main__":
    run()
