"""Direct MJPEG & snapshot proxy for the AgileX Navis chassis front camera (web_video_server :8080).

Streams ``/camera_01/color/image_raw`` and ``/camera_01/depth/image_raw`` directly from the
Navis navigation host without adding load to the onboard ``robot_portal`` or touching arm/teleop
pipelines. Re-frames upstream ``--boundarydonotcross`` multipart streams into standard
``--frame`` MJPEG frames and gracefully emits placeholder JPEGs when offline or in mock mode.
"""

from __future__ import annotations

import asyncio
import logging
import os
import re
from typing import Any, AsyncIterator
from urllib.parse import urlencode

import cv2
import httpx
import numpy as np

logger = logging.getLogger("mac_console.navis_camera")

NAVIS_FRONT_CAMERA_ID = "navis_front"

_CONTENT_LENGTH_RE = re.compile(rb"content-length\s*:\s*(\d+)", re.IGNORECASE)
_MAX_BUFFER_BYTES = 2 * 1024 * 1024


def render_navis_placeholder_jpeg(label: str, sublabel: str = "", width: int = 640, height: int = 480) -> bytes:
    """Render a compact dark placeholder JPEG when Navis camera stream is offline or mocked."""
    img = np.full((height, width, 3), 26, dtype=np.uint8)
    cv2.rectangle(img, (16, 16), (width - 16, height - 16), (72, 78, 92), 2)
    cv2.putText(
        img,
        label,
        (36, height // 2 - 10),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.75,
        (230, 232, 238),
        2,
        cv2.LINE_AA,
    )
    if sublabel:
        cv2.putText(
            img,
            sublabel,
            (36, height // 2 + 26),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (156, 164, 178),
            1,
            cv2.LINE_AA,
        )
    ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
    return buf.tobytes() if ok else b""


def extract_mjpeg_frames(buf: bytearray) -> list[bytes]:
    """Extract complete JPEG payloads from an incremental multipart/x-mixed-replace buffer.

    Supports both ``Content-Length`` framed parts (ROS ``web_video_server`` default) and raw
    JPEG SOI/EOI markers (``\\xff\\xd8`` .. ``\\xff\\xd9``), mutating ``buf`` in place.
    """
    frames: list[bytes] = []
    while True:
        hdr_end = buf.find(b"\r\n\r\n")
        soi = buf.find(b"\xff\xd8")

        # Prefer exact Content-Length framing when multipart header precedes the JPEG payload.
        if hdr_end != -1 and (soi == -1 or hdr_end < soi):
            header_block = bytes(buf[:hdr_end])
            match = _CONTENT_LENGTH_RE.search(header_block)
            if match is not None:
                body_len = int(match.group(1))
                body_start = hdr_end + 4
                body_end = body_start + body_len
                if len(buf) < body_end:
                    break
                payload = bytes(buf[body_start:body_end])
                del buf[:body_end]
                if payload.startswith(b"\xff\xd8"):
                    frames.append(payload)
                continue
            # Header without Content-Length: discard header and fall back to SOI/EOI scan.
            del buf[: hdr_end + 4]
            continue

        if soi == -1:
            if len(buf) > 4096:
                del buf[:-1024]
            break

        if soi > 0:
            del buf[:soi]

        eoi = buf.find(b"\xff\xd9", 2)
        if eoi == -1:
            if len(buf) > _MAX_BUFFER_BYTES:
                buf.clear()
            break

        frames.append(bytes(buf[: eoi + 2]))
        del buf[: eoi + 2]

    return frames


def wrap_mjpeg_frame(jpeg_bytes: bytes) -> bytes:
    """Wrap raw JPEG bytes in the standard ``--frame`` multipart envelope."""
    return (
        b"--frame\r\n"
        b"Content-Type: image/jpeg\r\n"
        + f"Content-Length: {len(jpeg_bytes)}\r\n\r\n".encode("ascii")
        + jpeg_bytes
        + b"\r\n"
    )


class NavisVideoProxy:
    """Direct async HTTP proxy to Navis ``web_video_server`` (``:8080``)."""

    def __init__(self, config: dict[str, Any], *, mock_mode: bool = False) -> None:
        navis_cfg = config.get("navis", {}) if isinstance(config, dict) else {}
        backend_mode = str((config.get("backend", {}) if isinstance(config, dict) else {}).get("mode", "mock")).lower()
        self.mock_mode = bool(mock_mode or backend_mode == "mock")
        self.host = str(os.environ.get("LUNARBOT_NAVIS_HOST") or navis_cfg.get("host", "192.168.1.102")).strip()
        self.video_port = int(
            os.environ.get("LUNARBOT_NAVIS_VIDEO_PORT") or navis_cfg.get("video_port", 8080)
        )
        self.rgb_topic = str(navis_cfg.get("video_rgb_topic", "/camera_01/color/image_raw")).strip()
        self.depth_topic = str(navis_cfg.get("video_depth_topic", "/camera_01/depth/image_raw")).strip()
        self.quality = max(20, min(95, int(navis_cfg.get("video_quality", 80))))
        self.base_url = f"http://{self.host}:{self.video_port}"

        self._mock_rgb = render_navis_placeholder_jpeg(
            "Navis Chassis Front (Mock)",
            f"{self.host}:{self.video_port} {self.rgb_topic}",
        )
        self._mock_depth = render_navis_placeholder_jpeg(
            "Navis Chassis Depth (Mock)",
            f"{self.host}:{self.video_port} {self.depth_topic}",
        )
        self._offline_rgb = render_navis_placeholder_jpeg(
            "Navis Front Camera Offline",
            f"Retrying {self.host}:{self.video_port} ...",
        )
        self._offline_depth = render_navis_placeholder_jpeg(
            "Navis Depth Camera Offline",
            f"Retrying {self.host}:{self.video_port} ...",
        )

    def stream_url(self, depth: bool = False) -> str:
        topic = self.depth_topic if depth else self.rgb_topic
        # ROS1 web_video_server disconnects if slashes in topic= are percent-encoded as %2F.
        params = urlencode({"topic": topic, "type": "mjpeg", "quality": self.quality}, safe="/")
        return f"{self.base_url}/stream?{params}"

    def snapshot_url(self, depth: bool = False) -> str:
        topic = self.depth_topic if depth else self.rgb_topic
        params = urlencode({"topic": topic, "quality": self.quality}, safe="/")
        return f"{self.base_url}/snapshot?{params}"

    def _placeholder(self, depth: bool) -> bytes:
        if self.mock_mode:
            return self._mock_depth if depth else self._mock_rgb
        return self._offline_depth if depth else self._offline_rgb

    async def get_snapshot(self, depth: bool = False) -> bytes:
        if self.mock_mode:
            return self._placeholder(depth)
        timeout = httpx.Timeout(connect=2.0, read=3.0, write=3.0, pool=3.0)
        try:
            async with httpx.AsyncClient(timeout=timeout, trust_env=False) as client:
                resp = await client.get(self.snapshot_url(depth=depth))
                if resp.status_code == 200 and resp.content.startswith(b"\xff\xd8"):
                    return resp.content
        except (httpx.HTTPError, OSError) as exc:
            logger.debug("Navis camera snapshot failed (%s): %s", self.snapshot_url(depth=depth), exc)
        return self._placeholder(depth)

    async def stream_mjpeg(
        self,
        depth: bool = False,
        request: Any = None,
        *,
        transport: httpx.AsyncBaseTransport | None = None,
    ) -> AsyncIterator[bytes]:
        if self.mock_mode and transport is None:
            frame = wrap_mjpeg_frame(self._placeholder(depth))
            try:
                while True:
                    if request is not None and await request.is_disconnected():
                        return
                    yield frame
                    await asyncio.sleep(0.5)
            except asyncio.CancelledError:
                return
            return

        url = self.stream_url(depth=depth)
        timeout = httpx.Timeout(connect=2.5, read=4.0, write=5.0, pool=5.0)
        client_kwargs: dict[str, Any] = {"timeout": timeout, "trust_env": False}
        if transport is not None:
            client_kwargs["transport"] = transport

        try:
            async with httpx.AsyncClient(**client_kwargs) as client:
                while True:
                    if request is not None and await request.is_disconnected():
                        return
                    got_frame = False
                    buf = bytearray()
                    try:
                        async with client.stream("GET", url) as resp:
                            if resp.status_code == 200:
                                async for chunk in resp.aiter_bytes():
                                    if request is not None and await request.is_disconnected():
                                        return
                                    if not chunk:
                                        continue
                                    buf.extend(chunk)
                                    for jpg in extract_mjpeg_frames(buf):
                                        got_frame = True
                                        yield wrap_mjpeg_frame(jpg)
                    except asyncio.CancelledError:
                        return
                    except (httpx.HTTPError, OSError) as exc:
                        logger.debug("Navis MJPEG stream interrupted (%s): %s", url, exc)

                    if request is not None and await request.is_disconnected():
                        return
                    if not got_frame:
                        yield wrap_mjpeg_frame(self._placeholder(depth))
                    await asyncio.sleep(1.0)
        except asyncio.CancelledError:
            return
