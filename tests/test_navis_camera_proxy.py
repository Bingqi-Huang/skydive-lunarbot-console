"""Tests for direct Navis chassis front camera MJPEG proxy and Mac Console endpoints."""

from __future__ import annotations

import asyncio

from fastapi.testclient import TestClient
import httpx
import pytest

from mac_console.main import create_console_app
from mac_console.navis_camera import (
    NAVIS_FRONT_CAMERA_ID,
    NavisVideoProxy,
    extract_mjpeg_frames,
    render_navis_placeholder_jpeg,
)
from robot_portal.backends.mock_backend import MockRobotBackend
from robot_portal.config import load_robot_config


def test_extract_mjpeg_frames_parses_web_video_server_content_length_stream() -> None:
    jpg1 = render_navis_placeholder_jpeg("frame-1")
    jpg2 = render_navis_placeholder_jpeg("frame-2")
    raw = (
        b"--boundarydonotcross\r\n"
        b"Content-Type: image/jpeg\r\n"
        + f"Content-Length: {len(jpg1)}\r\n\r\n".encode("ascii")
        + jpg1
        + b"\r\n--boundarydonotcross\r\n"
        b"Content-Type: image/jpeg\r\n"
        + f"Content-Length: {len(jpg2)}\r\n\r\n".encode("ascii")
        + jpg2
        + b"\r\n"
    )

    buf = bytearray()
    extracted: list[bytes] = []
    # Feed in small arbitrary chunks to verify incremental framing
    for idx in range(0, len(raw), 512):
        buf.extend(raw[idx : idx + 512])
        extracted.extend(extract_mjpeg_frames(buf))

    assert len(extracted) == 2
    assert extracted[0] == jpg1
    assert extracted[1] == jpg2


def test_navis_video_proxy_streams_reframed_mjpeg_from_upstream() -> None:
    jpg = render_navis_placeholder_jpeg("live-navis")
    upstream_body = (
        b"--boundarydonotcross\r\n"
        b"Content-Type: image/jpeg\r\n"
        + f"Content-Length: {len(jpg)}\r\n\r\n".encode("ascii")
        + jpg
        + b"\r\n"
    )
    requested_urls: list[str] = []

    def handler(request: httpx.Request) -> httpx.Response:
        requested_urls.append(str(request.url))
        return httpx.Response(
            200,
            headers={"Content-Type": "multipart/x-mixed-replace;boundary=boundarydonotcross"},
            content=upstream_body,
        )

    proxy = NavisVideoProxy(
        {"backend": {"mode": "real"}, "navis": {"host": "192.168.1.102"}},
        mock_mode=False,
    )

    async def read_one() -> bytes:
        gen = proxy.stream_mjpeg(depth=False, transport=httpx.MockTransport(handler))
        try:
            return await asyncio.wait_for(gen.__anext__(), timeout=2.0)
        finally:
            await gen.aclose()

    chunk = asyncio.run(read_one())
    assert requested_urls
    assert "http://192.168.1.102:8080/stream?" in requested_urls[0]
    assert "topic=%2Fcamera_01%2Fcolor%2Fimage_raw" in requested_urls[0]
    assert chunk.startswith(b"--frame\r\nContent-Type: image/jpeg\r\n")
    assert jpg in chunk


def test_console_exposes_navis_front_camera_endpoints(tmp_path) -> None:
    cfg = load_robot_config()
    backend = MockRobotBackend(cfg)
    app = create_console_app(direct_backend=backend, data_dir=tmp_path)

    with TestClient(app) as client:
        snap_rgb = client.get(f"/api/cameras/{NAVIS_FRONT_CAMERA_ID}/snapshot")
        assert snap_rgb.status_code == 200
        assert snap_rgb.headers["content-type"] == "image/jpeg"
        assert snap_rgb.content.startswith(b"\xff\xd8")

        snap_depth = client.get(f"/api/cameras/{NAVIS_FRONT_CAMERA_ID}/snapshot?depth=true")
        assert snap_depth.status_code == 200
        assert snap_depth.headers["content-type"] == "image/jpeg"
        assert snap_depth.content.startswith(b"\xff\xd8")

        depth_at = client.get(f"/api/cameras/{NAVIS_FRONT_CAMERA_ID}/depth_at?u=0.5&v=0.5")
        assert depth_at.status_code == 200
        body = depth_at.json()
        assert body["camera_id"] == NAVIS_FRONT_CAMERA_ID
        assert body["valid"] is False

        with client.stream("GET", f"/streams/{NAVIS_FRONT_CAMERA_ID}/rgb") as resp:
            assert resp.status_code == 200
            assert "multipart/x-mixed-replace" in resp.headers["content-type"]
            first = next(resp.iter_bytes())
            assert b"--frame\r\n" in first
            assert b"\xff\xd8" in first
