"""FastAPI GCS operator screen, media streaming, and action server."""

from __future__ import annotations

import asyncio
import json
import os
import urllib.request
from pathlib import Path
from typing import Any
from urllib.parse import urlparse

from fastapi import FastAPI, HTTPException, Request, WebSocket
from fastapi.responses import FileResponse, JSONResponse, Response
from fastapi.staticfiles import StaticFiles

from gcs.image_receiver import LOOPBACK_HOSTS, ImageReceiver

PAGE_DIR = Path(__file__).resolve().parent / "dist"  # built from ui/ with `npm run build`
TILE_DIR = (
    Path(os.environ["NIDAR_TILE_DIR"])
    if os.environ.get("NIDAR_TILE_DIR")
    else Path(__file__).resolve().parents[2] / "map_cache"
)
ALLOWED_ACTIONS = frozenset({
    "load_kml",
    "plan",
    "upload",
    "start",
    "return_all",
    "land_all",
    "late_launch",
    "pause",
    "resume",
    "continue",
    "restart",
    "new_mission",
    "kits_loaded",
})
_ALLOWED_ORIGIN_HOSTS = frozenset({"localhost", "127.0.0.1", "::1"})
_ALLOWED_IMAGE_EXTS = frozenset({".jpg", ".jpeg", ".png", ".webp"})


def _is_loopback_request(request: Request) -> bool:
    host = request.client.host if request.client else None
    return host in LOOPBACK_HOSTS


def _is_allowed_origin(request: Request) -> bool:
    if (request.headers.get("sec-fetch-site") or "").lower() == "cross-site":
        return False

    origin = request.headers.get("origin")
    if not origin:
        return True
    parsed = urlparse(origin)
    if parsed.scheme not in ("http", "https") or parsed.hostname not in _ALLOWED_ORIGIN_HOSTS:
        return False

    host_hdr = request.headers.get("host")
    if host_hdr and parsed.netloc.lower() != host_hdr.lower():
        return False
    return True


def _tile(url: str, file: Path) -> bytes | None:
    """One satellite image, from disk or else from the internet. None if neither has it."""
    if file.exists():
        return file.read_bytes()
    try:
        with urllib.request.urlopen(urllib.request.Request(url, headers={"User-Agent": "gcs"}), timeout=10) as answer:
            data = answer.read()
    except OSError:
        return None
    file.parent.mkdir(parents=True, exist_ok=True)
    file.write_bytes(data)
    return data


def create_app(runtime: Any) -> FastAPI:
    """Create the FastAPI GCS operator & media app and attach `runtime` synchronously."""
    app = FastAPI(title="RescueSwarm GCS", docs_url=None, redoc_url=None, openapi_url=None)
    receiver = ImageReceiver(runtime)
    app.state.runtime = runtime
    app.state.image_receiver = receiver

    runtime.attach(app)

    @app.middleware("http")
    async def _guard_operator_routes(request: Request, call_next):
        if not _is_loopback_request(request) or not _is_allowed_origin(request):
            return JSONResponse({"ok": False, "error": "Forbidden"}, status_code=403)
        resp = await call_next(request)
        resp.headers["Cache-Control"] = "no-store"
        resp.headers["X-Content-Type-Options"] = "nosniff"
        return resp

    @app.get("/tiles/{z}/{x}/{y}")
    async def get_tile(z: int, x: int, y: int) -> Response:
        if z < 0 or z > 22 or x < 0 or y < 0 or x >= (1 << z) or y >= (1 << z):
            return Response(status_code=404)
        url = runtime.map["tile_url"].format(z=z, x=x, y=y)
        data = await asyncio.to_thread(_tile, url, TILE_DIR / str(z) / str(x) / str(y))
        return Response(status_code=404) if data is None else Response(data, media_type="image/jpeg")

    @app.get("/api/map")
    async def get_map() -> JSONResponse:
        return JSONResponse({name: runtime.map[name] for name in ("attribution", "min_zoom", "max_zoom")})

    @app.get("/api/state")
    async def get_state() -> JSONResponse:
        return JSONResponse(runtime.snapshot())

    @app.post("/api/action")
    async def post_action(request: Request) -> JSONResponse:
        if "application/json" not in (request.headers.get("content-type") or "").lower():
            return JSONResponse({"ok": False, "error": "Expected application/json"}, status_code=415)
        try:
            body = await request.json()
        except Exception:
            return JSONResponse({"ok": False, "error": "Invalid JSON body"}, status_code=400)

        if not isinstance(body, dict):
            return JSONResponse({"ok": False, "error": "JSON body must be an object"}, status_code=400)

        action_name = body.get("action")
        if not isinstance(action_name, str) or action_name not in ALLOWED_ACTIONS:
            return JSONResponse({"ok": False, "error": f"Unknown or disallowed action: {action_name!r}"}, status_code=400)

        data = {k: v for k, v in body.items() if k != "action"}
        if action_name == "load_kml" and (not isinstance(data.get("kml"), str) or not data["kml"].strip()):
            return JSONResponse({"ok": False, "error": "load_kml requires non-empty 'kml' string"}, status_code=400)
        if action_name in ("late_launch", "restart") and str(data.get("drone")) not in runtime.drones:
            return JSONResponse({"ok": False, "error": f"{action_name} requires a valid 'drone'"}, status_code=400)
        if action_name in ("pause", "resume") and data.get("drone") is not None and str(data["drone"]) not in runtime.drones:
            return JSONResponse({"ok": False, "error": f"{action_name} requires a valid 'drone' or null"}, status_code=400)

        try:
            result = await runtime.action(action_name, data)
        except ValueError as exc:
            return JSONResponse({"ok": False, "error": str(exc)}, status_code=400)

        out = {"ok": True}
        if isinstance(result, dict):
            out.update(result)
        return JSONResponse(out)

    @app.websocket("/ws/media/{drone}")
    async def ws_media(websocket: WebSocket, drone: str) -> None:
        await receiver.receive_images(websocket, drone)

    @app.get("/api/video/{drone}")
    async def get_video(drone: str) -> Response:
        return receiver.show_video(drone)

    @app.get("/api/pictures/{rel_path:path}")
    async def get_picture(rel_path: str) -> FileResponse:
        root = Path(runtime.folder).resolve()
        target = (root / rel_path).resolve()
        if not target.is_relative_to(root) or target == root:
            raise HTTPException(status_code=403, detail="Forbidden path")
        if target.suffix.lower() not in _ALLOWED_IMAGE_EXTS or not target.is_file():
            raise HTTPException(status_code=404, detail="Picture not found")
        return FileResponse(target)

    @app.get("/api/report")
    async def get_report() -> JSONResponse:
        return JSONResponse(runtime.report())  # null before Start

    @app.get("/api/report/export")
    async def export_report() -> Response:
        report = runtime.report()
        if report is None:
            raise HTTPException(status_code=404, detail="The mission has not started")
        return Response(
            content=json.dumps(report, indent=2),
            media_type="application/json",
            headers={"Content-Disposition": 'attachment; filename="report.json"'},
        )

    app.mount("/", StaticFiles(directory=PAGE_DIR, html=True), name="page")
    return app
