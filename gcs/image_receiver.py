"""WebSocket media receiver and MJPEG streamer for live video and saved pictures."""

from __future__ import annotations

import asyncio
import json
import math
import re
import time
from collections.abc import AsyncIterator
from pathlib import Path
from typing import Any

import cv2
import numpy as np
from fastapi import HTTPException, Request, WebSocket
from fastapi.responses import StreamingResponse

LOOPBACK_HOSTS = frozenset({"127.0.0.1", "::1", "::ffff:127.0.0.1"})
VALID_KINDS = ("detection", "proof", "proof_high")
MAX_VIDEO_BYTES = 5 * 1024 * 1024
MAX_PICTURE_BYTES = 15 * 1024 * 1024
MAX_IMAGE_DIM = 4096
_SAFE_ID_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]{0,63}$")


def is_allowed_drone_client(drones: dict[str, dict[str, Any]], drone: str, client_host: str | None) -> bool:
    """Enforce configured wifi_ip when set; if empty/null (dynamic DHCP), allow any client (Origin check still blocks browsers)."""
    if drone not in drones:
        return False
    expected = drones[drone].get("wifi_ip")
    return not expected or client_host == expected or client_host in LOOPBACK_HOSTS


def _validate_image_bytes(data: bytes) -> tuple[str, str]:
    """Decode JPEG/PNG in a worker thread and enforce bounded image dimensions."""
    if len(data) >= 4 and data.startswith(b"\xff\xd8\xff"):
        ext, mime = "jpg", "image/jpeg"
    elif len(data) >= 16 and data.startswith(b"\x89PNG\r\n\x1a\n"):
        ext, mime = "png", "image/png"
    else:
        raise ValueError("Unsupported image format; expected JPEG or PNG")

    arr = np.frombuffer(data, dtype=np.uint8)
    img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
    if img is None or img.ndim < 2:
        raise ValueError("Corrupt or undecodable image payload")
    h, w = img.shape[:2]
    if not (1 <= w <= MAX_IMAGE_DIM and 1 <= h <= MAX_IMAGE_DIM):
        raise ValueError(f"Image dimensions {w}x{h} exceed {MAX_IMAGE_DIM}x{MAX_IMAGE_DIM} limit")
    return ext, mime


def _sanitize_id(raw_id: Any) -> str:
    sid = str(raw_id or "").strip()
    if not sid or ".." in sid or not _SAFE_ID_RE.match(sid):
        raise ValueError(f"Invalid picture id: {raw_id!r}")
    return sid


def _read_description(text: str) -> dict[str, Any]:
    description = json.loads(text)  # JSONDecodeError is a ValueError
    if not isinstance(description, dict) or description.get("type") != "picture":
        raise ValueError("Expected a picture description")
    return description


class ImageReceiver:
    """Receives /ws/media/{drone} frames & photos and streams MJPEG via show_video()."""

    def __init__(self, runtime: Any) -> None:
        self.runtime = runtime
        self._frames: dict[str, tuple[bytes, str, float, int]] = {}
        self._conds: dict[str, asyncio.Condition] = {d: asyncio.Condition() for d in runtime.drones}
        self._pic_seq = 0

    def latest_frame(self, drone: str) -> tuple[bytes, str, float, int] | None:
        return self._frames.get(drone)

    async def _wait_next_frame(
        self, drone: str, after_seq: int, timeout: float = 1.0
    ) -> tuple[bytes, str, float, int] | None:
        cond = self._conds.get(drone)
        if cond is None:
            return None
        async with cond:
            cur = self._frames.get(drone)
            if cur is not None and cur[3] > after_seq:
                return cur
            try:
                await asyncio.wait_for(
                    cond.wait_for(lambda: (self._frames.get(drone) or (b"", "", 0.0, 0))[3] > after_seq),
                    timeout=timeout,
                )
            except asyncio.TimeoutError:
                return None
            return self._frames.get(drone)

    async def _on_video_frame(self, drone: str, raw: bytes) -> bool:
        if len(raw) > MAX_VIDEO_BYTES:
            return False
        try:
            _, mime = await asyncio.to_thread(_validate_image_bytes, raw)
        except ValueError:
            return False

        prev = self._frames.get(drone)
        seq = (prev[3] if prev is not None else 0) + 1
        self._frames[drone] = (raw, mime, time.time(), seq)
        cond = self._conds[drone]
        async with cond:
            cond.notify_all()
        await self.runtime.video(drone)
        return True

    async def _on_picture(self, drone: str, meta: dict[str, Any], raw: bytes) -> dict[str, Any]:
        kind = str(meta.get("kind") or "")
        if kind not in VALID_KINDS:
            raise ValueError(f"Unsupported picture kind: {kind!r}")
        sid = _sanitize_id(meta.get("id"))
        try:
            image_time = float(meta["image_time"])
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError("Missing or invalid image_time") from exc
        if not math.isfinite(image_time):
            raise ValueError("Non-finite image_time")

        if len(raw) > MAX_PICTURE_BYTES:
            raise ValueError("Picture exceeds maximum allowed size")
        ext, _ = await asyncio.to_thread(_validate_image_bytes, raw)

        root = Path(self.runtime.folder).resolve()
        pic_dir = root / "pictures"
        pic_dir.mkdir(parents=True, exist_ok=True)
        self._pic_seq += 1
        fname = f"{sid}_{kind}_{int(image_time * 1000)}_{self._pic_seq}.{ext}"
        dest = (pic_dir / fname).resolve()
        if not dest.is_relative_to(root):
            raise ValueError("Invalid picture destination path")
        dest.write_bytes(raw)
        rel_path = dest.relative_to(root).as_posix()

        await self.runtime.picture(drone, kind, sid, rel_path, image_time)
        return {"ok": True, "kind": kind, "id": sid, "path": rel_path}

    async def receive_images(self, websocket: WebSocket, drone: str) -> None:
        """Serve /ws/media/{drone}. A video frame is one binary message. A saved picture is a JSON message with
        type "picture", kind, id and image_time, then one binary message. Every picture gets an answer."""
        client_host = websocket.client.host if websocket.client else None
        # A browser always sends an origin and a Pi never does, so no web page can send fake pictures
        if "origin" in websocket.headers or not is_allowed_drone_client(self.runtime.drones, drone, client_host):
            await websocket.close(code=1008)
            return

        await websocket.accept()
        picture: dict[str, Any] | None = None  # described, its bytes come next
        while (msg := await websocket.receive())["type"] != "websocket.disconnect":
            raw = msg.get("bytes")
            try:
                if raw is None:
                    picture = None
                    picture = _read_description(msg["text"])
                elif picture is None:
                    await self._on_video_frame(drone, raw)
                else:
                    described, picture = picture, None
                    await websocket.send_json(await self._on_picture(drone, described, raw))
            except ValueError as problem:
                await websocket.send_json({"ok": False, "error": str(problem)})

    async def show_video(self, drone: str, request: Request) -> StreamingResponse:
        """Stream live MJPEG frames for `drone` to the GCS screen."""
        if drone not in self.runtime.drones:
            raise HTTPException(status_code=404, detail="Unknown drone")

        async def _stream() -> AsyncIterator[bytes]:
            last_seq = 0
            cur = self.latest_frame(drone)
            if cur is not None:
                data, mime, _, last_seq = cur
                yield (
                    b"--frame\r\nContent-Type: " + mime.encode("ascii")
                    + f"\r\nContent-Length: {len(data)}\r\n\r\n".encode("ascii")
                    + data + b"\r\n"
                )
            while True:
                if await request.is_disconnected():
                    break
                nxt = await self._wait_next_frame(drone, last_seq, timeout=1.0)
                if nxt is None:
                    continue
                data, mime, _, last_seq = nxt
                yield (
                    b"--frame\r\nContent-Type: " + mime.encode("ascii")
                    + f"\r\nContent-Length: {len(data)}\r\n\r\n".encode("ascii")
                    + data + b"\r\n"
                )

        return StreamingResponse(_stream(), media_type="multipart/x-mixed-replace; boundary=frame")
