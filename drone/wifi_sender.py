"""Streams live video (dropping stale frames) and reliably uploads saved pictures over Wi-Fi."""

from __future__ import annotations

import asyncio
import json
import os
import queue
from pathlib import Path
from typing import Any

import cv2

RECONNECT_S = 1.0


def encode_jpeg(frame: Any, quality: int = 75) -> bytes:
    ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, int(quality)])
    if not ok:
        raise ValueError("JPEG encode failed")
    return buf.tobytes()


class MediaQueue:
    """Thread-safe queue holding only the newest video frame plus a persistent picture outbox."""

    def __init__(self, outbox_dir: Path) -> None:
        self.outbox_dir = Path(outbox_dir)
        self.outbox_dir.mkdir(parents=True, exist_ok=True)
        self._latest_video: bytes | None = None
        self._pending: queue.SimpleQueue[tuple[dict[str, Any], Path]] = queue.SimpleQueue()
        self._load_existing()

    def _load_existing(self) -> None:
        for meta_path in sorted(self.outbox_dir.glob("*.json")):
            img_path = meta_path.with_suffix(".jpg")
            if not img_path.exists():
                meta_path.unlink(missing_ok=True)
                continue
            try:
                meta = json.loads(meta_path.read_text(encoding="utf-8"))
                self._pending.put((meta, img_path))
            except (OSError, ValueError):
                meta_path.unlink(missing_ok=True)

    def set_video_jpeg(self, jpeg: bytes) -> None:
        self._latest_video = jpeg

    def take_video(self) -> bytes | None:
        data, self._latest_video = self._latest_video, None
        return data

    def enqueue_jpeg(self, kind: str, sid: str, raw: bytes, image_time: float) -> Path:
        stem = f"{int(image_time * 1000)}_{sid}_{kind}"
        img_path = self.outbox_dir / f"{stem}.jpg"
        meta_path = self.outbox_dir / f"{stem}.json"
        meta = {"type": "picture", "kind": kind, "id": sid, "image_time": float(image_time)}
        tmp = img_path.with_suffix(".tmp")
        tmp.write_bytes(raw)
        os.replace(tmp, img_path)
        meta_path.write_text(json.dumps(meta), encoding="utf-8")
        self._pending.put((meta, img_path))
        return img_path

    def next_picture(self) -> tuple[dict[str, Any], Path] | None:
        try:
            return self._pending.get_nowait()
        except queue.Empty:
            return None

    def requeue(self, item: tuple[dict[str, Any], Path]) -> None:
        self._pending.put(item)

    def ack_picture(self, img_path: Path) -> None:
        img_path.unlink(missing_ok=True)
        img_path.with_suffix(".json").unlink(missing_ok=True)


async def run_wifi_sender(url: str, media: MediaQueue, stop: asyncio.Event | None = None) -> None:
    """Connects to ws://<gcs>:8000/ws/media/{drone} and reconnects forever on drop."""
    import websockets

    while stop is None or not stop.is_set():
        try:
            async with websockets.connect(url, open_timeout=3, ping_interval=5, ping_timeout=5) as ws:
                while stop is None or not stop.is_set():
                    sent = False
                    item = media.next_picture()
                    if item is not None:
                        meta, img_path = item
                        try:
                            await ws.send(json.dumps(meta))
                            await ws.send(img_path.read_bytes())
                            ack = json.loads(await asyncio.wait_for(ws.recv(), timeout=5.0))
                            if ack.get("ok"):
                                media.ack_picture(img_path)
                            elif ack.get("ok") is False:
                                print(f"Picture {img_path.name} rejected: {ack.get('error')}", flush=True)
                                media.ack_picture(img_path)
                            else:
                                media.requeue(item)
                        except Exception:
                            media.requeue(item)
                            raise
                        sent = True
                    video = media.take_video()
                    if video is not None:
                        await ws.send(video)
                        sent = True
                    if not sent:
                        await asyncio.sleep(0.05)
        except Exception:
            await asyncio.sleep(RECONNECT_S)
