"""Separate vision process: owns the camera, YOLO detector, and takeoff reference gallery."""

from __future__ import annotations

import queue
import time
from typing import Any

from drone.camera import Camera
from drone.detector import find_people, load_detector
from drone.landing import TakeoffGallery, guide_landing
from drone.wifi_sender import encode_jpeg

VALID_JOBS = ("idle", "takeoff_pics", "detect", "centre", "landing")


def run_vision(
    camera_cfg: dict[str, Any],
    model_path: str | None,
    min_confidence: float,
    jobs: Any,
    results: Any,
    source: int | str = 0,
    load_model_fn: Any = load_detector,
) -> None:
    """Process entry point. Control repeats the active job every second so restarts recover automatically."""
    cam = Camera(source=source, width=camera_cfg["width"], height=camera_cfg["height"])
    cam.start()
    model = load_model_fn(model_path) if model_path else None
    last_frame = None
    gallery = TakeoffGallery()
    job = "idle"
    last_meta: dict[str, Any] = {}
    last_health = 0.0
    last_video = 0.0

    try:
        while True:
            try:
                while True:
                    msg = jobs.get_nowait()
                    if msg is None:
                        return
                    nxt = msg.get("job")
                    if nxt in VALID_JOBS:
                        if job == "takeoff_pics" and nxt != "takeoff_pics":
                            gallery.link_takeoff_pictures()
                        if nxt == "takeoff_pics" and job != "takeoff_pics":
                            gallery.clear()
                        job = nxt
                        last_meta = msg
            except queue.Empty:
                pass

            now = time.monotonic()
            frame_item = cam.newest_image()
            if now - last_health >= 0.5:
                last_health = now
                results.put({
                    "type": "health",
                    "camera": cam.ok and frame_item is not None,
                    "vision": model is not None,
                    "job": job,
                })
            if frame_item is None or frame_item[0] == last_frame:
                time.sleep(0.05)
                continue

            ts, frame = frame_item
            last_frame = ts
            if now - last_video >= 0.2:
                last_video = now
                results.put({"type": "video", "time": ts, "jpeg": encode_jpeg(frame, quality=60)})
            if job == "takeoff_pics":
                gallery.save_takeoff_pictures(float(last_meta.get("height_m", 0.0)), frame)
            elif job in ("detect", "centre") and model is not None:
                dets = find_people(frame, model, min_confidence=min_confidence)
                # The parent owns timestamped Pixhawk poses and matches in ground metres.
                results.put({"type": "people" if job == "centre" else "scan", "time": ts,
                             "detections": dets, "jpeg": encode_jpeg(frame, quality=85) if dets else None})
            elif job == "landing":
                height = float(last_meta.get("height_m", 0.0))
                offset = guide_landing(frame, height, gallery)
                if offset is not None:
                    results.put({"type": "landing_offset", "dx_px": offset[0], "dy_px": offset[1],
                                 "height_m": height, "time": ts})
            time.sleep(0.05)
    finally:
        cam.close()
