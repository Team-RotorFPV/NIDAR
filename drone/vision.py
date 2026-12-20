"""Separate vision process: owns the camera, YOLO detector, and takeoff reference gallery."""

from __future__ import annotations

import queue
import time
from typing import Any

from drone.camera import Camera
from drone.detector import SeenTwice, find_people, load_detector
from drone.landing import TakeoffGallery, compare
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
    tracker = SeenTwice()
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
                    "camera": cam.ok,
                    "vision": model is not None,
                    "job": job,
                })
            if frame_item is None:
                time.sleep(0.05)
                continue

            ts, frame = frame_item
            if now - last_video >= 0.2:
                last_video = now
                results.put({"type": "video", "jpeg": encode_jpeg(frame, quality=60)})
            if job == "takeoff_pics":
                gallery.save_takeoff_pictures(float(last_meta.get("height_m", 0.0)), frame)
            elif job in ("detect", "centre") and model is not None:
                dets = find_people(frame, model, min_confidence=min_confidence)
                if job == "centre":
                    results.put({"type": "people", "time": ts, "detections": dets})
                elif dets:
                    cx, cy = camera_cfg["width"] / 2.0, camera_cfg["height"] / 2.0
                    for d in dets:
                        d["center_dist"] = ((d["px"] - cx) ** 2 + (d["py"] - cy) ** 2) ** 0.5
                    for ev in tracker.update(dets, ts):
                        results.put({
                            "type": "sighting", "time": ts, "kind": ev["kind"],
                            "track": ev["track"], "det": ev["det"], "jpeg": encode_jpeg(frame, quality=85),
                        })
            elif job == "landing":
                height_m = float(last_meta.get("height_m", 0.0))
                ref = gallery.pick_picture(height_m)
                if ref is not None:
                    res = compare(frame, ref["image"])
                    if res["ok"]:
                        results.put({
                            "type": "landing_offset",
                            "dx_px": res["dx_px"] + ref["offset_px"][0],
                            "dy_px": res["dy_px"] + ref["offset_px"][1],
                            "height_m": height_m,
                        })
            time.sleep(0.05)
    finally:
        cam.close()
