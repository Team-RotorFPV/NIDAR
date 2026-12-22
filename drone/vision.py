"""Separate vision process: owns the camera, YOLO detector, and takeoff reference gallery."""

from __future__ import annotations

import math
import os
import queue
import time
from typing import Any

from drone.camera import Camera
from drone.detector import find_people, load_detector
from drone.landing import TakeoffGallery, guide_landing
from drone.wifi_sender import encode_jpeg

VALID_JOBS = ("idle", "takeoff_pics", "detect", "centre", "landing")
IDLE_POLL_S = 0.01
CENTRE_IMGSZ = 256  # longest side, 256 x 160 for our camera (133 ms on UNO Q with the ncnn model of that size)


def frame_size_ok(frame_size: tuple[int, int] | list[int] | None, camera_cfg: dict[str, Any]) -> bool:
    """True when frame size is omitted or matches camera_cfg width x height."""
    return frame_size is None or (int(frame_size[0]), int(frame_size[1])) == (
        camera_cfg["width"],
        camera_cfg["height"],
    )


def _centre_people(frame: Any, model: Any, confidence: float, imgsz: int, height: float) -> list[dict[str, Any]]:
    """Keep near-ground bodies at aerial scale and map boxes back to the camera."""
    h, w = frame.shape[:2]
    # An ncnn model has one fixed input size, so ask for exactly that. A .pt model takes any size.
    bw = 32 * math.ceil(imgsz * w / max(h, w) / 32)
    bh = 32 * math.ceil(imgsz * h / max(h, w) / 32)
    if not 0 < height < 16:
        return find_people(frame, model, min_confidence=confidence, imgsz=(bh, bw))
    import cv2

    scale = imgsz / max(h, w) * height / 16
    rw, rh = max(1, round(w * scale)), max(1, round(h * scale))
    left, top = (bw - rw) // 2, (bh - rh) // 2
    small = cv2.resize(frame, (rw, rh), interpolation=cv2.INTER_AREA)
    padded = cv2.copyMakeBorder(small, top, bh-rh-top, left, bw-rw-left, cv2.BORDER_CONSTANT, value=(114, 114, 114))
    people = []
    for det in find_people(padded, model, min_confidence=confidence, imgsz=(bh, bw)):
        if not (left <= det["px"] < left + rw and top <= det["py"] < top + rh):
            continue
        x1, y1, x2, y2 = det["box"]
        people.append({
            **det, "px": (det["px"] - left) * w / rw, "py": (det["py"] - top) * h / rh,
            "box": [max(0, (x1-left)*w/rw), max(0, (y1-top)*h/rh),
                    min(w, (x2-left)*w/rw), min(h, (y2-top)*h/rh)],
        })
    return people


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
    # ncnn ignores OMP_NUM_THREADS and used all four cores, which can brown out a Pi 5 on a 3 A supply.
    cores = int(os.environ.get("OMP_NUM_THREADS", 0))
    if cores and hasattr(os, "sched_setaffinity"):  # Linux only
        os.sched_setaffinity(0, sorted(os.sched_getaffinity(0))[-cores:])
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
            frame_ok = frame_item is not None and frame_size_ok(
                (frame_item[1].shape[1], frame_item[1].shape[0]), camera_cfg
            )
            if now - last_health >= 0.5:
                last_health = now
                results.put({
                    "type": "health",
                    "camera": cam.ok and frame_ok,
                    "vision": model is not None,
                    "job": job,
                })
            if frame_item is None or frame_item[0] == last_frame:
                time.sleep(IDLE_POLL_S)
                continue

            ts, frame = frame_item
            last_frame = ts
            # Run detection before video JPEG encoding so encoding never eats into frame freshness.
            if job == "takeoff_pics" and frame_ok:
                gallery.save_takeoff_pictures(float(last_meta.get("height_m", 0.0)), frame)
            elif job in ("detect", "centre") and model is not None:
                imgsz = int(last_meta.get("imgsz", CENTRE_IMGSZ)) if job == "centre" else last_meta.get("imgsz")
                t0 = time.monotonic()
                if job == "centre":
                    dets = _centre_people(frame, model, min_confidence, imgsz, last_meta.get("height_m", 0))
                else:
                    dets = find_people(frame, model, min_confidence=min_confidence)
                infer_s = time.monotonic() - t0
                h, w = frame.shape[:2]
                # The parent owns timestamped Pixhawk poses and matches in ground metres.
                results.put({
                    "type": "people" if job == "centre" else "scan",
                    "time": ts,
                    "detections": dets,
                    "infer_s": infer_s,
                    "imgsz": imgsz,
                    "frame_size": (int(w), int(h)),
                    "jpeg": encode_jpeg(frame, quality=85) if job == "detect" and dets else None,
                })
            elif job == "landing" and frame_ok:
                height = float(last_meta.get("height_m", 0.0))
                offset = guide_landing(frame, height, gallery)
                if offset is not None:
                    results.put({"type": "landing_offset", "dx_px": offset[0], "dy_px": offset[1],
                                 "height_m": height, "time": ts})
            if now - last_video >= 0.2:
                last_video = now
                results.put({"type": "video", "time": ts, "jpeg": encode_jpeg(frame, quality=60)})
    finally:
        cam.close()
