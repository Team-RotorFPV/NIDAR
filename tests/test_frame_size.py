"""Regression tests for rejecting camera frames whose size differs from config."""

from __future__ import annotations

import queue
import threading
import time
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from drone import vision
from drone.main import DroneApp
from drone.pixhawk import Pixhawk
from shared.settings import load_mission_bundle

ORIGIN = [-35.363261, 149.165230]


class _FakeMav:
    def heartbeat_send(self, *args: Any) -> None:
        pass

    def command_long_send(self, *args: Any) -> None:
        pass


class _FakeConn:
    def __init__(self) -> None:
        self.mav = _FakeMav()

    def close(self) -> None:
        pass


def _make_scout(tmp_path: Path) -> tuple[DroneApp, Pixhawk]:
    mission_cfg, drones = load_mission_bundle()
    px = Pixhawk(_FakeConn(), drone_sysid=1, pi_sysid=201, origin=ORIGIN)
    px.status.update(
        heartbeat_at=time.time(),
        armed=True,
        mode="AUTO",
        gps_fix=3,
        lat=ORIGIN[0],
        lon=ORIGIN[1],
        height=30.0,
        heading=0.0,
        roll=0.0,
        pitch=0.0,
        battery=90,
        mission_seq=0,
        clock_offset=0.0,
    )
    app = DroneApp("1", drones["1"], mission_cfg, tmp_path / "d1", px)
    app.setup = {
        "checksum": "test",
        "origin": list(ORIGIN),
        "settings": mission_cfg,
        "drones": drones,
        "strips": [{"number": 1, "start": [0.0, 0.0], "end": [100.0, 0.0]}],
        "strip_wp_index": {"1": {"1": 1}},
        "waiting": {"1": [0.0, 0.0]},
    }
    app.mission_cfg = mission_cfg
    app.state = "Searching"
    app.logic.set_strip_list([1], 1)
    app.logic.current_strip = 1
    return app, px


def _run_vision_for_frame(
    monkeypatch: pytest.MonkeyPatch,
    frame_shape: tuple[int, int],
    job_msg: dict[str, Any],
) -> tuple[dict[str, Any], list[dict[str, Any]]]:
    h, w = frame_shape
    ts = time.time()
    events: queue.Queue[dict[str, Any]] = queue.Queue()
    jobs: queue.Queue[dict[str, Any] | None] = queue.Queue()
    jobs.put(job_msg)

    class _FakeCam:
        ok = True

        def __init__(self, source: Any = 0, width: int = 1280, height: int = 720) -> None:
            self._frame = (ts, np.zeros((h, w, 3), np.uint8))

        def start(self) -> None:
            pass

        def newest_image(self) -> tuple[float, np.ndarray]:
            return self._frame

        def close(self) -> None:
            pass

    monkeypatch.setattr(vision, "Camera", _FakeCam)
    monkeypatch.setattr(vision, "encode_jpeg", lambda frame, quality=75: b"jpg")

    t = threading.Thread(
        target=vision.run_vision,
        args=({"width": 1280, "height": 720}, None, 0.25, jobs, events, 0, lambda _: None),
        daemon=True,
    )
    t.start()
    health_ev: dict[str, Any] | None = None
    seen: list[dict[str, Any]] = []
    got_video = False
    deadline = time.monotonic() + 2.0
    try:
        while time.monotonic() < deadline and (health_ev is None or not got_video):
            try:
                ev = events.get(timeout=0.1)
            except queue.Empty:
                continue
            seen.append(ev)
            if ev["type"] == "health":
                health_ev = ev
            elif ev["type"] == "video" and ev["time"] == ts:
                got_video = True
    finally:
        jobs.put(None)
        t.join(timeout=2.0)

    assert health_ev is not None
    assert got_video
    return health_ev, seen


def test_scout_scan_rejects_wrong_frame_size_before_coverage_and_reporting(tmp_path: Path) -> None:
    app, px = _make_scout(tmp_path)
    det = {"px": 320.0, "py": 240.0, "confidence": 0.9}

    for i in range(2):
        ts = 100.0 + i
        px._record_pose(ts)
        app._scan({"time": ts, "frame_size": (640, 480), "detections": [dict(det)], "jpeg": b"jpg"})

    assert app.logic.strip_was_covered(1) == (False, 0)
    assert [m for m in app.radio.links.waiting().values() if m["type"] == "person"] == []

    # Matching frame size still records coverage and reports the person.
    for i in range(2):
        ts = 102.0 + i
        px._record_pose(ts)
        app._scan({"time": ts, "frame_size": (1280, 720), "detections": [dict(det)], "jpeg": b"jpg"})

    assert app.logic.strip_was_covered(1) == (False, 10)
    assert len([m for m in app.radio.links.waiting().values() if m["type"] == "person"]) == 1

    # Omitted frame_size keeps the existing None tolerance.
    ts = 104.0
    px.status["lon"] = ORIGIN[1] + 0.0002
    px._record_pose(ts)
    app._scan({"time": ts, "detections": [dict(det)], "jpeg": b"jpg"})
    assert app.logic.strip_was_covered(1)[1] == 20


def test_run_vision_health_camera_flag_checks_frame_size(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    bad_health, _ = _run_vision_for_frame(monkeypatch, (480, 640), {"job": "idle", "height_m": 0.0})
    assert bad_health["camera"] is False

    app, px = _make_scout(tmp_path)
    px.status["armed"] = False
    app._vision_results = queue.SimpleQueue()
    app.health.update(camera=True, vision=True)
    app._vision_results.put(bad_health)
    app._drain_vision(time.monotonic())
    assert app.health["camera"] is False
    assert app._ready_reason() == "camera not working"

    good_health, _ = _run_vision_for_frame(monkeypatch, (720, 1280), {"job": "idle", "height_m": 0.0})
    assert good_health["camera"] is True


def test_run_vision_skips_wrong_size_frames_in_takeoff_and_landing(monkeypatch: pytest.MonkeyPatch) -> None:
    saved: list[tuple[float, tuple[int, int]]] = []
    guided: list[tuple[float, tuple[int, int]]] = []

    class _SpyGallery:
        def clear(self) -> None:
            pass

        def save_takeoff_pictures(self, height_m: float, image: np.ndarray) -> bool:
            saved.append((height_m, (image.shape[1], image.shape[0])))
            return True

        def link_takeoff_pictures(self) -> None:
            pass

    def _spy_guide(frame: np.ndarray, height_m: float, gallery: Any) -> tuple[float, float]:
        guided.append((height_m, (frame.shape[1], frame.shape[0])))
        return (5.0, -3.0)

    monkeypatch.setattr(vision, "TakeoffGallery", _SpyGallery)
    monkeypatch.setattr(vision, "guide_landing", _spy_guide)

    _, bad_takeoff_evs = _run_vision_for_frame(monkeypatch, (480, 640), {"job": "takeoff_pics", "height_m": 4.0})
    assert saved == []
    assert bad_takeoff_evs

    _, good_takeoff_evs = _run_vision_for_frame(monkeypatch, (720, 1280), {"job": "takeoff_pics", "height_m": 4.0})
    assert saved == [(4.0, (1280, 720))]
    assert good_takeoff_evs

    _, bad_land_evs = _run_vision_for_frame(monkeypatch, (480, 640), {"job": "landing", "height_m": 4.0})
    assert guided == []
    assert not any(ev["type"] == "landing_offset" for ev in bad_land_evs)

    _, good_land_evs = _run_vision_for_frame(monkeypatch, (720, 1280), {"job": "landing", "height_m": 4.0})
    assert guided == [(4.0, (1280, 720))]
    assert any(ev["type"] == "landing_offset" for ev in good_land_evs)
