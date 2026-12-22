"""Regression tests for false strip coverage in ScoutLogic and DroneApp._scan."""

from __future__ import annotations

import math
import time
from pathlib import Path
from typing import Any


from drone.main import DroneApp
from drone.pixhawk import Pixhawk
from drone.scout import ScoutLogic
from shared.geo import to_gps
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


def _make_scout(
    tmp_path: Path,
    strips: list[dict[str, Any]],
    *,
    strip_no: int = 1,
    strip_spacing_m: float | None = None,
) -> tuple[DroneApp, Pixhawk]:
    mission_cfg, drones = load_mission_bundle()
    mission_cfg = dict(mission_cfg)
    if strip_spacing_m is not None:
        mission_cfg["strip_spacing_m"] = strip_spacing_m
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
        "strips": strips,
        "strip_wp_index": {"1": {str(s["number"]): s["number"] * 2 for s in strips}},
        "waiting": {"1": [0.0, 0.0]},
    }
    app.mission_cfg = mission_cfg
    app.state = "Searching"
    app.logic.set_strip_list([s["number"] for s in strips], 1)
    app.logic.current_strip = strip_no
    return app, px


def _scan_point(app: DroneApp, px: Pixhawk, x: float, y: float, ts: float) -> None:
    px.status["lat"], px.status["lon"] = to_gps(x, y, ORIGIN)
    px._record_pose(ts)
    app._scan({"time": ts, "frame_size": (1280, 720), "detections": [], "jpeg": b"jpg"})


def test_frames_100m_aside_give_zero_coverage(tmp_path: Path) -> None:
    strip = {"number": 1, "start": [0.0, 0.0], "end": [100.0, 0.0]}
    app, px = _make_scout(tmp_path, [strip], strip_no=1)

    for i in range(21):
        _scan_point(app, px, i * 5.0, 100.0, 100.0 + i)

    assert app.logic.strip_progress(50.0, 100.0, strip) is None
    assert app.logic.strip_was_covered(1) == (False, 0)
    assert app.logic.finish_strip(1) == {"type": "strip_result", "strip": 1, "covered": False, "percent": 0}


def test_transit_alongside_and_past_ends_give_zero_coverage(tmp_path: Path) -> None:
    strip = {"number": 1, "start": [0.0, 0.0], "end": [100.0, 0.0]}
    app, px = _make_scout(tmp_path, [strip], strip_no=1, strip_spacing_m=19.0)

    ts = 100.0
    # Parallel transit just outside half the strip spacing (9.5 m).
    for i in range(21):
        _scan_point(app, px, i * 5.0, 10.0, ts)
        ts += 1.0
    # Colinear approach before start and overshoot past end.
    for x in (-40.0, -20.0, -1.0, 101.0, 120.0, 140.0):
        _scan_point(app, px, x, 0.0, ts)
        ts += 1.0

    assert app.logic.strip_was_covered(1) == (False, 0)


def test_normal_pass_with_sideways_error_covers_strip(tmp_path: Path) -> None:
    strip = {"number": 1, "start": [10.0, 20.0], "end": [130.0, 70.0]}
    dx, dy = strip["end"][0] - strip["start"][0], strip["end"][1] - strip["start"][1]
    length = math.hypot(dx, dy)
    nx, ny = -dy / length, dx / length
    app, px = _make_scout(tmp_path, [strip], strip_no=1, strip_spacing_m=19.0)

    for i in range(41):
        t = i / 40.0
        x = strip["start"][0] + t * dx + 2.0 * nx
        y = strip["start"][1] + t * dy + 2.0 * ny
        _scan_point(app, px, x, y, 100.0 + i)

    assert app.logic.strip_was_covered(1) == (True, 100)


def test_strip_spacing_from_mission_cfg_controls_half_width(tmp_path: Path) -> None:
    strip = {"number": 1, "start": [0.0, 0.0], "end": [100.0, 0.0]}
    app, px = _make_scout(tmp_path, [strip], strip_no=1, strip_spacing_m=10.0)

    _scan_point(app, px, 25.0, 6.0, 100.0)
    assert app.logic.strip_was_covered(1) == (False, 0)

    _scan_point(app, px, 25.0, 4.0, 101.0)
    assert app.logic.strip_was_covered(1) == (False, 10)


def test_real_gap_after_transit_to_start_is_not_covered(tmp_path: Path) -> None:
    # Helper-style transit from the opposite end (190.9, 239) to strip 2's start (-190.9, -1),
    # matching the reference plan's cross-field jump, followed by camera off for half of strip 2.
    strip = {"number": 2, "start": [-190.9, -1.0], "end": [-190.9, 239.0]}
    app, px = _make_scout(tmp_path, [strip], strip_no=2, strip_spacing_m=19.0)

    ts = 100.0
    for i in range(41):
        t = i / 40.0
        _scan_point(app, px, 190.9 + t * (-381.8), 239.0 + t * (-240.0), ts)
        ts += 1.0
    # Camera off for first half [0, 120 m); camera on for second half [120, 240 m].
    for i in range(21):
        y = 119.0 + i * 6.0
        _scan_point(app, px, -190.9, y, ts)
        ts += 1.0

    covered, pct = app.logic.strip_was_covered(2)
    assert covered is False
    assert pct == 50  # transit stays outside (last step is -0.37 nm before start via GPS); second half covers 5..9


def test_zero_length_strip_does_not_crash_or_record() -> None:
    scout = ScoutLogic("1")
    strip = {"number": 1, "start": [10.0, 20.0], "end": [10.0, 20.0]}

    assert scout.strip_progress(10.0, 20.0, strip) is None
    assert scout.strip_progress(100.0, 200.0, strip) is None
    assert scout.strip_was_covered(1) == (False, 0)


def test_progress_one_counts_last_slice_and_out_of_range_ignored() -> None:
    scout = ScoutLogic("1")
    for p in (-0.5, 1.5, float("nan")):
        scout.record_frame_on_strip(1, p)
    assert scout.strip_was_covered(1) == (False, 0)

    scout.record_frame_on_strip(1, 1.0)
    assert scout._seen_slices[1] == {9}

    # Exact endpoints across diagonal angles must still return 1.0 (no hypot overshoot).
    for angle in range(360):
        rad = math.radians(angle)
        sx, sy = 12.34, -56.78
        ex, ey = sx + 123.45 * math.cos(rad), sy + 123.45 * math.sin(rad)
        s = {"start": [sx, sy], "end": [ex, ey]}
        assert scout.strip_progress(ex, ey, s) == 1.0
        assert scout.strip_progress(sx, sy, s) == 0.0
