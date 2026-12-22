"""Synthetic ground-plane tests for TakeoffGallery height-ratio linking and landing guidance."""

from __future__ import annotations

import cv2
import numpy as np
import pytest

from drone import landing
from drone.landing import HEIGHT_RATIO, MAX_GUIDE_M, STOP_GUIDE_M, TakeoffGallery, guide_landing

WIDTH = 1280
HEIGHT = 720
FOCAL_PX = 1324.0
TEX_PX_PER_M = 200.0
TEX_SIZE = 3200  # 16 m x 16 m ground plane


@pytest.fixture(scope="module")
def ground_texture() -> np.ndarray:
    """Multi-scale random ground texture with unique features visible from 1 m to 15 m."""
    rng = np.random.default_rng(42)
    acc = np.zeros((TEX_SIZE, TEX_SIZE), dtype=np.float32)
    for step in (1, 2, 4, 8, 16, 32, 64):
        layer = rng.random((TEX_SIZE // step, TEX_SIZE // step), dtype=np.float32)
        acc += cv2.resize(layer, (TEX_SIZE, TEX_SIZE), interpolation=cv2.INTER_LINEAR)
    acc = (acc - acc.min()) / (acc.max() - acc.min()) * 255.0
    return cv2.cvtColor(acc.astype(np.uint8), cv2.COLOR_GRAY2BGR)


def _render_view(ground: np.ndarray, height_m: float, x_m: float, y_m: float) -> np.ndarray:
    """Render a 1280x720 nadir view of `ground` from camera pose (x_m, y_m, height_m)."""
    scale = (FOCAL_PX / height_m) / TEX_PX_PER_M
    gcx = ground.shape[1] / 2.0
    gcy = ground.shape[0] / 2.0
    mat = np.array(
        [
            [scale, 0.0, WIDTH / 2.0 - scale * (gcx + x_m * TEX_PX_PER_M)],
            [0.0, scale, HEIGHT / 2.0 - scale * (gcy + y_m * TEX_PX_PER_M)],
        ],
        dtype=np.float32,
    )
    interp = cv2.INTER_AREA if scale < 1.0 else cv2.INTER_LINEAR
    return cv2.warpAffine(ground, mat, (WIDTH, HEIGHT), flags=interp)


def _climb_heights(start: float = STOP_GUIDE_M) -> list[float]:
    heights = [start]
    while heights[-1] * HEIGHT_RATIO <= MAX_GUIDE_M:
        heights.append(heights[-1] * HEIGHT_RATIO)
    return heights


def test_ratio_save_rules(ground_texture: np.ndarray) -> None:
    img = _render_view(ground_texture, 1.0, 0.0, 0.0)
    gallery = TakeoffGallery()
    assert not gallery.save_takeoff_pictures(0.9, img)
    assert not gallery.save_takeoff_pictures(15.1, img)
    assert gallery.save_takeoff_pictures(1.0, img)
    assert not gallery.save_takeoff_pictures(1.39, img)
    assert gallery.save_takeoff_pictures(1.4, img)
    assert not gallery.save_takeoff_pictures(1.0, img)  # heights must only rise
    assert not gallery.save_takeoff_pictures(1.9, img)
    assert gallery.save_takeoff_pictures(1.96, img)
    assert [e["height_m"] for e in gallery.entries] == [1.0, 1.4, 1.96]


def test_empty_gallery_and_double_link_guard(ground_texture: np.ndarray, monkeypatch: pytest.MonkeyPatch) -> None:
    gallery = TakeoffGallery()
    gallery.link_takeoff_pictures()
    assert gallery.entries == []

    gallery.save_takeoff_pictures(2.0, _render_view(ground_texture, 2.0, 0.0, 0.0))
    gallery.save_takeoff_pictures(2.8, _render_view(ground_texture, 2.8, 0.1, 0.0))

    calls = 0
    real_compare = landing.compare

    def counting_compare(*args, **kwargs):
        nonlocal calls
        calls += 1
        return real_compare(*args, **kwargs)

    monkeypatch.setattr(landing, "compare", counting_compare)
    gallery.link_takeoff_pictures()
    assert calls == 1
    first_offsets = [list(e["offset_px"]) for e in gallery.entries]
    gallery.link_takeoff_pictures()
    assert calls == 1
    assert [e["offset_px"] for e in gallery.entries] == first_offsets

    gallery.clear()
    gallery.save_takeoff_pictures(2.0, _render_view(ground_texture, 2.0, 0.0, 0.0))
    gallery.save_takeoff_pictures(2.8, _render_view(ground_texture, 2.8, 0.0, 0.0))
    gallery.link_takeoff_pictures()
    assert calls == 2


def test_climb_slip_recovered_across_heights(ground_texture: np.ndarray) -> None:
    gallery = TakeoffGallery()
    heights = _climb_heights()
    # Slip +0.30 m east and -0.15 m north partway up the climb, then hold steady.
    for h in heights:
        x_m, y_m = (0.30, -0.15) if h >= 7.0 else (0.0, 0.0)
        assert gallery.save_takeoff_pictures(h, _render_view(ground_texture, h, x_m, y_m))
    gallery.link_takeoff_pictures()
    assert [e["height_m"] for e in gallery.entries] == heights

    assert guide_landing(_render_view(ground_texture, STOP_GUIDE_M, 0.0, 0.0), STOP_GUIDE_M, gallery) is None

    # Verify across saved and intermediate live heights (live_h != ref_h),
    # with an additional live offset so both offset scaling and live matching are exercised.
    check_heights = sorted({*heights[1:], 1.05, 1.2, 1.68, 2.35, 3.29, 4.61, 6.45, 9.04, 12.65, 13.0, 15.0})
    for live_h in check_heights:
        live_x, live_y = 0.20, 0.10
        if live_h <= 1.5:
            live_x, live_y = 0.05, -0.05
        live = _render_view(ground_texture, live_h, live_x, live_y)
        res = guide_landing(live, live_h, gallery)
        assert res is not None, f"guidance failed at {live_h:.2f} m"
        got_x_m = res[0] * live_h / FOCAL_PX
        got_y_m = res[1] * live_h / FOCAL_PX
        assert got_x_m == pytest.approx(-live_x, abs=0.06), f"x mismatch at {live_h:.2f} m"
        assert got_y_m == pytest.approx(-live_y, abs=0.06), f"y mismatch at {live_h:.2f} m"


def test_unmatchable_middle_picture_is_dropped(ground_texture: np.ndarray) -> None:
    gallery = TakeoffGallery()
    heights = [2.0, 2.8, 3.92, 5.49, 7.69, 10.77]
    blank = np.full((HEIGHT, WIDTH, 3), 128, dtype=np.uint8)
    bad_height = 5.49
    for h in heights:
        if h == bad_height:
            assert gallery.save_takeoff_pictures(h, blank)
        else:
            x_m = 0.30 if h >= 7.69 else 0.0
            assert gallery.save_takeoff_pictures(h, _render_view(ground_texture, h, x_m, 0.0))

    gallery.link_takeoff_pictures()
    kept = [e["height_m"] for e in gallery.entries]
    assert bad_height not in kept
    assert kept == [h for h in heights if h != bad_height]

    for live_h in (7.69, 10.77, 13.0):
        live_x = 0.15
        live = _render_view(ground_texture, live_h, live_x, 0.0)
        res = guide_landing(live, live_h, gallery)
        assert res is not None
        assert res[0] * live_h / FOCAL_PX == pytest.approx(-live_x, abs=0.06)
        assert res[1] * live_h / FOCAL_PX == pytest.approx(0.0, abs=0.06)


def test_large_scale_jump_drops_unmatched_frame_instead_of_zeroing(ground_texture: np.ndarray) -> None:
    gallery = TakeoffGallery()
    gallery.save_takeoff_pictures(1.1, _render_view(ground_texture, 1.1, 0.0, 0.0))
    gallery.save_takeoff_pictures(3.1, _render_view(ground_texture, 3.1, 0.30, 0.0))
    gallery.link_takeoff_pictures()
    assert [e["height_m"] for e in gallery.entries] == [1.1]
