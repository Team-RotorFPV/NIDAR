"""High-resolution procedural PBR texture generator for NIDAR staging assets.

All non-mannequin textures are verified to contain ZERO magenta pixels in the mannequin colour band (OpenCV HSV 140..160, S>=120, V>=60), using a wider
safety guard margin (H 134..166, S>=80, V>=35).
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Tuple

import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.ndimage import gaussian_filter


# ---------------------------------------------------------------------------
# Color / Font / Noise utilities
# ---------------------------------------------------------------------------

def load_font(size: int, bold: bool = True) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    candidates = [
        "C:/Windows/Fonts/arialbd.ttf" if bold else "C:/Windows/Fonts/arial.ttf",
        "C:/Windows/Fonts/segoeuib.ttf" if bold else "C:/Windows/Fonts/segoeui.ttf",
        "C:/Windows/Fonts/consolab.ttf" if bold else "C:/Windows/Fonts/consola.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf" if bold else "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
    ]
    for path in candidates:
        if Path(path).exists():
            try:
                return ImageFont.truetype(path, size=size)
            except Exception:
                continue
    return ImageFont.load_default()


def rgb_to_opencv_hsv(rgb: np.ndarray) -> np.ndarray:
    """Convert uint8/float RGB image (0..255) to OpenCV HSV scale (H:0..179, S:0..255, V:0..255)."""
    arr = rgb.astype(np.float32) / 255.0
    r, g, b = arr[..., 0], arr[..., 1], arr[..., 2]
    mx = np.maximum(np.maximum(r, g), b)
    mn = np.minimum(np.minimum(r, g), b)
    diff = mx - mn
    h = np.zeros_like(mx)
    nz = diff > 1e-6
    rm = nz & (mx == r)
    gm = nz & (mx == g)
    bm = nz & (mx == b)
    h[rm] = (60.0 * ((g[rm] - b[rm]) / diff[rm])) % 360.0
    h[gm] = 60.0 * ((b[gm] - r[gm]) / diff[gm] + 2.0)
    h[bm] = 60.0 * ((r[bm] - g[bm]) / diff[bm] + 4.0)
    s = np.where(mx > 1e-6, diff / np.maximum(mx, 1e-6), 0.0)
    v = mx
    out = np.stack([h * 0.5, s * 255.0, v * 255.0], axis=-1)
    return out


def check_no_magenta(arr: np.ndarray, label: str) -> None:
    hsv = rgb_to_opencv_hsv(arr[..., :3])
    mask = (hsv[..., 0] >= 134.0) & (hsv[..., 0] <= 166.0) & (hsv[..., 1] >= 80.0) & (hsv[..., 2] >= 35.0)
    count = int(mask.sum())
    if count > 0:
        raise ValueError(f"Non-mannequin texture '{label}' contains {count} magenta-guard pixels!")


def fbm_noise(h: int, w: int, seed: int, octaves: Tuple[Tuple[float, float], ...], tileable: bool = True) -> np.ndarray:
    """Multi-octave Gaussian-filtered noise normalized to [0, 1]."""
    rng = np.random.default_rng(seed)
    acc = np.zeros((h, w), dtype=np.float32)
    amp_sum = 0.0
    mode = "wrap" if tileable else "reflect"
    for sigma, amp in octaves:
        n = rng.standard_normal((h, w)).astype(np.float32)
        layer = gaussian_filter(n, sigma=sigma, mode=mode)
        std = float(layer.std())
        if std > 1e-6:
            layer /= std
        acc += layer * amp
        amp_sum += amp
    acc /= max(amp_sum, 1e-6)
    lo, hi = np.percentile(acc, [1.0, 99.0])
    return np.clip((acc - lo) / max(hi - lo, 1e-6), 0.0, 1.0)


def fabric_weave(h: int, w: int, period: int = 8, seed: int = 1, strength: float = 1.0) -> np.ndarray:
    """Generate crisp plain/ripstop weave height field in [0, 1]."""
    yy, xx = np.mgrid[0:h, 0:w]
    warp = np.sin(2.0 * math.pi * xx / period) * 0.5 + 0.5
    weft = np.sin(2.0 * math.pi * yy / period) * 0.5 + 0.5
    checker = ((xx // max(period // 2, 1)) + (yy // max(period // 2, 1))) % 2
    weave = np.where(checker == 0, warp * 0.8 + weft * 0.2, weft * 0.8 + warp * 0.2)
    # Subtle ripstop grid
    rip = ((xx % (period * 6) < 2) | (yy % (period * 6) < 2)).astype(np.float32) * 0.22
    micro = fbm_noise(h, w, seed=seed, octaves=((1.5, 0.4), (5.0, 0.6)))
    return np.clip(0.5 + (weave - 0.5) * 0.55 * strength + rip * strength + (micro - 0.5) * 0.22, 0.0, 1.0)


def save_rgb(arr: np.ndarray, path: Path, allow_magenta: bool = False) -> None:
    arr_u8 = np.clip(arr, 0, 255).astype(np.uint8)
    if not allow_magenta:
        check_no_magenta(arr_u8, path.name)
    path.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(arr_u8, mode="RGB").save(path, optimize=True)


def save_gray(arr: np.ndarray, path: Path) -> None:
    arr_u8 = np.clip(arr, 0, 255).astype(np.uint8)
    path.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(arr_u8, mode="L").save(path, optimize=True)


def height_to_normal(height: np.ndarray, strength: float = 2.0, wrap: bool = True) -> np.ndarray:
    """Convert normalized [0,1] heightmap to OpenGL tangent-space RGB normal map."""
    h = height.astype(np.float32)
    if wrap:
        dx = (np.roll(h, -1, axis=1) - np.roll(h, 1, axis=1)) * 0.5 * strength
        dy = (np.roll(h, -1, axis=0) - np.roll(h, 1, axis=0)) * 0.5 * strength
    else:
        dx = np.gradient(h, axis=1) * strength
        dy = np.gradient(h, axis=0) * strength
    nx = -dx
    ny = dy  # OpenGL +Y up normal convention matches Gazebo Harmonic
    nz = np.ones_like(h)
    norm = np.sqrt(nx * nx + ny * ny + nz * nz)
    rgb = np.stack([(nx / norm) * 0.5 + 0.5, (ny / norm) * 0.5 + 0.5, (nz / norm) * 0.5 + 0.5], axis=-1)
    return np.clip(rgb * 255.0, 0, 255).astype(np.uint8)


def save_normal_from_height(height: np.ndarray, path: Path, strength: float = 2.0, wrap: bool = True) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    n_rgb = height_to_normal(height, strength=strength, wrap=wrap)
    Image.fromarray(n_rgb, mode="RGB").save(path, optimize=True)


# ---------------------------------------------------------------------------
# UI / Drawing helper
# ---------------------------------------------------------------------------

def _draw_dashed_rect(draw: ImageDraw.ImageDraw, box, color, width=6, dash=28, gap=18) -> None:
    x0, y0, x1, y1 = box
    def line_dashed(p0, p1):
        dx, dy = p1[0] - p0[0], p1[1] - p0[1]
        length = math.hypot(dx, dy)
        steps = max(1, int(length / (dash + gap)))
        for i in range(steps + 1):
            t0 = min(1.0, (i * (dash + gap)) / length)
            t1 = min(1.0, (i * (dash + gap) + dash) / length)
            if t1 > t0:
                draw.line(
                    (p0[0] + dx * t0, p0[1] + dy * t0, p0[0] + dx * t1, p0[1] + dy * t1),
                    fill=color,
                    width=width,
                )
    line_dashed((x0, y0), (x1, y0))
    line_dashed((x1, y0), (x1, y1))
    line_dashed((x1, y1), (x0, y1))
    line_dashed((x0, y1), (x0, y0))


# ---------------------------------------------------------------------------
# Magenta Rescue Garment Textures
# ---------------------------------------------------------------------------

def _enforce_magenta_hsv(arr: np.ndarray, min_v: float = 135.0) -> np.ndarray:
    """Guarantee every pixel stays squarely inside OpenCV HSV (144..154, 185..255, min_v..255)."""
    # Compute base luminance preserving readable weave/seam shading while staying pure cool-magenta.
    arr_f = np.clip(arr.astype(np.float32), 0.0, 255.0)
    lum = np.maximum(arr_f[..., 0], arr_f[..., 2])
    lum = np.clip(lum, min_v, 246.0)
    # Ratio B slightly > R so under warm late-morning sunlight (R>B), H lands right on ~150!
    r = lum * 0.935
    g = np.clip(arr_f[..., 1], 4.0, 24.0)
    b = lum * 1.000
    out = np.stack([r, g, b], axis=-1)
    hsv = rgb_to_opencv_hsv(out)
    assert np.all((hsv[..., 0] >= 143.0) & (hsv[..., 0] <= 155.0)), f"Bad H: {hsv[...,0].min()}..{hsv[...,0].max()}"
    assert np.all(hsv[..., 1] >= 180.0), f"Bad S min: {hsv[...,1].min()}"
    assert np.all(hsv[..., 2] >= min_v - 1.0), f"Bad V min: {hsv[...,2].min()}"
    return out


def generate_magenta_fabrics(out_dir: Path) -> None:
    size = 512
    specs = [
        ("magenta_jacket", 7, 1.0, True, False, 11),
        ("magenta_fleece", 4, 1.3, False, False, 12),
        ("magenta_hoodie", 6, 0.9, False, True, 13),
        ("magenta_windbreaker", 5, 0.75, True, False, 14),
        ("magenta_jersey", 5, 0.95, False, False, 15),
    ]
    for name, period, strength, has_zipper, has_kangaroo, seed in specs:
        weave = fabric_weave(size, size, period=period, seed=seed, strength=strength)
        folds = fbm_noise(size, size, seed=seed + 50, octaves=((48.0, 0.55), (16.0, 0.30), (5.0, 0.15)), tileable=True)
        # Soft shade range: readable fabric texture & wrinkles while bright enough in deep shadow!
        val = 192.0 + (folds - 0.5) * 64.0 + (weave - 0.5) * 28.0
        # Subtle woven seam/panel lines (dark magenta, NOT grey/black so blob never splits!)
        yy, xx = np.mgrid[0:size, 0:size]
        if has_zipper:
            # Narrow subtle seam line down center
            zip_m = np.abs(xx - size // 2) <= 2
            val = np.where(zip_m, val - 26.0, val)
            stitch_m = ((np.abs(xx - size // 2) == 6) & ((yy % 12) < 6))
            val = np.where(stitch_m, val - 16.0, val)
        if has_kangaroo:
            p_edge = ((yy > int(size * 0.60)) & (yy < int(size * 0.80)) & ((np.abs(xx - size // 2) == 90) | (yy == int(size * 0.61))))
            val = np.where(p_edge, val - 22.0, val)
        # Subtle horizontal yoke seam
        yoke_m = np.abs(yy - int(size * 0.24)) <= 1
        val = np.where(yoke_m, val - 18.0, val)

        rgb = np.stack([val * 0.935, np.full_like(val, 14.0 + (weave - 0.5) * 6.0), val], axis=-1)
        rgb = _enforce_magenta_hsv(rgb, min_v=142.0)
        save_rgb(rgb, out_dir / f"{name}_albedo.png", allow_magenta=True)

        # Normal map adds physical fabric readability in late-morning sun!
        h_field = weave * 0.58 + folds * 0.42
        if has_zipper:
            h_field = np.where(np.abs(xx - size // 2) <= 2, h_field - 0.35, h_field)
        save_normal_from_height(h_field, out_dir / f"{name}_normal.png", strength=1.7 if "fleece" in name else 1.25, wrap=True)
        rough_base = 0.93 if "fleece" in name else (0.76 if "windbreaker" in name else 0.88)
        rough = np.clip(rough_base + (weave - 0.5) * 0.08 + (folds - 0.5) * 0.06, 0.68, 0.98)
        save_gray(rough * 255.0, out_dir / f"{name}_roughness.png")


# ---------------------------------------------------------------------------
# Clothing / Canopy / Field Material Tileables
# ---------------------------------------------------------------------------

def _make_fabric_tile(out_dir: Path, name: str, base_rgb: Tuple[int, int, int], period: int, seed: int, rough_base: float, normal_str: float = 1.4, weather: float = 0.14) -> None:
    size = 512
    weave = fabric_weave(size, size, period=period, seed=seed, strength=1.0)
    grime = fbm_noise(size, size, seed=seed + 31, octaves=((52.0, 0.55), (14.0, 0.30), (3.5, 0.15)), tileable=True)
    arr = np.zeros((size, size, 3), dtype=np.float32)
    b = np.array(base_rgb, dtype=np.float32)
    arr[...] = b[None, None, :] + (weave[..., None] - 0.5) * 20.0 + (grime[..., None] - 0.5) * 24.0 * (1.0 + weather * 2.0)
    # Faint warm dust lift
    dust = np.array([154.0, 140.0, 114.0], dtype=np.float32)
    d_m = np.clip((grime - 0.58) * weather * 1.4, 0.0, 0.25)
    arr = arr * (1.0 - d_m[..., None]) + dust * d_m[..., None]
    save_rgb(arr, out_dir / f"{name}_albedo.png")
    save_normal_from_height(weave * 0.72 + grime * 0.28, out_dir / f"{name}_normal.png", strength=normal_str, wrap=True)
    rough = np.clip(rough_base + (grime - 0.5) * 0.14 + (weave - 0.5) * 0.06, 0.35, 0.98)
    save_gray(rough * 255.0, out_dir / f"{name}_roughness.png")


def _make_canopy_tile(out_dir: Path, name: str, base_rgb: Tuple[int, int, int], trim_rgb: Tuple[int, int, int], seed: int) -> None:
    size = 1024
    weave = fabric_weave(size, size, period=6, seed=seed, strength=0.9)
    streaks = fbm_noise(size, size, seed=seed + 41, octaves=((80.0, 0.5), (22.0, 0.3), (5.0, 0.2)), tileable=False)
    # Rain streak vertical variation
    yy, xx = np.mgrid[0:size, 0:size]
    rain = fbm_noise(size, size, seed=seed + 71, octaves=((24.0, 0.6), (6.0, 0.4)), tileable=False)
    rain = gaussian_filter(rain, sigma=(26.0, 1.8), mode="reflect")
    arr = np.zeros((size, size, 3), dtype=np.float32)
    b = np.array(base_rgb, dtype=np.float32)
    arr[...] = b[None, None, :] + (weave[..., None] - 0.5) * 16.0 + (streaks[..., None] - 0.5) * 26.0
    arr *= (0.92 + 0.16 * rain[..., None])

    # Stitched panel seams crossing the canvas roof
    seam_m = (np.abs(xx - size // 2) < 3) | (np.abs(yy - size // 2) < 3)
    arr = np.where(seam_m[..., None], arr * 0.80, arr)

    # Subtle weathered edge border trim / valance accent near UV borders
    edge_d = np.minimum(np.minimum(xx, size - 1 - xx), np.minimum(yy, size - 1 - yy))
    trim_m = edge_d < 36
    trim_c = np.array(trim_rgb, dtype=np.float32)
    arr = np.where(trim_m[..., None], trim_c[None, None, :] + (weave[..., None] - 0.5) * 12.0, arr)

    # Dust darkening near very bottom valance edge
    dust_b = np.clip((58 - edge_d) / 58.0, 0.0, 1.0) * 0.24
    arr = arr * (1.0 - dust_b[..., None]) + np.array([138.0, 126.0, 102.0]) * dust_b[..., None]

    save_rgb(arr, out_dir / f"{name}_albedo.png")
    h = weave * 0.65 + streaks * 0.25 - seam_m.astype(np.float32) * 0.35
    save_normal_from_height(h, out_dir / f"{name}_normal.png", strength=1.5, wrap=False)
    rough = np.clip(0.84 + (streaks - 0.5) * 0.12 - rain * 0.08, 0.64, 0.97)
    save_gray(rough * 255.0, out_dir / f"{name}_roughness.png")


def generate_materials(out_dir: Path) -> None:
    # Pants / utility fabrics
    _make_fabric_tile(out_dir, "pants_olive", (84, 92, 66), 6, 201, 0.90, 1.5, 0.18)
    _make_fabric_tile(out_dir, "pants_denim", (60, 82, 112), 5, 202, 0.88, 1.6, 0.14)
    _make_fabric_tile(out_dir, "pants_khaki", (148, 134, 102), 6, 203, 0.89, 1.4, 0.20)
    _make_fabric_tile(out_dir, "pants_charcoal", (62, 66, 70), 6, 204, 0.89, 1.4, 0.16)
    _make_fabric_tile(out_dir, "pants_navy", (48, 60, 82), 6, 205, 0.89, 1.4, 0.15)
    _make_fabric_tile(out_dir, "pants_brown", (102, 82, 62), 6, 206, 0.90, 1.5, 0.19)

    # Canopy canvas variants — tuned for Gazebo Harmonic ogre2 sRGB->linear daylight
    # (avoids featureless near-black tents in shaded views; distinct, natural sun-washed colors)
    _make_canopy_tile(out_dir, "canopy_gcs", (104, 146, 188), (192, 198, 206), 301)      # Weathered steel-blue
    _make_canopy_tile(out_dir, "canopy_jury", (228, 214, 184), (148, 132, 104), 302)     # Warm sand / cream-tan
    _make_canopy_tile(out_dir, "canopy_equip", (134, 150, 114), (178, 170, 144), 303)    # Sun-washed sage olive
    _make_canopy_tile(out_dir, "canopy_firstaid", (236, 234, 228), (178, 86, 68), 304)   # Off-white + terracotta trim

    # Camp chair canvas (lifted slightly so shaded seating reads cleanly in ogre2)
    _make_fabric_tile(out_dir, "chair_olive", (118, 128, 96), 7, 311, 0.88, 1.4, 0.16)
    _make_fabric_tile(out_dir, "chair_navy", (92, 116, 152), 7, 312, 0.88, 1.4, 0.14)
    _make_fabric_tile(out_dir, "chair_charcoal", (108, 112, 118), 7, 313, 0.88, 1.4, 0.15)

    # Groundsheet ribbed tarp under canopies
    _make_fabric_tile(out_dir, "tarp_ground", (104, 108, 98), 4, 321, 0.84, 1.8, 0.28)

    # Blow-molded HDPE folding tabletop
    size = 512
    peb = fbm_noise(size, size, seed=331, octaves=((1.2, 0.55), (4.0, 0.30), (24.0, 0.15)), tileable=True)
    hdpe = np.zeros((size, size, 3), dtype=np.float32)
    hdpe[..., 0] = 204.0 + (peb - 0.5) * 20.0
    hdpe[..., 1] = 200.0 + (peb - 0.5) * 20.0
    hdpe[..., 2] = 190.0 + (peb - 0.5) * 18.0
    save_rgb(hdpe, out_dir / "hdpe_table_albedo.png")
    save_normal_from_height(peb, out_dir / "hdpe_table_normal.png", strength=1.1, wrap=True)
    save_gray((0.58 + (peb - 0.5) * 0.14) * 255.0, out_dir / "hdpe_table_roughness.png")

    # Diced pick-and-pluck Pelican foam
    yy, xx = np.mgrid[0:size, 0:size]
    cell = 24
    groove = ((xx % cell) < 3) | ((yy % cell) < 3)
    f_noise = fbm_noise(size, size, seed=341, octaves=((1.0, 0.65), (3.0, 0.35)), tileable=True)
    foam_val = np.where(groove, 24.0, 48.0 + (f_noise - 0.5) * 16.0)
    save_rgb(np.stack([foam_val, foam_val, foam_val * 1.04], axis=-1), out_dir / "pelican_foam_albedo.png")
    save_normal_from_height(np.where(groove, 0.15, 0.8 + (f_noise - 0.5) * 0.2), out_dir / "pelican_foam_normal.png", strength=3.0, wrap=True)

    # Safety-yellow diamond plate cable ramp top
    dx = ((xx + yy) % 28) < 5
    dy = ((xx - yy) % 28) < 5
    diam = (dx ^ dy).astype(np.float32) * 0.55
    scuff = fbm_noise(size, size, seed=351, octaves=((36.0, 0.5), (10.0, 0.3), (2.5, 0.2)), tileable=True)
    yr = np.zeros((size, size, 3), dtype=np.float32)
    yr[..., 0] = 222.0 - scuff * 48.0 + diam * 18.0
    yr[..., 1] = 178.0 - scuff * 42.0 + diam * 14.0
    yr[..., 2] = 34.0 + scuff * 14.0
    save_rgb(yr, out_dir / "cable_ramp_yellow_albedo.png")
    save_normal_from_height(diam * 0.8 + scuff * 0.2, out_dir / "cable_ramp_yellow_normal.png", strength=2.6, wrap=True)

    # Safety cone PVC (UV v=0 bottom rubber -> v=1 top cone; textured orange + 2 reflective white bands)
    ch, cw = 512, 512
    yy_c, xx_c = np.mgrid[0:ch, 0:cw]
    v_norm = 1.0 - (yy_c / float(ch - 1))  # 0 bottom, 1 top
    cn = fbm_noise(ch, cw, seed=361, octaves=((32.0, 0.45), (8.0, 0.35), (2.0, 0.20)), tileable=True)
    cone = np.zeros((ch, cw, 3), dtype=np.float32)
    cone[..., 0] = 224.0 + (cn - 0.5) * 18.0
    cone[..., 1] = 86.0 + (cn - 0.5) * 14.0
    cone[..., 2] = 24.0 + (cn - 0.5) * 8.0
    # Two reflective white collar bands
    b1 = (v_norm >= 0.48) & (v_norm <= 0.62)
    b2 = (v_norm >= 0.72) & (v_norm <= 0.84)
    band = b1 | b2
    cone = np.where(band[..., None], np.array([232.0, 232.0, 226.0]) + (cn[..., None] - 0.5) * 10.0, cone)
    # Grime near cone bottom
    gr = np.clip((0.20 - v_norm) / 0.20, 0.0, 1.0) * 0.35
    cone = cone * (1.0 - gr[..., None]) + np.array([96.0, 86.0, 68.0]) * gr[..., None]
    save_rgb(cone, out_dir / "safety_cone_albedo.png")

    # Windsock alternating orange/white fabric stripes
    wn = fabric_weave(ch, cw, period=6, seed=371, strength=0.7)
    stripe = ((v_norm * 5.0).astype(np.int32) % 2) == 0
    ws = np.where(stripe[..., None], np.array([224.0, 82.0, 26.0]), np.array([226.0, 222.0, 212.0]))
    ws = ws + (wn[..., None] - 0.5) * 16.0
    save_rgb(ws, out_dir / "windsock_albedo.png")

    # First-aid hard case top texture (white molded plastic + bold red medical cross)
    fa = Image.new("RGB", (512, 512), (222, 220, 212))
    fd = ImageDraw.Draw(fa)
    fd.rectangle((18, 18, 494, 494), outline=(182, 180, 174), width=8)
    fd.rectangle((216, 108, 296, 368), fill=(198, 34, 34))
    fd.rectangle((126, 198, 386, 278), fill=(198, 34, 34))
    fd.text((146, 398), "FIRST AID KIT", fill=(42, 48, 54), font=load_font(34, bold=True))
    fa_arr = np.asarray(fa, dtype=np.float32) + (peb[..., None] - 0.5) * 10.0
    save_rgb(fa_arr, out_dir / "first_aid_albedo.png")

    # Fire extinguisher instruction wrap label
    ex = Image.new("RGB", (512, 256), (176, 32, 28))
    ed = ImageDraw.Draw(ex)
    ed.rectangle((20, 28, 492, 228), fill=(228, 222, 206), outline=(36, 34, 32), width=4)
    ed.rectangle((24, 32, 488, 78), fill=(176, 32, 28))
    ed.text((120, 38), "ABC DRY CHEMICAL", fill=(238, 234, 220), font=load_font(28, bold=True))
    ed.rectangle((42, 96, 128, 182), fill=(36, 98, 164))
    ed.text((66, 118), "A", fill=(238, 238, 238), font=load_font(42, bold=True))
    ed.rectangle((146, 96, 232, 182), fill=(194, 42, 36))
    ed.text((170, 118), "B", fill=(238, 238, 238), font=load_font(42, bold=True))
    ed.rectangle((250, 96, 336, 182), fill=(214, 162, 32))
    ed.text((274, 118), "C", fill=(28, 28, 28), font=load_font(42, bold=True))
    ed.text((356, 108), "PULL PIN", fill=(32, 32, 32), font=load_font(22, bold=True))
    ed.text((356, 136), "AIM BASE", fill=(32, 32, 32), font=load_font(22, bold=True))
    ed.text((356, 164), "SQUEEZE", fill=(32, 32, 32), font=load_font(22, bold=True))
    ed.text((44, 194), "INSPECTED · FIELD SAFETY UNIT", fill=(54, 54, 54), font=load_font(19, bold=True))
    save_rgb(np.asarray(ex, dtype=np.float32), out_dir / "extinguisher_label.png")

    # Sandbag canvas (lifted khaki burlap so weights don't crush to black in ogre2)
    _make_fabric_tile(out_dir, "sandbag", (128, 120, 102), 8, 381, 0.94, 1.8, 0.25)

    # Subtle weathered wood crate / clipboard backing
    wood_n = fbm_noise(512, 512, seed=391, octaves=((6.0, 0.5), (28.0, 0.5)), tileable=True)
    wood_s = gaussian_filter(wood_n, sigma=(22.0, 1.6), mode="wrap")
    wood = np.stack([132.0 + (wood_s - 0.5) * 48.0, 102.0 + (wood_s - 0.5) * 38.0, 68.0 + (wood_s - 0.5) * 26.0], axis=-1)
    save_rgb(wood, out_dir / "wood_albedo.png")


# ---------------------------------------------------------------------------
# High-Detail UI Screens, Keyboard, Signs, Clipboard, Timer, Generator Panel
# ---------------------------------------------------------------------------

def generate_ui_and_signs(out_dir: Path) -> None:
    # 1) Laptop keyboard deck (1024x640)
    kb = Image.new("RGB", (1024, 640), (38, 42, 46))
    kd = ImageDraw.Draw(kb)
    kd.rounded_rectangle((46, 48, 978, 412), radius=14, fill=(24, 26, 28), outline=(66, 70, 74), width=3)
    rows = [14, 14, 13, 12, 9]
    for ri, cols in enumerate(rows):
        y0 = 70 + ri * 64
        kw = int((892 - (cols - 1) * 8) / cols)
        for ci in range(cols):
            x0 = 66 + ci * (kw + 8)
            if ri == 4 and ci == 3:
                # wide spacebar
                kd.rounded_rectangle((x0, y0, x0 + kw * 3 + 16, y0 + 52), radius=6, fill=(44, 48, 52), outline=(68, 72, 76), width=2)
                continue
            if ri == 4 and ci in (4, 5):
                continue
            kd.rounded_rectangle((x0, y0, x0 + kw, y0 + 52), radius=6, fill=(44, 48, 52), outline=(68, 72, 76), width=2)
    # Trackpad
    kd.rounded_rectangle((368, 438, 656, 608), radius=12, fill=(32, 36, 40), outline=(62, 66, 70), width=3)
    kd.line((512, 578, 512, 604), fill=(58, 62, 66), width=2)
    # Green power & status LEDs
    for idx, col in enumerate([(62, 212, 98), (72, 186, 218), (224, 178, 52)]):
        kd.ellipse((74 + idx * 24, 22, 86 + idx * 24, 34), fill=col)
    save_rgb(np.asarray(kb, dtype=np.float32), out_dir / "laptop_keyboard.png")

    # 2) GCS Mission Map & Telemetry Screen (1024x640, ZERO magenta!)
    gcs = Image.new("RGB", (1024, 640), (18, 24, 28))
    gd = ImageDraw.Draw(gcs)
    f_h = load_font(22, bold=True)
    f_m = load_font(17, bold=True)
    f_s = load_font(14, bold=False)
    # Top bar
    gd.rectangle((0, 0, 1024, 46), fill=(26, 36, 42))
    gd.text((18, 12), "NIDAR RESCUESWARM · GCS v2.4", fill=(224, 232, 228), font=f_h)
    gd.rectangle((708, 9, 838, 37), fill=(36, 98, 64))
    gd.text((726, 14), "LINK: ACTIVE", fill=(226, 244, 230), font=f_m)
    gd.text((862, 13), "T+ 12:48 / 30:00", fill=(238, 194, 72), font=f_m)

    # Map panel background with aerial-like olive/green terrain patches + contours
    mx0, my0, mx1, my1 = 18, 62, 704, 578
    map_bg = fbm_noise(my1 - my0, mx1 - mx0, seed=501, octaves=((52.0, 0.55), (18.0, 0.3), (5.0, 0.15)), tileable=False)
    m_arr = np.zeros((my1 - my0, mx1 - mx0, 3), dtype=np.float32)
    m_arr[..., 0] = 34.0 + map_bg * 32.0
    m_arr[..., 1] = 52.0 + map_bg * 46.0
    m_arr[..., 2] = 36.0 + map_bg * 22.0
    gcs.paste(Image.fromarray(np.clip(m_arr, 0, 255).astype(np.uint8)), (mx0, my0))
    # Map grid
    for gx in range(mx0 + 60, mx1, 68):
        gd.line((gx, my0, gx, my1), fill=(66, 86, 68), width=1)
    for gy in range(my0 + 60, my1, 64):
        gd.line((mx0, gy, mx1, gy), fill=(66, 86, 68), width=1)
    # Dashed green geofence perimeter
    _draw_dashed_rect(gd, (mx0 + 38, my0 + 32, mx1 - 38, my1 - 46), (92, 224, 128), width=4, dash=18, gap=12)
    # Search strip paths (cyan + amber)
    for i in range(6):
        sx = mx0 + 82 + i * 94
        gd.line((sx, my0 + 58, sx, my1 - 92), fill=(68, 198, 224) if i < 3 else (228, 184, 62), width=2)
        if i < 5:
            yy_arc = my0 + 58 if i % 2 == 0 else my1 - 92
            gd.line((sx, yy_arc, sx + 94, yy_arc), fill=(68, 198, 224) if i < 3 else (228, 184, 62), width=2)
    # Drone icons
    for dx, dy, lbl, col in [(226, 208, "S1", (236, 128, 48)), (488, 294, "S2", (68, 212, 232)), (360, 444, "X8", (238, 202, 58))]:
        gd.ellipse((dx - 11, dy - 11, dx + 11, dy + 11), fill=col, outline=(18, 22, 24), width=2)
        gd.text((dx + 14, dy - 9), lbl, fill=col, font=f_m)
    # Confirmed survivor markers (AMBER/ORANGE — strictly NO magenta on screen!)
    for sx, sy in [(184, 344), (308, 188), (442, 408), (566, 222)]:
        gd.ellipse((sx - 7, sy - 7, sx + 7, sy + 7), fill=(242, 112, 42), outline=(244, 238, 214), width=2)
    # Pad marker at bottom center
    gd.rectangle((344, 514, 378, 548), fill=(62, 188, 92), outline=(232, 236, 232), width=2)
    gd.text((386, 522), "PAD 12x12 FT", fill=(224, 234, 224), font=f_s)
    gd.rectangle((mx0, my0, mx1, my1), outline=(72, 92, 98), width=2)

    # Right sidebar drone cards
    cards = [
        ("9\" SCOUT · S1", "30 m  ·  6.0 m/s", "78%  22.1 V", (236, 128, 48), 0.78),
        ("7\" SCOUT · S2", "25 m  ·  6.0 m/s", "69%  21.8 V", (68, 212, 232), 0.69),
        ("X8 CARRIER", "20 m  ·  5 KITS", "94%  24.2 V", (238, 202, 58), 0.94),
    ]
    for ci, (title, line2, batt, col, frac) in enumerate(cards):
        cy0 = 62 + ci * 136
        gd.rounded_rectangle((720, cy0, 1006, cy0 + 122), radius=8, fill=(28, 38, 44), outline=col, width=2)
        gd.text((736, cy0 + 12), title, fill=col, font=f_m)
        gd.text((736, cy0 + 40), line2, fill=(210, 220, 222), font=f_s)
        gd.text((736, cy0 + 64), f"BATT: {batt}", fill=(196, 232, 198), font=f_s)
        gd.rectangle((736, cy0 + 92, 984, cy0 + 108), fill=(44, 52, 56))
        gd.rectangle((736, cy0 + 92, int(736 + 248 * frac), cy0 + 108), fill=col)

    # Bottom status bar & log strip
    gd.rounded_rectangle((720, 474, 1006, 578), radius=8, fill=(26, 34, 38), outline=(66, 86, 92), width=2)
    gd.text((736, 486), "FOUND: 4 / 10   DROPPED: 2", fill=(238, 206, 78), font=f_m)
    gd.text((736, 516), "LoRa SNR: +8.4 dB  RSSI -74", fill=(112, 222, 148), font=f_s)
    gd.text((736, 540), "HOME LOCK · 19 SATS · HDOP 0.8", fill=(176, 208, 218), font=f_s)
    gd.rectangle((18, 592, 1006, 628), fill=(26, 34, 38))
    gd.text((30, 601), "[12:44] S1 confirmed survivor #4 (zone clear)   |   [12:46] X8 route updated (-34 m)   |   [12:48] Kit drop queued", fill=(176, 202, 208), font=f_s)
    save_rgb(np.asarray(gcs, dtype=np.float32), out_dir / "screen_gcs_map.png")

    # 3) Jury Scoring & Timer Screen (1024x640, crisp slate/white/green/amber)
    jur = Image.new("RGB", (1024, 640), (22, 28, 34))
    jd = ImageDraw.Draw(jur)
    jd.rectangle((0, 0, 1024, 54), fill=(36, 48, 58))
    jd.text((24, 14), "NIDAR JURY SCORING & TIMING CONSOLE", fill=(236, 238, 232), font=f_h)
    jd.rounded_rectangle((28, 76, 486, 286), radius=10, fill=(14, 20, 22), outline=(88, 198, 118), width=3)
    jd.text((54, 96), "MISSION TIME REMAINING", fill=(154, 214, 166), font=f_m)
    jd.text((62, 134), "17:12", fill=(94, 236, 128), font=load_font(124, bold=True))
    jd.rounded_rectangle((516, 76, 996, 286), radius=10, fill=(32, 42, 50), outline=(224, 182, 62), width=2)
    jd.text((542, 96), "BONUS WINDOW (< 15 MIN)", fill=(238, 202, 86), font=f_m)
    jd.text((542, 136), "SCORE:  68 PTS", fill=(242, 240, 228), font=load_font(56, bold=True))
    jd.text((542, 218), "ZONE A (0-1m): 2   ZONE B (1-2m): 2   C: 0", fill=(182, 214, 224), font=f_s)
    # Table rows
    jd.rectangle((28, 314, 996, 608), fill=(30, 38, 46), outline=(74, 88, 98), width=2)
    jd.rectangle((28, 314, 996, 356), fill=(46, 58, 68))
    jd.text((50, 326), "SURVIVOR      DETECTED      KIT DROP      ERROR (m)      ZONE      POINTS", fill=(232, 232, 222), font=f_m)
    rows_j = [
        ("#01           03:14         06:42         0.62 m         A         20", (92, 224, 124)),
        ("#02           05:08         08:55         1.35 m         B         14", (236, 204, 78)),
        ("#03           07:22         10:40         0.81 m         A         20", (92, 224, 124)),
        ("#04           09:46         12:18         1.62 m         B         14", (236, 204, 78)),
        ("#05           --:--         --:--         --             -          0", (134, 148, 158)),
    ]
    for idx, (txt, col) in enumerate(rows_j):
        ry = 376 + idx * 44
        if idx % 2 == 1:
            jd.rectangle((32, ry - 6, 992, ry + 32), fill=(36, 46, 54))
        jd.text((50, ry), txt, fill=col, font=f_m)
    save_rgb(np.asarray(jur, dtype=np.float32), out_dir / "screen_jury_timer.png")

    # 4) RF / Link Health Diagnostics Screen (1024x640, ZERO magenta!)
    rf = Image.new("RGB", (1024, 640), (14, 20, 24))
    rd = ImageDraw.Draw(rf)
    rd.rectangle((0, 0, 1024, 46), fill=(26, 36, 40))
    rd.text((20, 12), "RF / TELEMETRY LINK DIAGNOSTICS · 868 MHz LoRa & 5 GHz Wi-Fi", fill=(182, 232, 214), font=f_h)
    # Spectrum waterfall heatmap (blue -> teal -> green -> amber, NO magenta!)
    wf_w, wf_h = 620, 320
    wf = fbm_noise(wf_h, wf_w, seed=555, octaves=((12.0, 0.5), (4.0, 0.3), (1.5, 0.2)), tileable=False)
    for col_x, peak_s in [(180, 18.0), (310, 14.0), (490, 12.0)]:
        xx_w = np.arange(wf_w)[None, :]
        wf += np.exp(-((xx_w - col_x) ** 2) / (2.0 * peak_s ** 2)) * 0.72
    wf = np.clip(wf, 0.0, 1.0)
    wf_rgb = np.stack([
        np.clip((wf - 0.55) * 2.1, 0.0, 1.0) * 238.0,
        np.clip(wf * 1.45, 0.0, 1.0) * 212.0,
        np.clip((0.85 - wf) * 1.25, 0.0, 1.0) * 164.0,
    ], axis=-1)
    rf.paste(Image.fromarray(wf_rgb.astype(np.uint8)), (22, 68))
    rd.rectangle((22, 68, 642, 388), outline=(72, 102, 104), width=2)
    # Greyscale thermal-style camera preview panel on right
    cam = fbm_noise(260, 336, seed=566, octaves=((24.0, 0.6), (8.0, 0.4)), tileable=False)
    c_rgb = np.stack([cam * 175.0, cam * 188.0, cam * 184.0], axis=-1)
    rf.paste(Image.fromarray(c_rgb.astype(np.uint8)), (664, 68))
    rd.rectangle((664, 68, 1000, 328), outline=(72, 102, 104), width=2)
    rd.text((678, 78), "SCOUT-1 CAM FEED (1280x720)", fill=(224, 238, 224), font=f_s)
    # Sparkline chart along bottom
    rd.rectangle((22, 412, 1000, 610), fill=(20, 28, 32), outline=(66, 94, 96), width=2)
    rng = np.random.default_rng(707)
    pts_a = [(44 + i * 18, 520 + int(rng.integers(-32, 32))) for i in range(52)]
    pts_b = [(44 + i * 18, 470 + int(rng.integers(-18, 18))) for i in range(52)]
    rd.line(pts_a, fill=(72, 212, 228), width=3)
    rd.line(pts_b, fill=(238, 198, 62), width=3)
    rd.text((44, 424), "RSSI (dBm) — Wi-Fi 5GHz (cyan)   |   LoRa 868 MHz (amber)", fill=(214, 228, 226), font=f_s)
    rd.text((678, 344), "PKT LOSS: 0.4%   LAT: 18 ms", fill=(94, 228, 128), font=f_m)
    save_rgb(np.asarray(rf, dtype=np.float32), out_dir / "screen_link_diag.png")

    # 5) A-frame warning sign (768x1024, yellow/black, crisp vector graphics)
    sg = Image.new("RGB", (768, 1024), (228, 182, 42))
    sd = ImageDraw.Draw(sg)
    sd.rectangle((24, 24, 744, 1000), outline=(24, 26, 28), width=18)
    sd.rectangle((48, 48, 720, 232), fill=(24, 26, 28))
    sd.text((132, 86), "CAUTION", fill=(232, 186, 44), font=load_font(112, bold=True))
    # Warning triangle icon
    sd.polygon([(384, 286), (206, 566), (562, 566)], fill=(232, 186, 44), outline=(24, 26, 28), width=22)
    sd.rectangle((368, 376, 400, 482), fill=(24, 26, 28))
    sd.ellipse((366, 502, 402, 538), fill=(24, 26, 28))
    sd.text((112, 616), "ACTIVE UAV", fill=(24, 26, 28), font=load_font(86, bold=True))
    sd.text((104, 718), "FLIGHT LINE", fill=(24, 26, 28), font=load_font(86, bold=True))
    sd.rectangle((72, 836, 696, 944), fill=(24, 26, 28))
    sd.text((116, 868), "AUTHORIZED CREW ONLY", fill=(232, 228, 212), font=load_font(44, bold=True))
    # Slight outdoor grime
    sg_arr = np.asarray(sg, dtype=np.float32)
    gr = fbm_noise(1024, 768, seed=601, octaves=((64.0, 0.5), (14.0, 0.35), (3.0, 0.15)), tileable=False)
    sg_arr *= (0.90 + gr[..., None] * 0.14)
    save_rgb(sg_arr, out_dir / "sign_flightline.png")

    # 6) Jury clipboard score sheet
    cb = Image.new("RGB", (512, 700), (232, 228, 216))
    cbd = ImageDraw.Draw(cb)
    cbd.rectangle((28, 28, 484, 92), fill=(46, 58, 68))
    cbd.text((52, 44), "NIDAR SCORE SHEET", fill=(236, 232, 218), font=load_font(34, bold=True))
    for i in range(10):
        yy = 132 + i * 52
        cbd.line((32, yy, 480, yy), fill=(120, 128, 134), width=2)
        cbd.text((40, yy - 32), f"S{i+1:02d}", fill=(36, 40, 44), font=load_font(22, bold=True))
        cbd.rectangle((112, yy - 34, 140, yy - 6), outline=(56, 62, 66), width=2)
        if i < 4:
            cbd.line((116, yy - 20, 126, yy - 10), fill=(36, 98, 168), width=4)
            cbd.line((126, yy - 10, 138, yy - 32), fill=(36, 98, 168), width=4)
            cbd.text((168, yy - 30), ["A  20 pts", "B  14 pts", "A  20 pts", "B  14 pts"][i], fill=(36, 62, 122), font=load_font(22, bold=True))
    save_rgb(np.asarray(cb, dtype=np.float32), out_dir / "clipboard_score.png")

    # 7) Digital mission timer faceplate
    tm = Image.new("RGB", (512, 192), (20, 24, 26))
    tmd = ImageDraw.Draw(tm)
    tmd.rectangle((12, 12, 500, 180), outline=(72, 78, 82), width=6)
    tmd.text((34, 24), "MISSION COUNTDOWN  ·  30 MIN CAP", fill=(168, 178, 176), font=load_font(22, bold=True))
    tmd.text((68, 56), "17:12", fill=(94, 238, 118), font=load_font(104, bold=True))
    save_rgb(np.asarray(tm, dtype=np.float32), out_dir / "timer_face.png")

    # 8) Generator recessed control panel
    gp = Image.new("RGB", (512, 320), (34, 38, 42))
    gpd = ImageDraw.Draw(gp)
    gpd.rectangle((10, 10, 502, 310), outline=(88, 92, 96), width=5)
    gpd.rectangle((34, 32, 230, 88), fill=(224, 178, 38))
    gpd.text((52, 46), "230V · 3.5 kW", fill=(24, 26, 28), font=load_font(26, bold=True))
    # Dual AC sockets
    for cx in [104, 214]:
        gpd.ellipse((cx - 44, 134, cx + 44, 222), fill=(22, 24, 26), outline=(112, 116, 120), width=4)
        gpd.ellipse((cx - 24, 166, cx - 10, 180), fill=(10, 10, 10))
        gpd.ellipse((cx + 10, 166, cx + 24, 180), fill=(10, 10, 10))
    # Breaker switches & digital meter
    gpd.rectangle((306, 36, 476, 108), fill=(16, 22, 20), outline=(84, 88, 92), width=3)
    gpd.text((326, 54), "231V  50Hz", fill=(98, 224, 124), font=load_font(24, bold=True))
    for i, col in enumerate([(188, 42, 36), (48, 162, 82), (224, 172, 36)]):
        gpd.rectangle((312 + i * 54, 148, 352 + i * 54, 212), fill=col, outline=(22, 22, 22), width=3)
    gpd.text((36, 256), "ECO THROTTLE   ·   GROUND TERMINAL", fill=(186, 190, 192), font=load_font(20, bold=True))
    save_rgb(np.asarray(gp, dtype=np.float32), out_dir / "generator_panel.png")


def generate_all_textures(out_dir: Path) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    generate_magenta_fabrics(out_dir)
    generate_materials(out_dir)
    generate_ui_and_signs(out_dir)
