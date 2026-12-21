"""Offline CC0 photo-derived PBR terrain chunks, structures, and lit grass assets (v3).

Key architecture (validated in Gazebo Harmonic Ogre2):
  - Zero <light_map>: all habitat colour lives in sRGB albedo/diffuse paired with tangent
    normals and roughness maps so directional sun shadows remain crisp and unwashed.
  - Arena [-220, 220] x [-40, 260] is baked as 11x8 = 88 continuous chunks (40m x 37.5m each)
    at ~1.9-3.9 cm/texel with 4-8px world-coordinate guard margins and inset UVs (zero seams).
  - Outer surroundings [-1400, 1400] x [-1300, 1500] use continuous 4x4 chunks matching
    the exact world-space noise across the fence and adding hillside tonal variation.
  - Multi-scale synthesis: (1) 15-70m drainage/straw/green zones, (2) 0.5-6m soil &
    asymmetrical worn wheel-rut/footpath wear, (3) domain-warped dual-angle CC0 photos.
  - Grass tuft cards use upward (0,0,1) lighting normals and RGB-dilated alpha edges.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Iterable

import numpy as np

try:
    import cv2  # type: ignore
except ImportError:  # pragma: no cover
    cv2 = None  # type: ignore

try:
    from PIL import Image  # type: ignore
except ImportError:  # pragma: no cover
    Image = None  # type: ignore

# Arena bounds & chunk grid (11 x 8 = 88 chunks -> 37.45m x 35.0m each, tucked cleanly into Helium's feathered verges)
ARENA_X0, ARENA_X1 = -206.0, 206.0
ARENA_Y0, ARENA_Y1 = -31.0, 249.0
ARENA_NX, ARENA_NY = 11, 8

# Surroundings bounds & chunk grid (4 x 4 = 16 chunks covering [-1400,1400]x[-1300,1500])
SURR_X0, SURR_X1 = -1400.0, 1400.0
SURR_Y0, SURR_Y1 = -1300.0, 1500.0
SURR_NX, SURR_NY = 4, 4


# ---------------------------------------------------------------------------
# Image I/O, Equalizing & Noise Helpers
# ---------------------------------------------------------------------------

def _load_rgb(path: Path) -> np.ndarray:
    if cv2 is not None:
        img = cv2.imread(str(path), cv2.IMREAD_COLOR)
        if img is not None:
            return img[:, :, ::-1]
    if Image is not None:
        return np.asarray(Image.open(path).convert("RGB"), dtype=np.uint8)
    raise RuntimeError(f"Cannot load image {path}")


def _save_image(path: Path, arr: np.ndarray, quality: int = 90) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    arr = np.clip(arr, 0, 255).astype(np.uint8)
    if cv2 is not None:
        out = arr[:, :, [2, 1, 0, 3]] if arr.shape[2] == 4 else arr[:, :, [2, 1, 0]]
        if path.suffix.lower() in (".jpg", ".jpeg"):
            cv2.imwrite(str(path), out, [cv2.IMWRITE_JPEG_QUALITY, quality])
        else:
            cv2.imwrite(str(path), out)
        return
    if Image is not None:
        mode = "RGBA" if arr.shape[2] == 4 else "RGB"
        Image.fromarray(arr, mode=mode).save(path)
        return
    raise RuntimeError("Neither cv2 nor PIL is available to save images")


def _dilate_rgba_rgb(rgba: np.ndarray, iterations: int = 6) -> np.ndarray:
    """Bleed foreground RGB into alpha=0 pixels to prevent dark mipmap fringes."""
    out = rgba.copy()
    alpha = out[:, :, 3] > 0
    rgb = out[:, :, :3].astype(np.float32)
    for _ in range(iterations):
        acc = np.zeros_like(rgb)
        cnt = np.zeros(alpha.shape, dtype=np.float32)
        for dy, dx in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            na = np.roll(np.roll(alpha, dy, axis=0), dx, axis=1)
            nr = np.roll(np.roll(rgb, dy, axis=0), dx, axis=1)
            acc += nr * na[..., None]
            cnt += na
        fill = (~alpha) & (cnt > 0)
        if not np.any(fill):
            break
        rgb[fill] = acc[fill] / cnt[fill, None]
        alpha = alpha | fill
    out[~(rgba[:, :, 3] > 0), :3] = np.clip(rgb[~(rgba[:, :, 3] > 0)], 0, 255).astype(np.uint8)
    return out


def _equalize_low_freq(img: np.ndarray, target_mean: tuple[float, float, float], sigma: float = 64.0) -> np.ndarray:
    """Periodic FFT low-pass equalization removing 1-2m tile blotches while keeping fine photo detail."""
    h, w, _ = img.shape
    fy = np.fft.fftfreq(h)[:, None]
    fx = np.fft.rfftfreq(w)[None, :]
    sigma_f = 1.0 / (2.0 * math.pi * sigma)
    lp = np.exp(-0.5 * (fx * fx + fy * fy) / (sigma_f * sigma_f)).astype(np.float32)
    blur = np.empty_like(img, dtype=np.float32)
    src = img.astype(np.float32)
    for ch in range(3):
        blur[:, :, ch] = np.fft.irfft2(np.fft.rfft2(src[:, :, ch]) * lp, s=(h, w))
    detail = src - blur
    return np.clip(np.array(target_mean, dtype=np.float32)[None, None, :] + detail, 14, 242)


def _bilinear_resize(grid: np.ndarray, h: int, w: int) -> np.ndarray:
    gh, gw = grid.shape
    ys = np.linspace(0, gh, h, endpoint=False)
    xs = np.linspace(0, gw, w, endpoint=False)
    y0 = np.floor(ys).astype(np.int32) % gh
    x0 = np.floor(xs).astype(np.int32) % gw
    y1, x1 = (y0 + 1) % gh, (x0 + 1) % gw
    fy = (ys - np.floor(ys))[:, None]
    fx = (xs - np.floor(xs))[None, :]
    fy = fy * fy * (3.0 - 2.0 * fy)
    fx = fx * fx * (3.0 - 2.0 * fx)
    return (grid[np.ix_(y0, x0)] * (1.0 - fx) + grid[np.ix_(y0, x1)] * fx) * (1.0 - fy) + (
        grid[np.ix_(y1, x0)] * (1.0 - fx) + grid[np.ix_(y1, x1)] * fx
    ) * fy


def fbm_2d(h: int, w: int, octaves: Iterable[tuple[int, float]], rng: np.random.Generator) -> np.ndarray:
    acc = np.zeros((h, w), dtype=np.float32)
    wsum = 0.0
    for res, wt in octaves:
        acc += wt * _bilinear_resize(rng.uniform(0.0, 1.0, (res, res)).astype(np.float32), h, w)
        wsum += wt
    acc /= max(wsum, 1e-6)
    lo, hi = float(acc.min()), float(acc.max())
    return (acc - lo) / (hi - lo) if hi - lo > 1e-6 else acc


# ---------------------------------------------------------------------------
# Continuous World-Space Multi-Scale Field Evaluator
# ---------------------------------------------------------------------------

class WorldFieldSynthesis:
    """Continuous world-coordinate noise & CC0 photo sampler (zero tiling, zero seams)."""

    def __init__(self, cc0_dir: Path, seed: int = 2026) -> None:
        rng = np.random.default_rng(seed)

        # Load & equalize 2K/1K CC0 packs (downsampled to 1024x1024 for fast chunk baking;
        # at 2.8-3.8m tile scale, 1024px = ~3 mm/px, exceeding our 2-4 cm/texel chunk grid).
        def prep_pack(rel: str, target_mean: tuple[float, float, float] | None = None, size: int = 1024) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
            alb = _load_rgb(cc0_dir / rel / "albedo.jpg")
            nrm = _load_rgb(cc0_dir / rel / "normal.jpg")
            rgh = _load_rgb(cc0_dir / rel / "roughness.jpg")[:, :, 0]
            if cv2 is not None and alb.shape[0] != size:
                alb = cv2.resize(alb, (size, size), interpolation=cv2.INTER_AREA)
                nrm = cv2.resize(nrm, (size, size), interpolation=cv2.INTER_AREA)
                rgh = cv2.resize(rgh, (size, size), interpolation=cv2.INTER_AREA)
            if target_mean is not None:
                alb_f = _equalize_low_freq(alb, target_mean, sigma=36.0)
            else:
                alb_f = alb.astype(np.float32)
            # Store normal XY in [-1, 1] for fast rotation-aware blending
            nrm_f = (nrm.astype(np.float32) / 127.5) - 1.0
            rgh_f = rgh.astype(np.float32) / 255.0
            return alb_f, nrm_f, rgh_f

        # Muted natural partly-dry meadow tones matched to surroundings verges (no golf/lime green!)
        self.green_pack = prep_pack("grass_ground", (88.0, 104.0, 56.0))
        self.forrest_pack = prep_pack("forrest_ground_01", (96.0, 104.0, 60.0))
        # Sun-bleached dry straw grass
        th_alb, th_nrm, th_rgh = prep_pack("thatch_roof_angled", (134.0, 122.0, 80.0))
        self.straw_pack = (np.clip(th_alb * 0.55 + self.forrest_pack[0] * 0.45, 20, 235), th_nrm, np.clip(th_rgh * 0.9 + 0.08, 0.7, 0.98))
        # Compact earth, pebbles & wheel rut soil
        gp_alb, gp_nrm, gp_rgh = prep_pack("grass_path_2", (114.0, 104.0, 78.0))
        md_alb, md_nrm, md_rgh = prep_pack("brown_mud_dry", (108.0, 92.0, 68.0))
        self.path_pack = (gp_alb, gp_nrm, gp_rgh)
        self.soil_pack = (md_alb, md_nrm, md_rgh)

        # World-space continuous lattices covering [-1500, 1500] x [-1400, 1600] (3000m span)
        # Scale 1 (broad 18-70m), Scale 2 (0.5-6m), and UV domain warp
        self.lat_bounds = (-1500.0, 1500.0, -1400.0, 1600.0)
        self.broad_dry = [(rng.uniform(0, 1, (48, 48)).astype(np.float32), 1.0),
                          (rng.uniform(0, 1, (96, 96)).astype(np.float32), 0.70),
                          (rng.uniform(0, 1, (192, 192)).astype(np.float32), 0.40)]
        self.broad_green = [(rng.uniform(0, 1, (56, 56)).astype(np.float32), 1.0),
                            (rng.uniform(0, 1, (112, 112)).astype(np.float32), 0.65)]
        # Arena-specific broad & medium irregular habitat lattices covering [-260, 260] x [-80, 300]
        self.med_bounds = (-260.0, 260.0, -80.0, 300.0)
        self.arena_hab_dry = [(rng.uniform(0, 1, (12, 9)).astype(np.float32), 1.0),
                              (rng.uniform(0, 1, (26, 20)).astype(np.float32), 0.72),
                              (rng.uniform(0, 1, (56, 42)).astype(np.float32), 0.42)]
        self.arena_hab_green = [(rng.uniform(0, 1, (10, 8)).astype(np.float32), 1.0),
                                (rng.uniform(0, 1, (24, 18)).astype(np.float32), 0.65)]
        self.med_patch = [(rng.uniform(0, 1, (92, 68)).astype(np.float32), 1.0),
                          (rng.uniform(0, 1, (220, 160)).astype(np.float32), 0.65),
                          (rng.uniform(0, 1, (480, 350)).astype(np.float32), 0.35)]
        self.med_warp_x = rng.uniform(-0.7, 0.7, (120, 90)).astype(np.float32)
        self.med_warp_y = rng.uniform(-0.7, 0.7, (120, 90)).astype(np.float32)
        self.med_mix_ab = rng.uniform(0.0, 1.0, (130, 95)).astype(np.float32)

        # Precompute asymmetrical east vehicle wheel-rut centerline & west footpath centerline
        self.east_pts = np.asarray(_catmull_rom_chain([
            (13.0, -6.5), (34.0, 2.0), (66.0, 16.0), (96.0, 38.0), (118.0, 66.0), (129.0, 88.0), (132.0, 108.0),
        ], subdivisions=14), dtype=np.float32)
        self.east_cum = self._cum_arc(self.east_pts)

        self.west_path_pts = np.asarray(_catmull_rom_chain([
            (-12.5, -5.5), (-32.0, 6.0), (-56.0, 22.0), (-78.0, 40.0), (-90.0, 52.0),
        ], subdivisions=10), dtype=np.float32)
        self.west_cum = self._cum_arc(self.west_path_pts)

    @staticmethod
    def _cum_arc(pts: np.ndarray) -> np.ndarray:
        diffs = np.hypot(np.diff(pts[:, 0]), np.diff(pts[:, 1]))
        return np.concatenate([[0.0], np.cumsum(diffs)])

    @staticmethod
    def _eval_lattice(lat: np.ndarray, wx: np.ndarray, wy: np.ndarray, bounds: tuple[float, float, float, float]) -> np.ndarray:
        x0, x1, y0, y1 = bounds
        gh, gw = lat.shape
        u = np.clip((wx - x0) / (x1 - x0), 0.0, 1.0 - 1e-6) * (gw - 1)
        v = np.clip((wy - y0) / (y1 - y0), 0.0, 1.0 - 1e-6) * (gh - 1)
        ix0 = np.floor(u).astype(np.int32)
        iy0 = np.floor(v).astype(np.int32)
        ix1 = np.minimum(ix0 + 1, gw - 1)
        iy1 = np.minimum(iy0 + 1, gh - 1)
        fx = (u - ix0)[None, :]
        fy = (v - iy0)[:, None]
        fx = fx * fx * (3.0 - 2.0 * fx)
        fy = fy * fy * (3.0 - 2.0 * fy)
        return (lat[np.ix_(iy0, ix0)] * (1.0 - fx) + lat[np.ix_(iy0, ix1)] * fx) * (1.0 - fy) + (
            lat[np.ix_(iy1, ix0)] * (1.0 - fx) + lat[np.ix_(iy1, ix1)] * fx
        ) * fy

    def _eval_stack(self, stack: list[tuple[np.ndarray, float]], wx: np.ndarray, wy: np.ndarray, bounds: tuple[float, float, float, float]) -> np.ndarray:
        acc = np.zeros((len(wy), len(wx)), dtype=np.float32)
        wsum = 0.0
        for lat, wt in stack:
            acc += wt * self._eval_lattice(lat, wx, wy, bounds)
            wsum += wt
        return np.clip(acc / wsum, 0.0, 1.0)

    @staticmethod
    def _sample_pack_warped(
        pack: tuple[np.ndarray, np.ndarray, np.ndarray],
        wx2: np.ndarray,
        wy2: np.ndarray,
        warpx: np.ndarray,
        warpy: np.ndarray,
        mix_ab: np.ndarray,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        alb, nrm, rgh = pack
        sz = alb.shape[0]
        # Projection A: 19 deg, 2.9m tile; Projection B: 67 deg, 3.85m tile (kills repeating motifs!)
        ca1, sa1 = math.cos(0.33), math.sin(0.33)
        ca2, sa2 = math.cos(1.17), math.sin(1.17)
        x_a, y_a = wx2 + warpx, wy2 + warpy
        x_b, y_b = wx2 - 0.7 * warpy, wy2 + 0.7 * warpx

        ua = ((x_a * ca1 - y_a * sa1) / 2.9 * sz).astype(np.int32) % sz
        va = ((x_a * sa1 + y_a * ca1) / 2.9 * sz).astype(np.int32) % sz
        ub = ((x_b * ca2 - y_b * sa2) / 3.85 * sz).astype(np.int32) % sz
        vb = ((x_b * sa2 + y_b * ca2) / 3.85 * sz).astype(np.int32) % sz

        w = mix_ab[..., None]
        out_alb = alb[va, ua] * (1.0 - w) + alb[vb, ub] * w
        out_nrm = nrm[va, ua] * (1.0 - w) + nrm[vb, ub] * w
        out_rgh = rgh[va, ua] * (1.0 - mix_ab) + rgh[vb, ub] * mix_ab
        return out_alb, out_nrm, out_rgh

    def _dist_to_polyline(self, pts: np.ndarray, cum: np.ndarray, wx2: np.ndarray, wy2: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Return (signed_lateral_dist, arc_s) to nearest segment for rut/footpath rendering."""
        min_d2 = np.full(wx2.shape, 1e12, dtype=np.float32)
        best_lat = np.full(wx2.shape, 999.0, dtype=np.float32)
        best_s = np.zeros(wx2.shape, dtype=np.float32)
        for k in range(len(pts) - 1):
            ax, ay = float(pts[k, 0]), float(pts[k, 1])
            bx, by = float(pts[k + 1, 0]), float(pts[k + 1, 1])
            dx, dy = bx - ax, by - ay
            seg_len2 = dx * dx + dy * dy
            if seg_len2 < 1e-6:
                continue
            seg_len = math.sqrt(seg_len2)
            t = np.clip(((wx2 - ax) * dx + (wy2 - ay) * dy) / seg_len2, 0.0, 1.0)
            px, py = ax + t * dx, ay + t * dy
            d2 = (wx2 - px) ** 2 + (wy2 - py) ** 2
            closer = d2 < min_d2
            if np.any(closer):
                min_d2[closer] = d2[closer]
                # Cross product gives signed lateral offset
                lat = ((wx2 - ax) * (-dy) + (wy2 - ay) * dx) / seg_len
                best_lat[closer] = lat[closer]
                best_s[closer] = float(cum[k]) + t[closer] * seg_len
        return best_lat, best_s

    def evaluate_chunk(
        self,
        x0: float,
        x1: float,
        y0: float,
        y1: float,
        res_alb: int,
        res_nr: int,
        pad_alb: int,
        is_arena: bool = True,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Bake continuous albedo (res_alb), normal (res_nr), roughness (res_nr) with guard pixels."""
        dx_a = (x1 - x0) / (res_alb - 2 * pad_alb)
        dy_a = (y1 - y0) / (res_alb - 2 * pad_alb)
        wx = x0 + (np.arange(res_alb, dtype=np.float32) - pad_alb + 0.5) * dx_a
        wy = y1 - (np.arange(res_alb, dtype=np.float32) - pad_alb + 0.5) * dy_a
        wx2, wy2 = np.meshgrid(wx, wy)

        # Scale 1: Broad 15-70m organic habitat zones (NO periodic sine waves -> zero parallel stripes!)
        dry_f = self._eval_stack(self.broad_dry, wx, wy, self.lat_bounds)
        green_f = self._eval_stack(self.broad_green, wx, wy, self.lat_bounds)

        # Scale 2: 0.5-6m transitions + arena broad irregular habitat + domain warp
        if is_arena:
            hab_dry = self._eval_stack(self.arena_hab_dry, wx, wy, self.med_bounds)
            hab_green = self._eval_stack(self.arena_hab_green, wx, wy, self.med_bounds)
            dry_eff = np.clip(0.35 * dry_f + 0.65 * hab_dry, 0.0, 1.0)
            green_eff = np.clip(0.35 * green_f + 0.65 * hab_green, 0.0, 1.0)
            patch_f = self._eval_stack(self.med_patch, wx, wy, self.med_bounds)
            warpx = self._eval_lattice(self.med_warp_x, wx, wy, self.med_bounds)
            warpy = self._eval_lattice(self.med_warp_y, wx, wy, self.med_bounds)
            mix_ab = self._eval_lattice(self.med_mix_ab, wx, wy, self.med_bounds)
        else:
            dry_eff = dry_f
            green_eff = green_f
            patch_f = 0.5 * dry_f + 0.5 * green_f
            warpx = (dry_f - 0.5) * 1.4
            warpy = (green_f - 0.5) * 1.4
            mix_ab = np.clip(0.3 + 0.4 * dry_f, 0.0, 1.0)

        # Sample Scale 3 CC0 textures (dual-rotated, domain-warped)
        g_alb, g_nrm, g_rgh = self._sample_pack_warped(self.green_pack, wx2, wy2, warpx, warpy, mix_ab)
        f_alb, f_nrm, f_rgh = self._sample_pack_warped(self.forrest_pack, wx2, wy2, warpx, warpy, mix_ab)
        s_alb, s_nrm, s_rgh = self._sample_pack_warped(self.straw_pack, wx2, wy2, warpx, warpy, mix_ab)
        p_alb, p_nrm, p_rgh = self._sample_pack_warped(self.path_pack, wx2, wy2, warpx, warpy, mix_ab)
        m_alb, m_nrm, m_rgh = self._sample_pack_warped(self.soil_pack, wx2, wy2, warpx, warpy, mix_ab)

        # Blend habitat layers (muted olive meadow -> dry twiggy turf -> sun-bleached straw -> exposed soil)
        w_lush = np.clip((green_eff - 0.46 + (patch_f - 0.5) * 0.25) * 2.4, 0.0, 1.0)
        w_straw = np.clip((dry_eff - 0.44 + (patch_f - 0.5) * 0.28) * 2.6, 0.0, 0.96)
        w_soil = np.clip((dry_eff - 0.64) * 3.2 * np.clip((1.0 - green_eff) * 1.7, 0.0, 1.0) * (0.5 + 0.7 * patch_f), 0.0, 0.85)

        alb = f_alb * (1.0 - w_lush[..., None]) + g_alb * w_lush[..., None]
        nrm = f_nrm * (1.0 - w_lush[..., None]) + g_nrm * w_lush[..., None]
        rgh = f_rgh * (1.0 - w_lush) + g_rgh * w_lush

        alb = alb * (1.0 - w_straw[..., None]) + s_alb * w_straw[..., None]
        nrm = nrm * (1.0 - w_straw[..., None]) + s_nrm * w_straw[..., None]
        rgh = rgh * (1.0 - w_straw) + s_rgh * w_straw

        earth_alb = p_alb * 0.55 + m_alb * 0.45
        earth_nrm = p_nrm * 0.55 + m_nrm * 0.45
        earth_rgh = p_rgh * 0.55 + m_rgh * 0.45
        alb = alb * (1.0 - w_soil[..., None]) + earth_alb * w_soil[..., None]
        nrm = nrm * (1.0 - w_soil[..., None]) + earth_nrm * w_soil[..., None]
        rgh = rgh * (1.0 - w_soil) + earth_rgh * w_soil

        if is_arena:
            # Asymmetrical worn east vehicle wheel ruts (only if chunk is near east track bounding box)
            if x1 > 8.0 and x0 < 142.0 and y1 > -12.0 and y0 < 118.0:
                lat_d, arc_s = self._dist_to_polyline(self.east_pts, self.east_cum, wx2, wy2)
                max_s = float(self.east_cum[-1])
                # Fade cleanly at ends; widen slightly into turning apron near shed (arc_s ~ 115..148m)
                end_fade = np.clip(arc_s / 8.0, 0.0, 1.0) * np.clip((max_s - arc_s) / 18.0, 0.0, 1.0)
                turn_apron = np.exp(-((arc_s - 134.0) / 16.0) ** 2)
                half_gauge = 0.82 + 0.55 * turn_apron
                rut_w = 0.34 + 0.45 * turn_apron
                rut1 = np.exp(-((lat_d - half_gauge) / rut_w) ** 2)
                rut2 = np.exp(-((lat_d + half_gauge) / rut_w) ** 2)
                # Intermittent grassy central wear + irregular organic breakup so no painted ribbon look
                center_wear = np.exp(-(lat_d / 0.55) ** 2) * np.clip((patch_f - 0.38) * 1.4, 0.0, 0.45)
                track_wear = np.clip((rut1 + rut2 + center_wear) * end_fade * (0.65 + 0.55 * patch_f), 0.0, 0.92)
                # Subtle soil depression normal bevel along rut edges
                alb = alb * (1.0 - track_wear[..., None]) + earth_alb * track_wear[..., None]
                nrm = nrm * (1.0 - track_wear[..., None]) + earth_nrm * track_wear[..., None]
                rgh = np.clip(rgh * (1.0 - track_wear) + earth_rgh * track_wear, 0.72, 0.98)

            # Separate faint wandering west footpath to pump ruin (broken/intermittent!)
            if x0 < -8.0 and x1 > -98.0 and y1 > -10.0 and y0 < 60.0:
                lat_p, arc_p = self._dist_to_polyline(self.west_path_pts, self.west_cum, wx2, wy2)
                max_sp = float(self.west_cum[-1])
                pfade = np.clip(arc_p / 6.0, 0.0, 1.0) * np.clip((max_sp - arc_p) / 12.0, 0.0, 1.0)
                foot_w = np.exp(-(lat_p / 0.42) ** 2) * pfade * np.clip((patch_f - 0.25) * 1.1, 0.0, 0.65)
                alb = alb * (1.0 - foot_w[..., None]) + p_alb * foot_w[..., None]
                nrm = nrm * (1.0 - foot_w[..., None]) + p_nrm * foot_w[..., None]
                rgh = np.clip(rgh * (1.0 - foot_w) + p_rgh * foot_w, 0.72, 0.98)

            # Gate traffic wear around south entrance (y ~ -6, keeping +-2.5m around pad (0,0) clean!)
            if x1 > -24.0 and x0 < 24.0 and y1 > -28.0 and y0 < 12.0:
                d_gate = np.hypot(wx2 * 0.7, wy2 - (-7.5))
                d_pad = np.hypot(wx2, wy2)
                pad_protect = np.clip((d_pad - 2.6) / 2.2, 0.0, 1.0)
                g_wear = np.exp(-((d_gate / 11.0) ** 2)) * 0.45 * (0.65 + 0.50 * patch_f) * pad_protect
                alb = alb * (1.0 - g_wear[..., None]) + earth_alb * g_wear[..., None]
                nrm = nrm * (1.0 - g_wear[..., None]) + earth_nrm * g_wear[..., None]
        else:
            # Surroundings outer hillside tonal variation (sun-bleached dry ridges, olive scrub, south road)
            ridge_dry = np.clip((np.maximum(np.abs(wx2) - 360.0, np.maximum(-300.0 - wy2, wy2 - 420.0))) / 320.0, 0.0, 1.0)
            hill_patch = 0.84 + 0.30 * (dry_f - 0.48) - 0.16 * (green_f - 0.5)
            alb = alb * hill_patch[..., None]
            # Mix extra sun-bleached straw & stony earth on upper distant ridges so they never look smooth/uniform green
            ridge_mix = np.clip(ridge_dry * (0.25 + 0.65 * dry_f), 0.0, 0.70)[..., None]
            alb = alb * (1.0 - ridge_mix) + (s_alb * 0.65 + earth_alb * 0.35) * ridge_mix
            if x1 > -12.0 and x0 < 12.0 and y0 < -20.0:
                road_x = 1.6 * np.sin(wy2 * 0.013) + 0.5 * np.cos(wy2 * 0.041)
                lat_r = wx2 - road_x
                in_south = (wy2 < -25.0) & (wy2 > -520.0)
                rut_s1 = np.exp(-((lat_r - 0.85) / 0.42) ** 2)
                rut_s2 = np.exp(-((lat_r + 0.85) / 0.42) ** 2)
                center_s = np.exp(-(lat_r / 0.75) ** 2) * 0.45
                rw = np.where(in_south, np.clip((rut_s1 + rut_s2 + center_s) * (0.7 + 0.3 * dry_f), 0.0, 0.90), 0.0)
                alb = alb * (1.0 - rw[..., None]) + earth_alb * rw[..., None]
                nrm = nrm * (1.0 - rw[..., None]) + earth_nrm * rw[..., None]

        alb_u8 = np.clip(alb, 16, 240).astype(np.uint8)
        nrm_u8 = np.clip((nrm * 0.5 + 0.5) * 255.0, 0, 255).astype(np.uint8)
        rgh_u8 = np.clip(rgh * 255.0, 140, 252).astype(np.uint8)

        if res_nr != res_alb and cv2 is not None:
            nrm_u8 = cv2.resize(nrm_u8, (res_nr, res_nr), interpolation=cv2.INTER_AREA)
            rgh_u8 = cv2.resize(rgh_u8, (res_nr, res_nr), interpolation=cv2.INTER_AREA)
        rgh_rgb = np.repeat(rgh_u8[..., None], 3, axis=2)
        return alb_u8, nrm_u8, rgh_rgb


def generate_textures(tex_dir: Path, cc0_dir: Path, seed: int = 2026) -> dict[str, Path]:
    """Bake continuous world-space CC0 terrain chunks + structure & lit grass textures."""
    tex_dir.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(seed)
    paths: dict[str, Path] = {}

    def save(name: str, arr: np.ndarray, quality: int = 90) -> Path:
        p = tex_dir / name
        _save_image(p, arr, quality=quality)
        paths[name] = p
        return p

    synth = WorldFieldSynthesis(cc0_dir, seed=seed)

    # 1. Bake 11x8 = 88 continuous arena chunks (2048px on core staging/grazing chunks, 1024px elsewhere)
    cw = (ARENA_X1 - ARENA_X0) / ARENA_NX
    ch = (ARENA_Y1 - ARENA_Y0) / ARENA_NY
    for iy in range(ARENA_NY):
        y0, y1 = ARENA_Y0 + iy * ch, ARENA_Y0 + (iy + 1) * ch
        for ix in range(ARENA_NX):
            x0, x1 = ARENA_X0 + ix * cw, ARENA_X0 + (ix + 1) * cw
            # Higher resolution (~1.9 cm/texel) around staging pad & grazing hay-bale area
            hi_res = (4 <= ix <= 6 and iy <= 1) or (7 <= ix <= 8 and 1 <= iy <= 3)
            res_alb = 2048 if hi_res else 1024
            pad_alb = 8 if hi_res else 4
            res_nr = 512
            alb, nrm, rgh = synth.evaluate_chunk(x0, x1, y0, y1, res_alb, res_nr, pad_alb, is_arena=True)
            tag = f"arena_c{ix}_{iy}"
            save(f"{tag}_albedo.jpg", alb, quality=90)
            save(f"{tag}_normal.jpg", nrm, quality=88)
            save(f"{tag}_roughness.jpg", rgh, quality=85)

    # 2. Bake 4x4 = 16 continuous surroundings chunks matching arena border & breaking up hills
    sw = (SURR_X1 - SURR_X0) / SURR_NX
    sh = (SURR_Y1 - SURR_Y0) / SURR_NY
    for iy in range(SURR_NY):
        y0, y1 = SURR_Y0 + iy * sh, SURR_Y0 + (iy + 1) * sh
        for ix in range(SURR_NX):
            x0, x1 = SURR_X0 + ix * sw, SURR_X0 + (ix + 1) * sw
            alb, nrm, rgh = synth.evaluate_chunk(x0, x1, y0, y1, 1024, 512, 4, is_arena=False)
            tag = f"surr_c{ix}_{iy}"
            save(f"{tag}_albedo.jpg", alb, quality=88)
            save(f"{tag}_normal.jpg", nrm, quality=85)

    # 3. Lit Grass & Thatch Tuft Cards (CC0 palette + dilated RGB into alpha=0 to eliminate black halos)
    sample_pool = np.vstack([
        synth.green_pack[0].reshape(-1, 3)[::13],
        synth.forrest_pack[0].reshape(-1, 3)[::13],
        synth.straw_pack[0].reshape(-1, 3)[::17],
    ])
    green_pool = sample_pool[sample_pool[:, 1] >= sample_pool[:, 0] + 3]
    dry_pool = sample_pool[sample_pool[:, 1] < sample_pool[:, 0] + 3]
    if len(green_pool) == 0:
        green_pool = sample_pool
    if len(dry_pool) == 0:
        dry_pool = sample_pool

    for tname, dry_prob, tseed in [
        ("tuft_green_albedo.png", 0.30, 41),
        ("tuft_mixed_albedo.png", 0.55, 42),
        ("tuft_dry_albedo.png", 0.85, 43),
    ]:
        trng = np.random.default_rng(seed + tseed)
        timg = np.zeros((512, 512, 4), dtype=np.uint8)
        for _ in range(56):
            bx = float(np.clip(trng.normal(256.0, 84.0), 56.0, 456.0))
            lean = trng.normal(0.0, 90.0)
            bh = trng.uniform(120, 420) * max(0.32, 1.0 - abs(bx - 256.0) / 250.0)
            bw = trng.uniform(4.2, 7.8)
            pool = dry_pool if trng.random() < dry_prob else green_pool
            base_c = pool[int(trng.integers(0, len(pool)))].astype(np.float32)
            for step in range(int(bh)):
                frac = step / max(bh, 1.0)
                py = 511 - step
                px = bx + lean * (frac ** 1.45)
                half_w = bw * (1.0 - 0.86 * frac)
                ix0, ix1 = max(0, int(px - half_w)), min(512, int(px + half_w) + 1)
                if 0 <= py < 512 and ix0 < ix1:
                    # Sunlit sage/straw blades matching ground turf (never dark black spots)
                    col_here = base_c * (1.16 + 0.32 * frac) + np.array([10.0, 12.0, 6.0], dtype=np.float32)
                    timg[py, ix0:ix1, :3] = np.clip(col_here, 68, 232).astype(np.uint8)
                    timg[py, ix0:ix1, 3] = 255
        save(tname, _dilate_rgba_rgb(timg, iterations=8))

    # 4. Chain-link Fence Mesh & Galvanized Metal
    fsz = 256
    fg = np.zeros((fsz, fsz, 4), dtype=np.uint8)
    wn = fbm_2d(fsz, fsz, [(8, 0.5), (32, 0.5)], rng)
    gy_f, gx_f = np.mgrid[0:fsz, 0:fsz]
    wire = (np.abs((gx_f + gy_f) % 42 - 21) <= 2) | (np.abs((gx_f - gy_f) % 42 - 21) <= 2)
    shade = np.clip(132 + 34 * wn, 98, 188).astype(np.uint8)
    fg[wire, 0], fg[wire, 1], fg[wire, 2], fg[wire, 3] = shade[wire], shade[wire] + 2, shade[wire] + 4, 255
    save("fence_mesh_albedo.png", _dilate_rgba_rgb(fg, iterations=4))

    gn = fbm_2d(256, 256, [(6, 0.5), (24, 0.6), (64, 0.4)], rng)
    galv = np.clip(148 + 34 * gn, 108, 196).astype(np.uint8)
    save("galv_albedo.png", np.stack([galv, galv + 2, galv + 3], axis=-1))

    # 5. Leaf Sprays (dilated RGBA so mipmaps stay clean without dark fringes)
    for variant, base_col, hi_col, l_seed in [
        ("leaf_broad_albedo.png", (64, 98, 44), (118, 150, 72), 11),
        ("leaf_olive_albedo.png", (76, 102, 54), (130, 142, 82), 22),
        ("bush_albedo.png", (78, 102, 52), (134, 138, 76), 33),
    ]:
        lrng = np.random.default_rng(seed + l_seed)
        canvas = np.zeros((512, 512, 4), dtype=np.uint8)
        clusters = lrng.uniform(0.22, 0.78, (14, 2)) * 512.0
        yy_l, xx_l = np.mgrid[0:512, 0:512]
        for cx, cy in clusters:
            n_leaves = 32 if "bush" not in variant else 24
            for _ in range(n_leaves):
                lx, ly = cx + lrng.normal(0, 38), cy + lrng.normal(0, 38)
                if not (24 < lx < 488 and 24 < ly < 488):
                    continue
                rx, ry, ang = lrng.uniform(11, 22), lrng.uniform(5, 11), lrng.uniform(0, math.pi)
                ca, sa = math.cos(ang), math.sin(ang)
                x0, x1 = max(0, int(lx - 26)), min(512, int(lx + 26))
                y0, y1 = max(0, int(ly - 26)), min(512, int(ly + 26))
                dx, dy = xx_l[y0:y1, x0:x1] - lx, yy_l[y0:y1, x0:x1] - ly
                mask = (((dx * ca + dy * sa) / rx) ** 2 + ((-dx * sa + dy * ca) / ry) ** 2) <= 1.0
                t = lrng.uniform(0.0, 1.0)
                col = (np.array(base_col) * (1.0 - t) + np.array(hi_col) * t) * lrng.uniform(0.86, 1.12)
                canvas[y0:y1, x0:x1, :3][mask] = np.clip(col, 36, 195).astype(np.uint8)
                canvas[y0:y1, x0:x1, 3][mask] = 255
        save(variant, _dilate_rgba_rgb(canvas, iterations=6))

    # 6. Weathered Shed Timber & Concrete Splash Textures (derived from CC0)
    wd_alb = _load_rgb(cc0_dir / "brown_planks_04/albedo.jpg").astype(np.float32)
    # Warm weathered cedar/oak planks + lower rain/dust splash gradient (v=0 is bottom in OBJ!)
    wd_warm = np.clip(wd_alb * np.array([1.52, 1.38, 1.15], dtype=np.float32) + 8.0, 0, 255)
    h_w = wd_warm.shape[0]
    v_frac = np.linspace(1.0, 0.0, h_w, dtype=np.float32)[:, None, None]  # bottom row = 0
    dust_stain = np.exp(-((v_frac / 0.22) ** 2)) * 0.35
    wd_warm = wd_warm * (1.0 - dust_stain) + np.array([98.0, 88.0, 70.0], dtype=np.float32) * dust_stain
    save("wood_shed_albedo.jpg", wd_warm)

    return paths


# ---------------------------------------------------------------------------
# OBJ Mesh Builders
# ---------------------------------------------------------------------------

class ObjBuilder:
    """Minimal Wavefront OBJ writer with positions, UVs, and vertex normals."""

    def __init__(self) -> None:
        self.verts: list[tuple[float, float, float]] = []
        self.uvs: list[tuple[float, float]] = []
        self.norms: list[tuple[float, float, float]] = []
        self.faces: list[tuple[tuple[int, int, int], ...]] = []

    def add_vert(self, x: float, y: float, z: float) -> int:
        self.verts.append((x, y, z))
        return len(self.verts)

    def add_uv(self, u: float, v: float) -> int:
        self.uvs.append((u, v))
        return len(self.uvs)

    def add_norm(self, nx: float, ny: float, nz: float) -> int:
        ln = math.sqrt(nx * nx + ny * ny + nz * nz) or 1.0
        self.norms.append((nx / ln, ny / ln, nz / ln))
        return len(self.norms)

    def add_tri(self, a: tuple[int, int, int], b: tuple[int, int, int], c: tuple[int, int, int]) -> None:
        self.faces.append((a, b, c))

    def add_quad(
        self,
        p0: tuple[float, float, float],
        p1: tuple[float, float, float],
        p2: tuple[float, float, float],
        p3: tuple[float, float, float],
        uv_scale: tuple[float, float] = (1.0, 1.0),
        uv_rect: tuple[float, float, float, float] | None = None,
        override_normal: tuple[float, float, float] | None = None,
    ) -> None:
        if override_normal is not None:
            ni = self.add_norm(*override_normal)
        else:
            ax, ay, az = p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]
            bx, by, bz = p3[0] - p0[0], p3[1] - p0[1], p3[2] - p0[2]
            ni = self.add_norm(ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx)
        u0, v0, u1, v1 = (0.0, 0.0, uv_scale[0], uv_scale[1]) if uv_rect is None else uv_rect
        v_i = [self.add_vert(*p) for p in (p0, p1, p2, p3)]
        t_i = [self.add_uv(u0, v0), self.add_uv(u1, v0), self.add_uv(u1, v1), self.add_uv(u0, v1)]
        self.add_tri((v_i[0], t_i[0], ni), (v_i[1], t_i[1], ni), (v_i[2], t_i[2], ni))
        self.add_tri((v_i[0], t_i[0], ni), (v_i[2], t_i[2], ni), (v_i[3], t_i[3], ni))

    def add_box(
        self, cx: float, cy: float, cz: float, sx: float, sy: float, sz: float, uv_per_m: float = 0.5, yaw: float = 0.0
    ) -> None:
        hx, hy, hz = sx * 0.5, sy * 0.5, sz * 0.5
        ca, sa = math.cos(yaw), math.sin(yaw)

        def tr(lx: float, ly: float, lz: float) -> tuple[float, float, float]:
            return (cx + lx * ca - ly * sa, cy + lx * sa + ly * ca, cz + lz)

        pts = [
            tr(-hx, -hy, -hz), tr(hx, -hy, -hz), tr(hx, hy, -hz), tr(-hx, hy, -hz),
            tr(-hx, -hy, hz), tr(hx, -hy, hz), tr(hx, hy, hz), tr(-hx, hy, hz),
        ]
        self.add_quad(pts[0], pts[1], pts[5], pts[4], (sx * uv_per_m, sz * uv_per_m))
        self.add_quad(pts[2], pts[3], pts[7], pts[6], (sx * uv_per_m, sz * uv_per_m))
        self.add_quad(pts[3], pts[0], pts[4], pts[7], (sy * uv_per_m, sz * uv_per_m))
        self.add_quad(pts[1], pts[2], pts[6], pts[5], (sy * uv_per_m, sz * uv_per_m))
        self.add_quad(pts[4], pts[5], pts[6], pts[7], (sx * uv_per_m, sy * uv_per_m))
        self.add_quad(pts[3], pts[2], pts[1], pts[0], (sx * uv_per_m, sy * uv_per_m))

    def add_cylinder(
        self,
        p0: tuple[float, float, float],
        p1: tuple[float, float, float],
        r0: float,
        r1: float,
        sides: int = 8,
        uv_per_m: float = 0.5,
        cap: bool = True,
    ) -> None:
        dx, dy, dz = p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]
        length = math.sqrt(dx * dx + dy * dy + dz * dz)
        if length < 1e-6:
            return
        ux, uy, uz = dx / length, dy / length, dz / length
        ref = (0.0, 0.0, 1.0) if abs(uz) < 0.9 else (1.0, 0.0, 0.0)
        tx = uy * ref[2] - uz * ref[1]
        ty = uz * ref[0] - ux * ref[2]
        tz = ux * ref[1] - uy * ref[0]
        tn = math.sqrt(tx * tx + ty * ty + tz * tz) or 1.0
        tx, ty, tz = tx / tn, ty / tn, tz / tn
        bx, by, bz = uy * tz - uz * ty, uz * tx - ux * tz, ux * ty - uy * tx

        ring0, ring1, norms_ring = [], [], []
        for i in range(sides):
            ang = 2.0 * math.pi * i / sides
            ca, sa = math.cos(ang), math.sin(ang)
            nx, ny, nz = tx * ca + bx * sa, ty * ca + by * sa, tz * ca + bz * sa
            norms_ring.append(self.add_norm(nx, ny, nz))
            ring0.append(self.add_vert(p0[0] + nx * r0, p0[1] + ny * r0, p0[2] + nz * r0))
            ring1.append(self.add_vert(p1[0] + nx * r1, p1[1] + ny * r1, p1[2] + nz * r1))

        v_len = length * uv_per_m
        for i in range(sides):
            j = (i + 1) % sides
            u0, u1 = i / sides, (i + 1) / sides
            t00, t10, t11, t01 = self.add_uv(u0, 0.0), self.add_uv(u1, 0.0), self.add_uv(u1, v_len), self.add_uv(u0, v_len)
            self.add_tri((ring0[i], t00, norms_ring[i]), (ring0[j], t10, norms_ring[j]), (ring1[j], t11, norms_ring[j]))
            self.add_tri((ring0[i], t00, norms_ring[i]), (ring1[j], t11, norms_ring[j]), (ring1[i], t01, norms_ring[i]))

        if cap and sides >= 3:
            ntop, nbot = self.add_norm(ux, uy, uz), self.add_norm(-ux, -uy, -uz)
            ctop, cbot, tc = self.add_vert(*p1), self.add_vert(*p0), self.add_uv(0.5, 0.5)
            for i in range(sides):
                j = (i + 1) % sides
                ti = self.add_uv(0.5 + 0.5 * math.cos(2 * math.pi * i / sides), 0.5 + 0.5 * math.sin(2 * math.pi * i / sides))
                tj = self.add_uv(0.5 + 0.5 * math.cos(2 * math.pi * j / sides), 0.5 + 0.5 * math.sin(2 * math.pi * j / sides))
                self.add_tri((ctop, tc, ntop), (ring1[i], ti, ntop), (ring1[j], tj, ntop))
                self.add_tri((cbot, tc, nbot), (ring0[j], tj, nbot), (ring0[i], ti, nbot))

    def add_crossed_card(
        self,
        cx: float,
        cy: float,
        z_bot: float,
        width: float,
        height: float,
        yaw: float,
        tilt: float = 0.0,
        uv_rect: tuple[float, float, float, float] = (0.0, 0.0, 1.0, 1.0),
        up_normal: bool = False,
    ) -> None:
        hw = width * 0.5
        ca, sa = math.cos(yaw), math.sin(yaw)
        st, ct = math.sin(tilt), math.cos(tilt)
        p0 = (cx - hw * ca, cy - hw * sa, z_bot)
        p1 = (cx + hw * ca, cy + hw * sa, z_bot)
        p2 = (cx + hw * ca - height * st * sa, cy + hw * sa + height * st * ca, z_bot + height * ct)
        p3 = (cx - hw * ca - height * st * sa, cy - hw * sa + height * st * ca, z_bot + height * ct)
        nrm = (0.0, 0.0, 1.0) if up_normal else None
        self.add_quad(p0, p1, p2, p3, uv_rect=uv_rect, override_normal=nrm)

    def write(self, path: Path) -> Path:
        path.parent.mkdir(parents=True, exist_ok=True)
        lines = ["# Procedural NIDAR RescueSwarm mesh\n"]
        lines.extend(f"v {x:.4f} {y:.4f} {z:.4f}\n" for x, y, z in self.verts)
        lines.extend(f"vt {u:.5f} {v:.5f}\n" for u, v in self.uvs)
        lines.extend(f"vn {nx:.4f} {ny:.4f} {nz:.4f}\n" for nx, ny, nz in self.norms)
        lines.extend(
            f"f {a[0]}/{a[1]}/{a[2]} {b[0]}/{b[1]}/{b[2]} {c[0]}/{c[1]}/{c[2]}\n"
            for a, b, c in self.faces
        )
        path.write_text("".join(lines), encoding="utf-8")
        return path


# ---------------------------------------------------------------------------
# Terrain, Fence, Lit Grass Tufts & Weathered Structures
# ---------------------------------------------------------------------------

def _surroundings_height(x: float, y: float) -> float:
    """Exact height profile shared with Helium's surroundings_assets/generate_surroundings.py."""
    dx = max(0.0, abs(x) - 208.0)
    dy = max(0.0, -30.0 - y, y - 250.0)
    d = math.hypot(dx, dy)
    if d <= 0.0:
        return -0.015
    blend = min(1.0, d / 44.0)
    blend = blend * blend * (3.0 - 2.0 * blend)
    road_corr = (
        math.exp(-((x / 20.0) ** 2)) * math.exp(-((max(0.0, -30.0 - y) / 260.0) ** 2))
        if y < -28.0
        else 0.0
    )
    hills = (
        5.0 * math.sin(x * 0.0042 + 0.4) * math.cos(y * 0.0040 - 0.3)
        + 2.6 * math.sin((x + y) * 0.0082)
        + 1.2 * math.cos(x * 0.018 - y * 0.014)
    )
    ridge_t = max(0.0, (d - 220.0) / 560.0)
    ridge = 42.0 * (ridge_t ** 1.4) * (0.65 + 0.35 * math.sin(x * 0.0045 + y * 0.0036))
    berm = 1.4 * math.exp(-((d - 28.0) / 14.0) ** 2) * (1.0 - road_corr)
    z_out = (hills + ridge + berm) * (1.0 - 0.78 * road_corr)
    return -0.015 * (1.0 - blend) + max(-0.01, z_out) * blend


def _build_arena_chunks(mesh_dir: Path) -> dict[str, Path]:
    """Build 88 level z=0 arena chunk OBJs with inset UVs (4/1024 = 0.00390625)."""
    out: dict[str, Path] = {}
    cw = (ARENA_X1 - ARENA_X0) / ARENA_NX
    ch = (ARENA_Y1 - ARENA_Y0) / ARENA_NY
    u_in, u_out = 4.0 / 1024.0, 1020.0 / 1024.0
    for iy in range(ARENA_NY):
        y0, y1 = ARENA_Y0 + iy * ch, ARENA_Y0 + (iy + 1) * ch
        for ix in range(ARENA_NX):
            x0, x1 = ARENA_X0 + ix * cw, ARENA_X0 + (ix + 1) * cw
            b = ObjBuilder()
            b.add_quad((x0, y0, 0.0), (x1, y0, 0.0), (x1, y1, 0.0), (x0, y1, 0.0), uv_rect=(u_in, u_in, u_out, u_out))
            name = f"arena_c{ix}_{iy}.obj"
            out[name] = b.write(mesh_dir / name)
    return out


def _build_surroundings_chunks(mesh_dir: Path) -> dict[str, Path]:
    """Build 4x4 = 16 rolling surroundings chunk OBJs sharing _surroundings_height & inset UVs."""
    out: dict[str, Path] = {}
    sw = (SURR_X1 - SURR_X0) / SURR_NX
    sh = (SURR_Y1 - SURR_Y0) / SURR_NY
    u_in, u_out = 4.0 / 1024.0, 1020.0 / 1024.0
    n_sub = 34  # 34x34 grid per 700m chunk -> ~20.6m vertex spacing matching Helium
    for iy in range(SURR_NY):
        y0, y1 = SURR_Y0 + iy * sh, SURR_Y0 + (iy + 1) * sh
        for ix in range(SURR_NX):
            x0, x1 = SURR_X0 + ix * sw, SURR_X0 + (ix + 1) * sw
            b = ObjBuilder()
            xs = np.linspace(x0, x1, n_sub + 1)
            ys = np.linspace(y0, y1, n_sub + 1)
            grid_z = np.zeros((n_sub + 1, n_sub + 1), dtype=np.float32)
            for j, y in enumerate(ys):
                for i, x in enumerate(xs):
                    grid_z[j, i] = _surroundings_height(float(x), float(y))

            v_idx = np.zeros((n_sub + 1, n_sub + 1), dtype=np.int32)
            uv_idx = np.zeros((n_sub + 1, n_sub + 1), dtype=np.int32)
            n_idx = np.zeros((n_sub + 1, n_sub + 1), dtype=np.int32)
            step_x = sw / n_sub
            step_y = sh / n_sub
            for j in range(n_sub + 1):
                for i in range(n_sub + 1):
                    x, y = float(xs[i]), float(ys[j])
                    v_idx[j, i] = b.add_vert(x, y, float(grid_z[j, i]))
                    uv_idx[j, i] = b.add_uv(u_in + (i / n_sub) * (u_out - u_in), u_in + (j / n_sub) * (u_out - u_in))
                    # Sample world height directly across chunk edges so normals match continuously!
                    dzdx = (_surroundings_height(x + step_x, y) - _surroundings_height(x - step_x, y)) / (2.0 * step_x)
                    dzdy = (_surroundings_height(x, y + step_y) - _surroundings_height(x, y - step_y)) / (2.0 * step_y)
                    n_idx[j, i] = b.add_norm(-dzdx, -dzdy, 1.0)
            for j in range(n_sub):
                for i in range(n_sub):
                    a = (int(v_idx[j, i]), int(uv_idx[j, i]), int(n_idx[j, i]))
                    b_ = (int(v_idx[j, i + 1]), int(uv_idx[j, i + 1]), int(n_idx[j, i + 1]))
                    c = (int(v_idx[j + 1, i + 1]), int(uv_idx[j + 1, i + 1]), int(n_idx[j + 1, i + 1]))
                    d = (int(v_idx[j + 1, i]), int(uv_idx[j + 1, i]), int(n_idx[j + 1, i]))
                    b.add_tri(a, b_, c)
                    b.add_tri(a, c, d)
            name = f"surr_c{ix}_{iy}.obj"
            out[name] = b.write(mesh_dir / name)
    return out


def _catmull_rom_chain(pts: list[tuple[float, float]], subdivisions: int = 8) -> list[tuple[float, float]]:
    if len(pts) < 3:
        return pts
    ext = [pts[0]] + list(pts) + [pts[-1]]
    out: list[tuple[float, float]] = []
    for i in range(1, len(ext) - 2):
        p0, p1, p2, p3 = ext[i - 1], ext[i], ext[i + 1], ext[i + 2]
        for s in range(subdivisions):
            t = s / subdivisions
            t2, t3 = t * t, t * t * t
            x = 0.5 * ((2 * p1[0]) + (-p0[0] + p2[0]) * t + (2 * p0[0] - 5 * p1[0] + 4 * p2[0] - p3[0]) * t2 + (-p0[0] + 3 * p1[0] - 3 * p2[0] + p3[0]) * t3)
            y = 0.5 * ((2 * p1[1]) + (-p0[1] + p2[1]) * t + (2 * p0[1] - 5 * p1[1] + 4 * p2[1] - p3[1]) * t2 + (-p0[1] + 3 * p1[1] - 3 * p2[1] + p3[1]) * t3)
            out.append((x, y))
    out.append(pts[-1])
    return out


def _build_fence_meshes(mesh_dir: Path) -> dict[str, Path]:
    posts, rails, mesh = ObjBuilder(), ObjBuilder(), ObjBuilder()
    segments = [
        (-200.0, -6.0, -6.0, -6.0),
        (6.0, -6.0, 200.0, -6.0),
        (200.0, -6.0, 200.0, 244.0),
        (200.0, 244.0, -200.0, 244.0),
        (-200.0, 244.0, -200.0, -6.0),
    ]
    h_fence, post_spacing = 1.85, 4.0
    for x0, y0, x1, y1 in segments:
        seg_len = math.hypot(x1 - x0, y1 - y0)
        n_spans = max(1, round(seg_len / post_spacing))
        for k in range(n_spans + 1):
            t = k / n_spans
            px, py = x0 + (x1 - x0) * t, y0 + (y1 - y0) * t
            is_end = (k == 0 or k == n_spans)
            r_post = 0.055 if is_end else 0.034
            h_post = h_fence + (0.15 if is_end else 0.04)
            posts.add_cylinder((px, py, 0.0), (px, py, h_post), r_post, r_post, sides=8)
            posts.add_cylinder((px, py, 0.0), (px, py, 0.08), r_post * 2.1, r_post * 1.8, sides=8)
        rails.add_cylinder((x0, y0, h_fence - 0.04), (x1, y1, h_fence - 0.04), 0.022, 0.022, sides=6, cap=False)
        rails.add_cylinder((x0, y0, 0.10), (x1, y1, 0.10), 0.018, 0.018, sides=6, cap=False)
        mesh.add_quad((x0, y0, 0.08), (x1, y1, 0.08), (x1, y1, h_fence - 0.05), (x0, y0, h_fence - 0.05), uv_scale=(seg_len / 1.2, (h_fence - 0.13) / 1.2))

    for side in (-1.0, 1.0):
        gx, gy = side * 6.0, -6.0
        ang = math.radians(-105.0 if side < 0 else -75.0)
        gw = 5.4
        gx2, gy2 = gx + gw * math.cos(ang), gy + gw * math.sin(ang)
        rails.add_cylinder((gx, gy, 0.18), (gx2, gy2, 0.18), 0.028, 0.028, sides=6)
        rails.add_cylinder((gx, gy, 1.75), (gx2, gy2, 1.75), 0.028, 0.028, sides=6)
        rails.add_cylinder((gx, gy, 0.18), (gx, gy, 1.75), 0.032, 0.032, sides=6)
        rails.add_cylinder((gx2, gy2, 0.18), (gx2, gy2, 1.75), 0.032, 0.032, sides=6)
        rails.add_cylinder((gx, gy, 0.22), (gx2, gy2, 1.70), 0.020, 0.020, sides=6)
        mesh.add_quad((gx, gy, 0.20), (gx2, gy2, 0.20), (gx2, gy2, 1.73), (gx, gy, 1.73), uv_scale=(gw / 1.2, 1.5 / 1.2))

    return {
        "fence_posts.obj": posts.write(mesh_dir / "fence_posts.obj"),
        "fence_rails.obj": rails.write(mesh_dir / "fence_rails.obj"),
        "fence_mesh.obj": mesh.write(mesh_dir / "fence_mesh.obj"),
    }


def _build_tree_variant(mesh_dir: Path, name: str, height: float, crown_r: float, seed: int) -> tuple[Path, Path]:
    rng = np.random.default_rng(seed)
    trunk, canopy = ObjBuilder(), ObjBuilder()
    trunk_top = height * 0.52
    pts = [(0.0, 0.0, 0.0)]
    cx, cy = 0.0, 0.0
    for k in range(1, 4):
        cx += rng.uniform(-0.14, 0.14)
        cy += rng.uniform(-0.14, 0.14)
        pts.append((cx, cy, trunk_top * (k / 3.0)))

    r_base = height * 0.045
    for k in range(3):
        trunk.add_cylinder(pts[k], pts[k + 1], r_base * (1.0 - 0.22 * k), r_base * (1.0 - 0.22 * (k + 1)), sides=7, uv_per_m=0.8)

    n_limbs = 6
    branch_anchors: list[tuple[float, float, float]] = []
    for i in range(n_limbs):
        az = (2.0 * math.pi * i / n_limbs) + rng.uniform(-0.35, 0.35)
        start_z = trunk_top * rng.uniform(0.68, 0.98)
        lx0, ly0 = cx * 0.8, cy * 0.8
        reach = crown_r * rng.uniform(0.55, 0.85)
        end_z = start_z + height * rng.uniform(0.18, 0.34)
        lx1, ly1 = lx0 + math.cos(az) * reach, ly0 + math.sin(az) * reach
        trunk.add_cylinder((lx0, ly0, start_z), (lx1, ly1, end_z), r_base * 0.38, r_base * 0.14, sides=6)
        branch_anchors.append((lx1, ly1, end_z))
        az2 = az + rng.uniform(-0.7, 0.7)
        mx, my, mz = (lx0 + lx1) * 0.55, (ly0 + ly1) * 0.55, (start_z + end_z) * 0.55
        lx2, ly2, lz2 = mx + math.cos(az2) * reach * 0.55, my + math.sin(az2) * reach * 0.55, mz + height * rng.uniform(0.14, 0.26)
        trunk.add_cylinder((mx, my, mz), (lx2, ly2, lz2), r_base * 0.22, r_base * 0.09, sides=5)
        branch_anchors.append((lx2, ly2, lz2))

    branch_anchors.extend([(cx, cy, height * 0.84), (cx + 0.3, cy - 0.2, height * 0.74)])
    card_w, card_h = crown_r * 0.95, crown_r * 0.85
    for ax, ay, az in branch_anchors:
        for _ in range(3):
            canopy.add_crossed_card(
                ax + rng.uniform(-0.45, 0.45),
                ay + rng.uniform(-0.45, 0.45),
                az + rng.uniform(-card_h * 0.45, -card_h * 0.15),
                card_w * rng.uniform(0.78, 1.15),
                card_h * rng.uniform(0.78, 1.12),
                rng.uniform(0, math.pi),
                rng.uniform(-0.55, 0.55),
                up_normal=True,
            )
    return trunk.write(mesh_dir / f"{name}_trunk.obj"), canopy.write(mesh_dir / f"{name}_canopy.obj")


def _build_bush_and_tufts(mesh_dir: Path) -> dict[str, Path]:
    rng = np.random.default_rng(707)
    out: dict[str, Path] = {}

    for bname, w, h, cards in [("bush_a", 1.8, 1.4, 7), ("bush_b", 1.2, 0.95, 5)]:
        b = ObjBuilder()
        for k in range(cards):
            b.add_crossed_card(
                rng.uniform(-0.25, 0.25),
                rng.uniform(-0.25, 0.25),
                0.0,
                w * rng.uniform(0.8, 1.1),
                h * rng.uniform(0.8, 1.1),
                (math.pi * k / cards) + rng.uniform(-0.2, 0.2),
                rng.uniform(-0.35, 0.35),
                up_normal=True,
            )
        out[f"{bname}.obj"] = b.write(mesh_dir / f"{bname}.obj")

    # Lit grass & thatch tufts with upward normals (0,0,1) and natural radial edge falloff
    for tname, rad_max, h_lo, h_hi, count, tseed in [
        ("tuft_patch_green.obj", 4.6, 0.08, 0.21, 36, 1),
        ("tuft_patch_mixed.obj", 5.2, 0.08, 0.20, 42, 2),
        ("tuft_patch_dry.obj", 4.6, 0.10, 0.23, 32, 3),
    ]:
        trng = np.random.default_rng(800 + tseed)
        tb = ObjBuilder()
        hubs = [(trng.uniform(-rad_max * 0.65, rad_max * 0.65), trng.uniform(-rad_max * 0.65, rad_max * 0.65)) for _ in range(7)]
        for idx in range(count):
            hx, hy = hubs[idx % len(hubs)]
            tx = hx + trng.normal(0.0, 0.95)
            ty = hy + trng.normal(0.0, 0.95)
            dist_frac = min(1.0, math.hypot(tx, ty) / (rad_max * 1.1))
            falloff = 1.0 - 0.45 * dist_frac
            tw = trng.uniform(0.30, 0.52) * falloff
            th = trng.uniform(h_lo, h_hi) * falloff
            base_yaw = trng.uniform(0, math.pi)
            for c in range(2):
                tilt = trng.uniform(0.28, 0.55) * (1.0 if c == 0 else -1.0)
                tb.add_crossed_card(tx, ty, -0.015, tw, th, base_yaw + c * 1.15, tilt=tilt, up_normal=True)
        out[tname] = tb.write(mesh_dir / tname)

    return out


def _build_structures(mesh_dir: Path) -> dict[str, Path]:
    out: dict[str, Path] = {}

    # 1. Weathered Open-Front Field Shed with proud posts, shadow gaps, eaves, rafter tails & fascia
    shed_conc, shed_wood, shed_trim, shed_roof = ObjBuilder(), ObjBuilder(), ObjBuilder(), ObjBuilder()
    shed_conc.add_box(0.0, 0.0, 0.06, 6.9, 4.7, 0.12, uv_per_m=0.4)  # Concrete slab + apron
    # Recessed plank walls (set slightly inward from corner/mid posts for real shadow gaps)
    shed_wood.add_box(0.0, 1.88, 1.30, 6.04, 0.08, 2.36, uv_per_m=0.45)    # Back wall
    shed_wood.add_box(-2.98, 0.0, 1.30, 0.08, 3.84, 2.36, uv_per_m=0.45)   # West wall
    shed_wood.add_box(2.98, 0.0, 1.30, 0.08, 3.84, 2.36, uv_per_m=0.45)    # East wall
    # Interior supply crates inside open bay
    shed_wood.add_box(-1.6, 0.85, 0.52, 0.9, 0.8, 0.8, uv_per_m=0.9, yaw=0.12)
    shed_wood.add_box(-0.5, 1.10, 0.42, 0.7, 0.7, 0.6, uv_per_m=0.9, yaw=-0.2)
    # Proud structural timber corner/mid posts, front header beam, and projecting eaves rafter tails
    for px in (-3.06, 0.0, 3.06):
        for py in (-1.94, 1.94):
            h = 2.94 if py < 0 else 2.40
            shed_trim.add_box(px, py, 0.12 + h * 0.5, 0.18, 0.18, h, uv_per_m=0.7)
    shed_trim.add_box(0.0, -1.94, 2.96, 6.32, 0.16, 0.20, uv_per_m=0.5)   # Front header beam
    for rx in np.linspace(-3.15, 3.15, 7):
        # Angled eave rafter tails beneath the sloped roof
        shed_trim.add_box(float(rx), -2.20, 3.06, 0.09, 0.60, 0.14, uv_per_m=0.8)
        shed_trim.add_box(float(rx), 2.20, 2.48, 0.09, 0.56, 0.14, uv_per_m=0.8)
    # Sloped corrugated metal roof + fascia trim edges
    shed_roof.add_quad((-3.48, -2.42, 3.18), (3.48, -2.42, 3.18), (3.48, 2.42, 2.54), (-3.48, 2.42, 2.54), uv_scale=(3.2, 2.2))
    shed_roof.add_quad((-3.48, 2.42, 2.50), (3.48, 2.42, 2.50), (3.48, -2.42, 3.14), (-3.48, -2.42, 3.14), uv_scale=(3.2, 2.2))
    shed_trim.add_box(0.0, -2.44, 3.14, 7.00, 0.06, 0.12, uv_per_m=0.6)   # Front eave fascia
    shed_trim.add_box(0.0, 2.44, 2.50, 7.00, 0.06, 0.12, uv_per_m=0.6)    # Rear eave fascia
    out["shed_conc.obj"] = shed_conc.write(mesh_dir / "shed_conc.obj")
    out["shed_wood.obj"] = shed_wood.write(mesh_dir / "shed_wood.obj")
    out["shed_trim.obj"] = shed_trim.write(mesh_dir / "shed_trim.obj")
    out["shed_roof.obj"] = shed_roof.write(mesh_dir / "shed_roof.obj")

    # 2. Weathered Shipping Container
    cont_body, cont_trim = ObjBuilder(), ObjBuilder()
    cont_trim.add_box(-2.4, 0.0, 0.08, 0.25, 2.5, 0.16)
    cont_trim.add_box(2.4, 0.0, 0.08, 0.25, 2.5, 0.16)
    cont_body.add_box(0.0, 0.0, 0.16 + 1.295, 5.98, 2.38, 2.52, uv_per_m=0.6)
    for cx in (-2.99, 2.99):
        for cy in (-1.19, 1.19):
            cont_trim.add_box(cx, cy, 0.16 + 1.295, 0.14, 0.14, 2.59)
    for cy in (-1.19, 1.19):
        cont_trim.add_box(0.0, cy, 0.22, 6.06, 0.12, 0.12)
        cont_trim.add_box(0.0, cy, 0.16 + 2.53, 6.06, 0.12, 0.12)
    for dy in (-0.42, -0.18, 0.18, 0.42):
        cont_trim.add_cylinder((3.03, dy, 0.28), (3.03, dy, 2.60), 0.022, 0.022, sides=6)
    out["container_body.obj"] = cont_body.write(mesh_dir / "container_body.obj")
    out["container_trim.obj"] = cont_trim.write(mesh_dir / "container_trim.obj")

    # 3. Masonry / Concrete Pump Ruin
    ruin_conc, ruin_wood = ObjBuilder(), ObjBuilder()
    ruin_conc.add_box(0.0, 0.0, 0.07, 4.8, 4.0, 0.14, uv_per_m=0.5)
    ruin_conc.add_box(0.0, 1.7, 1.25, 4.4, 0.24, 2.2, uv_per_m=0.5)
    ruin_conc.add_box(-2.08, 0.0, 1.15, 0.24, 3.6, 2.0, uv_per_m=0.5)
    ruin_conc.add_box(2.08, 0.5, 0.90, 0.24, 2.5, 1.5, uv_per_m=0.5)
    ruin_conc.add_box(-1.1, -1.68, 0.80, 2.0, 0.24, 1.3, uv_per_m=0.5)
    for rx in (-1.7, -0.85, 0.0, 0.85):
        ruin_wood.add_box(rx, 0.3, 2.32, 0.12, 3.4, 0.16, uv_per_m=0.8)
    out["ruin_conc.obj"] = ruin_conc.write(mesh_dir / "ruin_conc.obj")
    out["ruin_wood.obj"] = ruin_wood.write(mesh_dir / "ruin_wood.obj")

    # 4. Water Tank Tower
    tower_steel, tower_tank = ObjBuilder(), ObjBuilder()
    leg_xy = [(-0.95, -0.95), (0.95, -0.95), (0.95, 0.95), (-0.95, 0.95)]
    top_xy = [(-0.78, -0.78), (0.78, -0.78), (0.78, 0.78), (-0.78, 0.78)]
    for (x0, y0), (x1, y1) in zip(leg_xy, top_xy):
        tower_steel.add_cylinder((x0, y0, 0.0), (x1, y1, 2.6), 0.055, 0.05, sides=6)
    tower_steel.add_box(0.0, 0.0, 2.65, 2.0, 2.0, 0.10)
    for idx in range(4):
        a0, b0, b1 = leg_xy[idx], leg_xy[(idx + 1) % 4], top_xy[(idx + 1) % 4]
        tower_steel.add_cylinder((a0[0], a0[1], 1.3), (b0[0], b0[1], 1.3), 0.025, 0.025, sides=5)
        tower_steel.add_cylinder((a0[0], a0[1], 0.2), (b1[0], b1[1], 2.55), 0.020, 0.020, sides=5)
    tower_tank.add_cylinder((0.0, 0.0, 2.70), (0.0, 0.0, 4.35), 0.85, 0.85, sides=16, uv_per_m=0.6)
    out["tower_steel.obj"] = tower_steel.write(mesh_dir / "tower_steel.obj")
    out["tower_tank.obj"] = tower_tank.write(mesh_dir / "tower_tank.obj")

    # 5. Telemetry / Weather Mast
    mast_steel, mast_base = ObjBuilder(), ObjBuilder()
    mast_base.add_box(0.0, 0.0, 0.08, 1.3, 1.3, 0.16, uv_per_m=0.8)
    mast_steel.add_cylinder((0.0, 0.0, 0.16), (0.0, 0.0, 8.2), 0.09, 0.045, sides=8)
    mast_steel.add_cylinder((-0.65, 0.0, 7.8), (0.65, 0.0, 7.8), 0.025, 0.025, sides=6)
    mast_steel.add_box(0.0, -0.18, 2.4, 0.55, 0.28, 0.70)
    out["mast_steel.obj"] = mast_steel.write(mesh_dir / "mast_steel.obj")
    out["mast_base.obj"] = mast_base.write(mesh_dir / "mast_base.obj")

    return out


def ensure_assets(world_dir: Path, force: bool = False) -> dict[str, dict[str, Path]]:
    """Build offline continuous terrain chunks, CC0 structures, and lit grass assets."""
    assets_dir = world_dir / "assets"
    tex_dir = assets_dir / "textures"
    mesh_dir = assets_dir / "meshes"
    cc0_dir = assets_dir / "cc0"

    if not (cc0_dir / "grass_ground/albedo.jpg").exists():
        raise FileNotFoundError(f"Missing local CC0 texture pack under {cc0_dir}")

    if force or not (tex_dir / "arena_c10_7_albedo.jpg").exists() or not (tex_dir / "surr_c3_3_albedo.jpg").exists() or not (tex_dir / "wood_shed_albedo.jpg").exists():
        textures = generate_textures(tex_dir, cc0_dir)
    else:
        textures = {p.name: p for p in tex_dir.glob("*") if p.is_file()}

    if force or not (mesh_dir / "arena_c10_7.obj").exists() or not (mesh_dir / "surr_c3_3.obj").exists() or not (mesh_dir / "shed_trim.obj").exists():
        meshes: dict[str, Path] = {}
        meshes.update(_build_arena_chunks(mesh_dir))
        meshes.update(_build_surroundings_chunks(mesh_dir))
        meshes.update(_build_fence_meshes(mesh_dir))
        for tname, h, cr, sd in [("tree_a", 8.6, 3.6, 101), ("tree_b", 10.8, 3.0, 202), ("tree_c", 5.2, 2.3, 303)]:
            tr_p, ca_p = _build_tree_variant(mesh_dir, tname, h, cr, sd)
            meshes[tr_p.name], meshes[ca_p.name] = tr_p, ca_p
        meshes.update(_build_bush_and_tufts(mesh_dir))
        meshes.update(_build_structures(mesh_dir))
    else:
        meshes = {p.name: p for p in mesh_dir.glob("*") if p.is_file()}

    return {"textures": textures, "meshes": meshes}
