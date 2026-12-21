"""Extract real individual scanned leaves from Poly Haven CC0 atlases and compose
three natural branching RGBA alpha-cutout branch sprays for trees and hedgerows.

Reads raw downloaded Poly Haven atlases from raw_cache/ (or downloads if missing) and
writes crisp 512x512 RGBA cutouts into textures/:
  - leaf_broad_cutout.png  (warm green oak/ash broadleaf canopy spray)
  - leaf_olive_cutout.png  (lighter olive-eucalypt/willow dappled spray)
  - shrub_cutout.png       (dense darker hedgerow/hawthorn scrub spray)
"""

from __future__ import annotations

import io
import math
import urllib.request
from pathlib import Path
from typing import List, Tuple

import numpy as np
from PIL import Image, ImageDraw
from scipy.ndimage import distance_transform_edt, label

HERE = Path(__file__).resolve().parent
TEX_DIR = HERE / "textures"
UA = {"User-Agent": "NIDAR-Sim/1.0 (CC0 offline world assets)"}

OLIVE_RGB_URL = "https://dl.polyhaven.org/file/ph-assets/Models/png/1k/island_tree_01/island_tree_01_leaves_diff_1k.png"
BROAD_RGB_URL = "https://dl.polyhaven.org/file/ph-assets/Models/png/1k/tree_small_02/tree_small_02_leaves_diff_1k.png"
BROAD_ALPHA_URL = "https://dl.polyhaven.org/file/ph-assets/Models/jpg/1k/tree_small_02/tree_small_02_leaves_alpha_1k.jpg"


def _fetch(url: str) -> bytes:
    req = urllib.request.Request(url, headers=UA)
    with urllib.request.urlopen(req, timeout=30) as resp:
        return resp.read()


def _extract_sprites(rgba: np.ndarray, min_area: int = 1200, max_x_frac: float = 0.85, max_aspect: float = 3.5) -> List[Image.Image]:
    """Segment individual clean leaf cutouts from a Poly Haven RGBA atlas."""
    h, w, _ = rgba.shape
    mask = rgba[..., 3] > 140
    # Exclude UV-border bleed blobs at far right (e.g., tree_small_02 trunk bleed)
    mask[:, int(w * max_x_frac):] = False
    labeled, n = label(mask)
    sprites: List[Image.Image] = []
    for i in range(1, n + 1):
        ys, xs = np.nonzero(labeled == i)
        area = len(ys)
        if area < min_area or area > (h * w * 0.14):
            continue
        y0, y1 = int(ys.min()), int(ys.max()) + 1
        x0, x1 = int(xs.min()), int(xs.max()) + 1
        bh, bw = y1 - y0, x1 - x0
        if bh < 20 or bw < 20:
            continue
        aspect = max(bh, bw) / max(min(bh, bw), 1)
        if aspect > max_aspect:
            continue
        crop = rgba[y0:y1, x0:x1].copy()
        crop_m = (labeled[y0:y1, x0:x1] == i)
        crop[..., 3] = np.where(crop_m, crop[..., 3], 0)
        # Skip overly flat brown/twig-only fragments (require real green-ish leaves!)
        rgb_m = crop[crop_m, :3].astype(np.float32)
        if float(rgb_m[:, 1].mean()) < float(rgb_m[:, 0].mean()) * 0.90:
            continue
        sprites.append(Image.fromarray(crop, mode="RGBA"))
    return sprites


def _bleed_rgb_into_transparent(rgba: np.ndarray) -> np.ndarray:
    rgb = rgba[..., :3]
    alpha = rgba[..., 3]
    opaque = alpha > 40
    if opaque.all() or not opaque.any():
        return rgba
    _, idx = distance_transform_edt(~opaque, return_indices=True)
    out = rgba.copy()
    out[..., :3][~opaque] = rgb[idx[0][~opaque], idx[1][~opaque]]
    return out


def _compose_spray(
    sprites: List[Image.Image],
    out_path: Path,
    seed: int,
    branches: List[List[Tuple[int, int]]],
    n_leaves: int,
    leaf_scale_range: Tuple[float, float],
    rgb_tint: Tuple[float, float, float],
    twig_color: Tuple[int, int, int] = (74, 58, 42),
    spread: float = 52.0,
) -> None:
    sz = 512
    rng = np.random.default_rng(seed)
    canvas = Image.new("RGBA", (sz, sz), (0, 0, 0, 0))
    td = ImageDraw.Draw(canvas)

    # Organic tapering woody twig skeleton
    anchors: List[Tuple[float, float, float]] = []
    for bi, pts in enumerate(branches):
        base_w = 10 if bi == 0 else (7 if bi < 3 else 5)
        for k in range(len(pts) - 1):
            w = max(2, int(round(base_w * (1.0 - 0.65 * (k / max(1, len(pts) - 1))))))
            td.line((pts[k][0], pts[k][1], pts[k + 1][0], pts[k + 1][1]), fill=(*twig_color, 255), width=w)
            dx = pts[k + 1][0] - pts[k][0]
            dy = pts[k + 1][1] - pts[k][1]
            ang = math.degrees(math.atan2(dy, dx))
            for frac in (0.35, 0.72, 1.0):
                anchors.append((pts[k][0] + dx * frac, pts[k][1] + dy * frac, ang))

    # Stamp real scanned leaves in two depth layers (darker back leaves, brighter sunlit outer leaves)
    for li in range(n_leaves):
        sp = sprites[int(rng.integers(0, len(sprites)))]
        ax, ay, base_ang = anchors[int(rng.integers(0, len(anchors)))]
        # Rotate leaf away from twig direction naturally
        rot = -base_ang + float(rng.uniform(-78.0, 78.0)) - 90.0
        scale = float(rng.uniform(*leaf_scale_range))
        lw = max(18, int(round(sp.width * scale)))
        lh = max(18, int(round(sp.height * scale)))
        leaf = sp.resize((lw, lh), Image.Resampling.LANCZOS)
        # Depth tone shading + slight organic leaf hue variation
        layer_gain = float(rng.uniform(0.68, 0.90)) if li < n_leaves * 0.45 else float(rng.uniform(0.92, 1.18))
        arr = np.asarray(leaf, dtype=np.float32)
        arr[..., 0] *= rgb_tint[0] * layer_gain * float(rng.uniform(0.92, 1.08))
        arr[..., 1] *= rgb_tint[1] * layer_gain * float(rng.uniform(0.94, 1.06))
        arr[..., 2] *= rgb_tint[2] * layer_gain * float(rng.uniform(0.90, 1.06))
        arr[..., :3] = np.clip(arr[..., :3], 10, 232)
        leaf = Image.fromarray(arr.astype(np.uint8), mode="RGBA").rotate(rot, resample=Image.Resampling.BICUBIC, expand=True)

        px = int(round(ax + rng.uniform(-spread, spread) - leaf.width * 0.5))
        py = int(round(ay + rng.uniform(-spread, spread) - leaf.height * 0.5))
        # Keep spray cleanly inside 512x512 margins so card edges never clip flat!
        px = max(6, min(sz - leaf.width - 6, px))
        py = max(6, min(sz - leaf.height - 6, py))
        canvas.alpha_composite(leaf, (px, py))

    out_arr = np.asarray(canvas, dtype=np.uint8).copy()
    # Sharpen silhouette alpha slightly for crisp ogre2 alpha-cutout without wispy blur
    out_arr[..., 3] = np.where(out_arr[..., 3] > 110, 255, 0).astype(np.uint8)
    out_arr = _bleed_rgb_into_transparent(out_arr)
    Image.fromarray(out_arr, mode="RGBA").save(out_path, optimize=True)
    opaque_frac = float((out_arr[..., 3] > 128).mean())
    print(f"  -> {out_path.name}: opaque={opaque_frac:.2f}, size={out_path.stat().st_size // 1024} KB")


def main() -> None:
    TEX_DIR.mkdir(parents=True, exist_ok=True)
    print("Fetching raw Poly Haven CC0 leaf atlases...")
    # 1. island_tree_01 (8 gorgeous veined olive-green leaves)
    olive_im = Image.open(io.BytesIO(_fetch(OLIVE_RGB_URL))).convert("RGBA")
    olive_sprites = _extract_sprites(np.asarray(olive_im), min_area=1800, max_x_frac=0.95)
    print(f"  Extracted {len(olive_sprites)} real leaf sprites from island_tree_01")

    # 2. tree_small_02 (crisp broadleaf oak/ash leaves + alpha mask)
    broad_rgb = np.asarray(Image.open(io.BytesIO(_fetch(BROAD_RGB_URL))).convert("RGB"), dtype=np.uint8)
    broad_a = np.asarray(Image.open(io.BytesIO(_fetch(BROAD_ALPHA_URL))).convert("L"), dtype=np.uint8)
    broad_rgba = np.dstack([broad_rgb, broad_a])
    broad_sprites = _extract_sprites(broad_rgba, min_area=2000, max_x_frac=0.72)
    print(f"  Extracted {len(broad_sprites)} real leaf sprites from tree_small_02")

    assert len(olive_sprites) >= 4 and len(broad_sprites) >= 4, "Too few extracted leaf sprites!"

    # Natural branching twig layouts (origin at bottom center 256, 488 -> fanning upward/outward)
    br_broad = [
        [(256, 486), (250, 360), (236, 224), (244, 108)],
        [(250, 360), (168, 286), (98, 208)],
        [(250, 344), (344, 272), (414, 196)],
        [(236, 232), (144, 162), (96, 118)],
        [(238, 214), (338, 152), (392, 110)],
    ]
    br_olive = [
        [(256, 486), (264, 348), (242, 216), (222, 112)],
        [(264, 348), (156, 282), (88, 228)],
        [(260, 326), (366, 260), (428, 186)],
        [(242, 220), (332, 146), (380, 96)],
        [(240, 208), (154, 148), (116, 102)],
    ]
    br_shrub = [
        [(256, 486), (244, 372), (218, 240), (206, 138)],
        [(256, 486), (288, 356), (344, 244), (386, 156)],
        [(256, 466), (166, 360), (104, 264)],
        [(244, 372), (318, 280), (396, 248)],
        [(218, 268), (148, 206), (112, 168)],
    ]

    # Use the spotless real scanned leaves from island_tree_01 (tree_small_02 had baked UV bleed spikes)
    # with distinct branching geometry, density, and species-realistic daylight tinting per cutout!
    _compose_spray(olive_sprites, TEX_DIR / "leaf_broad_cutout.png", seed=101, branches=br_broad, n_leaves=64, leaf_scale_range=(0.24, 0.39), rgb_tint=(0.82, 1.04, 0.80), twig_color=(68, 54, 38), spread=46.0)
    _compose_spray(olive_sprites, TEX_DIR / "leaf_olive_cutout.png", seed=202, branches=br_olive, n_leaves=52, leaf_scale_range=(0.24, 0.40), rgb_tint=(1.04, 1.05, 0.86), twig_color=(78, 64, 44), spread=48.0)
    _compose_spray(olive_sprites, TEX_DIR / "shrub_cutout.png", seed=303, branches=br_shrub, n_leaves=82, leaf_scale_range=(0.21, 0.36), rgb_tint=(0.74, 0.90, 0.68), twig_color=(58, 48, 34), spread=56.0)


if __name__ == "__main__":
    main()
