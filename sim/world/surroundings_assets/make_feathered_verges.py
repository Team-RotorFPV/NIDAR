"""Generate organic RGBA alpha-feathered verge textures from existing CC0 field photos.

Creates ragged, broken, irregular transition edges (zero straight lines, zero polygon borders)
for blending hedgerow feet, ditches, and field margins naturally onto the base meadow.
"""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt, gaussian_filter

HERE = Path(__file__).resolve().parent
TEX_DIR = HERE / "textures"


def _fbm(sz: int, seed: int, octaves) -> np.ndarray:
    rng = np.random.default_rng(seed)
    acc = np.zeros((sz, sz), dtype=np.float32)
    ws = 0.0
    for sig, amp in octaves:
        n = gaussian_filter(rng.standard_normal((sz, sz)).astype(np.float32), sigma=sig, mode="reflect")
        n /= max(float(n.std()), 1e-6)
        acc += n * amp
        ws += amp
    acc /= max(ws, 1e-6)
    lo, hi = np.percentile(acc, [2.0, 98.0])
    return np.clip((acc - lo) / max(hi - lo, 1e-6), 0.0, 1.0)


def _bleed(rgb: np.ndarray, alpha: np.ndarray) -> np.ndarray:
    op = alpha > 24
    if op.all() or not op.any():
        return rgb
    _, idx = distance_transform_edt(~op, return_indices=True)
    out = rgb.copy()
    out[~op] = rgb[idx[0][~op], idx[1][~op]]
    return out


def make_feathered_patch(src_name: str, out_name: str, seed: int, rgb_tint=(1.0, 1.0, 1.0), coverage: float = 0.48) -> None:
    sz = 512
    src = np.asarray(Image.open(TEX_DIR / src_name).convert("RGB").resize((sz, sz), Image.Resampling.LANCZOS), dtype=np.float32)
    src[..., 0] *= rgb_tint[0]
    src[..., 1] *= rgb_tint[1]
    src[..., 2] *= rgb_tint[2]
    src = np.clip(src, 14, 224).astype(np.uint8)

    yy, xx = np.mgrid[0:sz, 0:sz]
    nx = (xx / float(sz - 1)) * 2.0 - 1.0
    ny = (yy / float(sz - 1)) * 2.0 - 1.0
    r = np.hypot(nx, ny)
    # Soft radial envelope guaranteed 0.0 at every border pixel (zero hard quad edges!)
    radial = np.clip((0.92 - r) / 0.48, 0.0, 1.0) ** 1.3
    n_coarse = _fbm(sz, seed, ((42.0, 0.55), (16.0, 0.30), (5.0, 0.15)))
    n_fine = _fbm(sz, seed + 19, ((6.0, 0.6), (2.0, 0.4)))
    raw_a = radial * (0.35 + 0.85 * n_coarse) * (0.55 + 0.55 * n_fine)
    # Threshold softly to create sparse broken ragged grass/weed/soil clumps!
    lo = float(np.quantile(raw_a[radial > 0.05], 1.0 - coverage))
    alpha_f = np.clip((raw_a - lo) / 0.24, 0.0, 1.0)
    alpha_u8 = np.clip(alpha_f * 255.0, 0, 255).astype(np.uint8)
    # Hard-zero outer border pixels
    alpha_u8[:8, :] = 0
    alpha_u8[-8:, :] = 0
    alpha_u8[:, :8] = 0
    alpha_u8[:, -8:] = 0

    rgb_bled = _bleed(src, alpha_u8)
    Image.fromarray(np.dstack([rgb_bled, alpha_u8]), mode="RGBA").save(TEX_DIR / out_name, optimize=True)
    print(f"Created {out_name}: opaque={float((alpha_u8 > 128).mean()):.2f}")


def main() -> None:
    make_feathered_patch("field_withered_albedo.png", "verge_dry_feathered.png", seed=801, rgb_tint=(0.90, 0.98, 0.86), coverage=0.44)
    make_feathered_patch("field_soil_albedo.png", "verge_soil_feathered.png", seed=802, rgb_tint=(1.12, 1.24, 1.12), coverage=0.34)


if __name__ == "__main__":
    main()
