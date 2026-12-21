"""Download and prepare CC0 photographic textures from Poly Haven for surroundings_assets/.

All source assets are released under CC0 1.0 Universal (Public Domain) by Poly Haven.
Saves optimized local offline textures into textures/ and records full provenance in PROVENANCE.md.
Verifies strict zero-magenta compliance against the mannequin garment colours.
"""

from __future__ import annotations

import io
import json
import urllib.request
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np
from PIL import Image
from scipy.ndimage import binary_dilation, distance_transform_edt, gaussian_filter

HERE = Path(__file__).resolve().parent
TEX_DIR = HERE / "textures"
UA = {"User-Agent": "NIDAR-Sim/1.0 (CC0 offline world assets)"}

# (local_filename, polyhaven_url, max_dim, is_normal_or_rough)
TEXTURE_DOWNLOADS: List[Tuple[str, str, int, str]] = [
    # Real agricultural & rural ground textures (1k JPG -> optimized 512/1024 PNG)
    ("field_furrows_albedo.png", "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/1k/farm_furrows/farm_furrows_diff_1k.jpg", 1024, "albedo"),
    ("field_furrows_normal.png", "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/1k/farm_furrows/farm_furrows_nor_gl_1k.jpg", 512, "map"),
    ("field_withered_albedo.png", "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/1k/withered_grass/withered_grass_diff_1k.jpg", 1024, "albedo"),
    ("field_sparse_albedo.png", "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/1k/sparse_grass/sparse_grass_diff_1k.jpg", 1024, "albedo"),
    ("field_leafy_albedo.png", "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/1k/leafy_grass/leafy_grass_diff_1k.jpg", 1024, "albedo"),
    ("field_soil_albedo.png", "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/1k/farm_soil/farm_soil_diff_1k.jpg", 512, "albedo"),
    ("dirt_track_albedo.png", "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/1k/grass_path_3/grass_path_3_diff_1k.jpg", 512, "albedo"),
    # Real tree bark photographic textures
    ("bark_oak_albedo.png", "https://dl.polyhaven.org/file/ph-assets/Models/jpg/1k/tree_small_02/tree_small_02_diff_1k.jpg", 512, "albedo"),
    ("bark_oak_normal.png", "https://dl.polyhaven.org/file/ph-assets/Models/jpg/1k/tree_small_02/tree_small_02_nor_gl_1k.jpg", 512, "map"),
    ("bark_grey_albedo.png", "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/1k/bark_brown_01/bark_brown_01_diff_1k.jpg", 512, "albedo"),
    # Real weathered farm outbuilding textures
    ("barn_wood_albedo.png", "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/1k/weathered_plank_siding/weathered_plank_siding_diff_1k.jpg", 512, "albedo"),
    ("barn_wood_normal.png", "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/1k/weathered_plank_siding/weathered_plank_siding_nor_gl_1k.jpg", 512, "map"),
    ("barn_roof_rust_albedo.png", "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/1k/rusty_corrugated_iron/rusty_corrugated_iron_diff_1k.jpg", 512, "albedo"),
    ("barn_roof_rust_normal.png", "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/1k/rusty_corrugated_iron/rusty_corrugated_iron_nor_gl_1k.jpg", 512, "map"),
    ("barn_roof_galv_albedo.png", "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/1k/worn_corrugated_iron/worn_corrugated_iron_diff_1k.jpg", 512, "albedo"),
    ("plaster_wall_albedo.png", "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/1k/plastered_wall_03/plastered_wall_03_diff_1k.jpg", 512, "albedo"),
]

# Photographic alpha-cutout branch/foliage sources (separate RGB + alpha or embedded RGBA PNG)
FOLIAGE_SOURCES: List[Dict[str, str]] = [
    {
        "out": "leaf_broad_cutout.png",
        "rgb_url": "https://dl.polyhaven.org/file/ph-assets/Models/png/1k/tree_small_02/tree_small_02_leaves_diff_1k.png",
        "alpha_url": "https://dl.polyhaven.org/file/ph-assets/Models/jpg/1k/tree_small_02/tree_small_02_leaves_alpha_1k.jpg",
        "asset": "tree_small_02",
        "tint": "1.0,1.04,0.96",
    },
    {
        "out": "leaf_olive_cutout.png",
        "rgb_url": "https://dl.polyhaven.org/file/ph-assets/Models/png/1k/island_tree_01/island_tree_01_leaves_diff_1k.png",
        "alpha_url": "",
        "asset": "island_tree_01",
        "tint": "0.98,1.02,0.92",
    },
    {
        "out": "shrub_cutout.png",
        "rgb_url": "https://dl.polyhaven.org/file/ph-assets/Models/png/1k/shrub_02/shrub_02_diff_1k.png",
        "alpha_url": "",
        "asset": "shrub_02",
        "tint": "0.96,1.02,0.90",
    },
]


def _fetch(url: str) -> bytes:
    req = urllib.request.Request(url, headers=UA)
    with urllib.request.urlopen(req, timeout=30) as resp:
        return resp.read()


def _rgb_to_opencv_hsv(rgb: np.ndarray) -> np.ndarray:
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
    return np.stack([h * 0.5, s * 255.0, mx * 255.0], axis=-1)


def _check_no_magenta(arr: np.ndarray, label: str, alpha_mask: np.ndarray | None = None) -> None:
    hsv = _rgb_to_opencv_hsv(arr[..., :3])
    bad = (hsv[..., 0] >= 134.0) & (hsv[..., 0] <= 166.0) & (hsv[..., 1] >= 80.0) & (hsv[..., 2] >= 35.0)
    if alpha_mask is not None:
        bad &= alpha_mask > 64
    cnt = int(bad.sum())
    if cnt > 0:
        raise ValueError(f"Texture {label} contains {cnt} magenta-guard pixels!")


def _bleed_rgb_into_transparent(rgb: np.ndarray, alpha: np.ndarray) -> np.ndarray:
    """Propagate nearest opaque pixel RGB into transparent texels to eliminate mipmap halos."""
    opaque = alpha > 40
    if opaque.all() or not opaque.any():
        return rgb
    _, idx = distance_transform_edt(~opaque, return_indices=True)
    bled = rgb.copy()
    bled[~opaque] = rgb[idx[0][~opaque], idx[1][~opaque]]
    return bled


def _build_leaf_cluster_atlas(rgb: np.ndarray, alpha: np.ndarray, seed: int, count: int = 26) -> Image.Image:
    """If a Poly Haven source is a single dense atlas/leaf sheet, compose a crisp organic
    branch-spray RGBA cutout cluster with natural open sky gaps and twigs.
    """
    opaque_frac = float((alpha > 128).mean())
    print(f"    source opaque_frac={opaque_frac:.2f}")
    if 0.18 <= opaque_frac <= 0.68:
        # Already a crisp cutout spray!
        out_rgb = _bleed_rgb_into_transparent(rgb, alpha)
        return Image.fromarray(np.dstack([out_rgb, alpha]), mode="RGBA")

    # Otherwise extract real photographic leaf tint/detail and scatter natural branch-spray leaves
    # on a 512x512 RGBA canvas with authentic leaf silhouette cutouts.
    sz = 512
    # Crop central opaque region to sample real photographic texture
    ys, xs = np.nonzero(alpha > 128)
    if len(ys) > 100:
        y0, y1 = int(np.percentile(ys, 10)), int(np.percentile(ys, 90))
        x0, x1 = int(np.percentile(xs, 10)), int(np.percentile(xs, 90))
        patch = Image.fromarray(rgb[y0:y1, x0:x1], mode="RGB").resize((256, 256), Image.Resampling.LANCZOS)
        p_arr = np.asarray(patch, dtype=np.float32)
    else:
        p_arr = np.asarray(Image.fromarray(rgb, mode="RGB").resize((256, 256), Image.Resampling.LANCZOS), dtype=np.float32)

    # Create simple organic twig skeleton + real-leaf-textured overlapping oval leaves
    rng = np.random.default_rng(seed)
    canvas_rgb = np.zeros((sz, sz, 3), dtype=np.uint8)
    canvas_a = np.zeros((sz, sz), dtype=np.uint8)

    # Draw subtle branching twig stem from bottom-center outward
    from PIL import ImageDraw
    twig_img = Image.new("RGBA", (sz, sz), (0, 0, 0, 0))
    td = ImageDraw.Draw(twig_img)
    td.line((256, 496, 248, 340, 224, 210, 198, 122), fill=(78, 62, 44, 255), width=9)
    td.line((248, 340, 326, 250, 378, 168), fill=(78, 62, 44, 255), width=6)
    td.line((248, 340, 148, 286, 98, 232), fill=(78, 62, 44, 255), width=6)
    td.line((224, 210, 304, 142, 346, 90), fill=(78, 62, 44, 255), width=5)
    t_arr = np.asarray(twig_img)
    canvas_rgb[t_arr[..., 3] > 0] = t_arr[t_arr[..., 3] > 0, :3]
    canvas_a = np.maximum(canvas_a, t_arr[..., 3])

    # Stamp real-leaf-textured pointed ovals around twig nodes
    anchors = [(224, 210), (198, 122), (326, 250), (378, 168), (148, 286), (98, 232), (304, 142), (346, 90), (248, 320), (262, 185)]
    yy, xx = np.mgrid[0:sz, 0:sz]
    for i in range(count):
        ax, ay = anchors[i % len(anchors)]
        cx = float(ax + rng.uniform(-54, 54))
        cy = float(ay + rng.uniform(-52, 48))
        ang = float(rng.uniform(0, 2 * np.pi))
        rx = float(rng.uniform(36, 62))
        ry = float(rng.uniform(18, 32))
        dx = (xx - cx) * np.cos(ang) + (yy - cy) * np.sin(ang)
        dy = -(xx - cx) * np.sin(ang) + (yy - cy) * np.cos(ang)
        # Slightly pointed leaf silhouette
        taper = 1.0 - 0.35 * np.clip(dx / rx, -1.0, 1.0)
        dist = (dx / rx) ** 2 + (dy / (ry * np.maximum(taper, 0.35))) ** 2
        mask = dist <= 1.0
        if not mask.any():
            continue
        # Sample real photographic leaf texture with slight per-leaf tone variation
        ox, oy = int(rng.integers(0, 256)), int(rng.integers(0, 256))
        gain = float(rng.uniform(0.76, 1.18))
        sampled = p_arr[(yy[mask] + oy) % 256, (xx[mask] + ox) % 256] * gain
        canvas_rgb[mask] = np.clip(sampled, 12, 230).astype(np.uint8)
        canvas_a[mask] = 255

    # Soften alpha edges slightly for clean cutout
    canvas_rgb = _bleed_rgb_into_transparent(canvas_rgb, canvas_a)
    return Image.fromarray(np.dstack([canvas_rgb, canvas_a]), mode="RGBA")


def main() -> None:
    TEX_DIR.mkdir(parents=True, exist_ok=True)
    prov_lines = [
        "# Surroundings Asset Provenance",
        "",
        "All photographic textures below are downloaded from **Poly Haven** (`https://polyhaven.com/`),",
        "released under **CC0 1.0 Universal (Public Domain)** — free for commercial, research, and simulation",
        "use without attribution requirements. Stored locally under `textures/` for offline Gazebo rendering.",
        "",
        "| Local File | Poly Haven Asset | License | Source URL |",
        "|---|---|---|---|",
    ]

    for fname, url, max_dim, kind in TEXTURE_DOWNLOADS:
        print(f"Downloading {fname}...")
        raw = _fetch(url)
        im = Image.open(io.BytesIO(raw)).convert("RGB")
        if max(im.size) > max_dim:
            im = im.resize((max_dim, max_dim), Image.Resampling.LANCZOS)
        arr = np.asarray(im, dtype=np.uint8)
        if kind == "albedo":
            _check_no_magenta(arr, fname)
        out_path = TEX_DIR / fname
        im.save(out_path, optimize=True)
        asset_name = url.split("/")[-2]
        prov_lines.append(f"| `textures/{fname}` | `{asset_name}` | CC0 1.0 | {url} |")
        print(f"  -> saved {out_path.stat().st_size // 1024} KB ({im.size[0]}x{im.size[1]})")

    for idx, spec in enumerate(FOLIAGE_SOURCES):
        fname = spec["out"]
        print(f"Downloading cutout {fname} ({spec['asset']})...")
        rgb_raw = _fetch(spec["rgb_url"])
        rgb_im = Image.open(io.BytesIO(rgb_raw))
        has_embedded_alpha = rgb_im.mode in ("RGBA", "LA")
        rgb_arr = np.asarray(rgb_im.convert("RGB"), dtype=np.uint8)
        if spec["alpha_url"]:
            a_raw = _fetch(spec["alpha_url"])
            a_arr = np.asarray(Image.open(io.BytesIO(a_raw)).convert("L"), dtype=np.uint8)
        elif has_embedded_alpha:
            a_arr = np.asarray(rgb_im.split()[-1], dtype=np.uint8)
        else:
            # Build clean cutout mask from dark/neutral background vs bright green foliage
            hsv = _rgb_to_opencv_hsv(rgb_arr)
            # Keep green/olive foliage + brown twigs, drop flat white/near-black neutral bg
            bright_bg = (hsv[..., 1] < 24) & (hsv[..., 2] > 215)
            dark_bg = (hsv[..., 1] < 20) & (hsv[..., 2] < 28)
            a_arr = np.where(~(bright_bg | dark_bg), 255, 0).astype(np.uint8)

        # Resize to 512x512 for fast GPU & crisp foliage readability
        if max(rgb_arr.shape[:2]) > 512:
            rgb_arr = np.asarray(Image.fromarray(rgb_arr, mode="RGB").resize((512, 512), Image.Resampling.LANCZOS), dtype=np.uint8)
            a_arr = np.asarray(Image.fromarray(a_arr, mode="L").resize((512, 512), Image.Resampling.LANCZOS), dtype=np.uint8)

        # Apply subtle natural daylight green tint
        tr, tg, tb = [float(x) for x in spec["tint"].split(",")]
        rgb_f = rgb_arr.astype(np.float32)
        rgb_f[..., 0] *= tr
        rgb_f[..., 1] *= tg
        rgb_f[..., 2] *= tb
        rgb_arr = np.clip(rgb_f, 0, 255).astype(np.uint8)

        out_im = _build_leaf_cluster_atlas(rgb_arr, a_arr, seed=900 + idx, count=34)
        out_arr = np.asarray(out_im)
        _check_no_magenta(out_arr[..., :3], fname, out_arr[..., 3])
        # Sharpen alpha threshold mildly so cutout looks crisp in ogre2
        out_path = TEX_DIR / fname
        out_im.save(out_path, optimize=True)
        prov_lines.append(f"| `textures/{fname}` | `{spec['asset']}` | CC0 1.0 | {spec['rgb_url']} |")
        frac = float((out_arr[..., 3] > 128).mean())
        print(f"  -> saved {out_path.stat().st_size // 1024} KB (512x512 RGBA, opaque={frac:.2f})")

    (HERE / "PROVENANCE.md").write_text("\n".join(prov_lines) + "\n", encoding="utf-8")
    print(f"Wrote PROVENANCE.md ({len(TEXTURE_DOWNLOADS) + len(FOLIAGE_SOURCES)} local CC0 textures).")


if __name__ == "__main__":
    main()
