"""Offline realistic round straw bale generator for NIDAR/sim/world/bale_assets/.

Downloads CC0 Poly Haven photographic straw/reed texture (reed_roof_04, CC0 1.0 Public Domain),
rotates fibers to follow circumferential wrap direction, generates:
  - bale_wrap_{a,b}.png (circumferential fibers, subtle twine cinch grooves, darker weathered underside)
  - bale_wrap_normal.png
  - bale_cap_{a,b}.png  (1024x1024 uneven concentric compressed cut-straw spiral end caps!)
  - bale_cap_normal.png
  - Two distinct high-detail normalized bale meshes (axis +X in [-0.5, +0.5], radius=1.0, flat bottom z=0.0):
      56 circumference segments, 11 axial rings, uneven compression bulges, flattened ground contact,
      ragged beveled end rims, subtle wispy edge straw ribbons (not spikes!).

Records full provenance in PROVENANCE.md and writes manifest.json for pure-stdlib sim/world/bales.py.
"""

from __future__ import annotations

import io
import json
import math
import sys
import time
import urllib.request
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np
from PIL import Image, ImageDraw
from scipy.ndimage import gaussian_filter

HERE = Path(__file__).resolve().parent
TEX_DIR = HERE / "textures"
MESH_DIR = HERE / "meshes"
WORLD_DIR = HERE.parent
if str(WORLD_DIR / "staging_assets") not in sys.path:
    sys.path.insert(0, str(WORLD_DIR / "staging_assets"))

from geom_lib import SubMesh, add_quad  # noqa: E402

UA = {"User-Agent": "NIDAR-Sim/1.0 (CC0 offline bale assets)"}
STRAW_DIFF_URL = "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/1k/reed_roof_04/reed_roof_04_diff_1k.jpg"
STRAW_NOR_URL = "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/1k/reed_roof_04/reed_roof_04_nor_gl_1k.jpg"


def _fetch(url: str) -> bytes:
    with urllib.request.urlopen(urllib.request.Request(url, headers=UA), timeout=30) as r:
        return r.read()


def _height_to_normal(h: np.ndarray, strength: float = 2.4) -> np.ndarray:
    gx = (np.roll(h, -1, axis=1) - np.roll(h, 1, axis=1)) * 0.5 * strength
    gy = (np.roll(h, -1, axis=0) - np.roll(h, 1, axis=0)) * 0.5 * strength
    nx, ny, nz = -gx, gy, np.ones_like(h)
    n = np.sqrt(nx * nx + ny * ny + nz * nz)
    rgb = np.stack([(nx / n) * 0.5 + 0.5, (ny / n) * 0.5 + 0.5, (nz / n) * 0.5 + 0.5], axis=-1)
    return np.clip(rgb * 255.0, 0, 255).astype(np.uint8)


def _orient_straw_horizontal(arr: np.ndarray) -> np.ndarray:
    """Rotate texture 90 deg if vertical gradient variance exceeds horizontal (so fibers run along U!)."""
    g_x = float(np.abs(np.diff(arr.astype(np.float32), axis=1)).mean())
    g_y = float(np.abs(np.diff(arr.astype(np.float32), axis=0)).mean())
    # If vertical transitions are much sharper than horizontal, fibers already run horizontally along X (U)!
    if g_x > g_y * 1.05:
        return np.rot90(arr, k=1)
    return arr


def _make_wrap_texture(
    base_rgb: np.ndarray,
    base_nor: np.ndarray,
    out_rgb_path: Path,
    out_nor_path: Path,
    twine_vs: Tuple[float, ...],
    seed: int,
    tint: Tuple[float, float, float],
) -> None:
    """Build 1024x1024 cylindrical side wrap texture:
      - U (0..1, image X): circumference angle theta (0 -> top/front -> bottom contact at u=0.75!)
      - V (0..1, image Y): axial position along bale length [-0.5 .. +0.5]
    Note: We assign UV u = (theta / 2pi) with theta=-pi/2 (bottom ground contact) mapped to u=0.75.
    """
    sz = 1024
    rng = np.random.default_rng(seed)
    rgb = np.asarray(Image.fromarray(base_rgb).resize((sz, sz), Image.Resampling.LANCZOS), dtype=np.float32)
    # Warm golden dry-straw daylight grading (slightly weathered, matte, zero neon/magenta)
    mu = rgb.mean(axis=(0, 1), keepdims=True)
    rgb = (rgb - mu) * 0.88 + np.array([152.0 * tint[0], 130.0 * tint[1], 78.0 * tint[2]], dtype=np.float32)[None, None, :]

    # Stretch slightly along U to reinforce continuous wrapped-straw flow
    yy, xx = np.mgrid[0:sz, 0:sz]
    u = xx / float(sz)            # circumference [0, 1)
    v = 1.0 - (yy / float(sz))    # axial [0, 1]

    # Subtle layered wrap overlap streaks & organic weather blotches
    n_macro = gaussian_filter(rng.standard_normal((sz, sz)).astype(np.float32), sigma=(18.0, 64.0), mode="wrap")
    n_macro /= max(float(n_macro.std()), 1e-6)
    rgb *= (1.0 + 0.08 * n_macro[..., None])

    # Subtle darker damp/soil-stained underside around u = 0.75 (bottom contact, theta = -pi/2)
    ang = u * 2.0 * math.pi
    bottom_w = np.clip((-np.sin(ang) - 0.25) / 0.75, 0.0, 1.0) ** 1.45
    rgb = rgb * (1.0 - 0.36 * bottom_w[..., None]) + np.array([68.0, 56.0, 36.0]) * (0.24 * bottom_w[..., None])

    # Mild edge rim darkening where cut straw meets wrap
    edge_w = np.clip((0.06 - np.minimum(v, 1.0 - v)) / 0.06, 0.0, 1.0)
    rgb *= (1.0 - 0.20 * edge_w[..., None])

    # Subtle recessed dark sisal/poly binding twine bands along circumferential U
    twine_h = np.zeros((sz, sz), dtype=np.float32)
    for tv in twine_vs:
        wobble = 0.0022 * np.sin(ang * 3.0 + tv * 19.0)
        d = np.abs((v + wobble) - tv)
        band = np.clip(1.0 - d / 0.0045, 0.0, 1.0)
        groove = np.clip(1.0 - d / 0.014, 0.0, 1.0)
        rgb *= (1.0 - 0.18 * groove[..., None])
        rgb = rgb * (1.0 - 0.72 * band[..., None]) + np.array([104.0, 88.0, 60.0]) * (0.72 * band[..., None])
        twine_h -= 0.55 * groove

    rgb = np.clip(rgb, 14.0, 224.0).astype(np.uint8)
    Image.fromarray(rgb, mode="RGB").save(out_rgb_path, optimize=True)

    # Normal map blending photographic straw normal + twine cinch groove
    if not out_nor_path.exists():
        nor = np.asarray(Image.fromarray(base_nor).resize((sz, sz), Image.Resampling.LANCZOS), dtype=np.float32)
        tw_n = _height_to_normal(twine_h, strength=4.0).astype(np.float32)
        blended = np.clip(nor * 0.78 + tw_n * 0.22, 0, 255).astype(np.uint8)
        Image.fromarray(blended, mode="RGB").save(out_nor_path, optimize=True)


def _make_spiral_cap_texture(
    base_rgb: np.ndarray,
    out_rgb_path: Path,
    out_nor_path: Path,
    seed: int,
    turns: float,
    tint: Tuple[float, float, float],
) -> None:
    """Generate 1024x1024 realistic cut-straw spiral end-cap texture (NO plank/vertical stripes!)."""
    sz = 1024
    rng = np.random.default_rng(seed)
    yy, xx = np.mgrid[0:sz, 0:sz]
    dx = (xx / float(sz - 1)) * 2.0 - 1.0
    dy = (yy / float(sz - 1)) * 2.0 - 1.0  # +1 bottom in image, -1 top
    r = np.hypot(dx, dy)
    theta = np.arctan2(dy, dx)

    # Sample photographic straw color variation radially + angularly
    src = np.asarray(Image.fromarray(base_rgb).resize((512, 512), Image.Resampling.LANCZOS), dtype=np.float32)
    mu = src.mean(axis=(0, 1), keepdims=True)
    src = (src - mu) * 0.78 + np.array([178.0 * tint[0], 152.0 * tint[1], 92.0 * tint[2]], dtype=np.float32)[None, None, :]

    # Polar warp noise for uneven organic spiral compression (never geometric circles!)
    wob_macro = gaussian_filter(rng.standard_normal((sz, sz)).astype(np.float32), sigma=28.0, mode="wrap")
    wob_macro /= max(float(wob_macro.std()), 1e-6)
    wob_fine = gaussian_filter(rng.standard_normal((sz, sz)).astype(np.float32), sigma=6.5, mode="wrap")
    wob_fine /= max(float(wob_fine.std()), 1e-6)

    # Uneven Archimedean spiral coordinate
    r_warp = r + 0.032 * wob_macro * np.clip(r, 0.15, 1.0) + 0.011 * wob_fine
    spiral_phase = r_warp * turns - (theta / (2.0 * math.pi))
    ring_wave = np.sin(spiral_phase * 2.0 * math.pi)
    # Dark compressed crevice gaps between wound hay layers
    crevice = np.clip((-ring_wave - 0.18) / 0.82, 0.0, 1.0) ** 1.4
    # Secondary concentric sub-layers
    sub_wave = np.sin((r_warp * turns * 2.7 + 0.4 * wob_macro) * 2.0 * math.pi) * 0.5 + 0.5

    # Remap real straw photo polar-style around spiral so zero plank bands appear!
    su = ((theta / (2.0 * math.pi) + 0.5) * 511.0 + wob_fine * 8.0) % 511.0
    sv = (r_warp * 511.0 * 1.4 + wob_macro * 12.0) % 511.0
    base_col = src[sv.astype(np.int32), su.astype(np.int32)]

    # Crisp radial cut-straw shading + compressed spiral crevices + soft darker core & rim
    core_ao = np.clip((0.18 - r) / 0.18, 0.0, 1.0) * 0.34
    rim_ao = np.clip((r - 0.82) / 0.18, 0.0, 1.0) * 0.24
    # Lower half (ground contact / damp) slightly darker (image dy > 0 = bottom)
    bottom_ao = np.clip((dy - 0.12) / 0.88, 0.0, 1.0) ** 1.3 * 0.34

    shade = (0.86 + 0.24 * sub_wave) * (1.0 - 0.48 * crevice) * (1.0 - core_ao) * (1.0 - rim_ao) * (1.0 - bottom_ao)
    rgb = base_col * shade[..., None]

    # Scatter hundreds of tiny short tangent cut-straw stems following the spiral curve!
    img = Image.fromarray(np.clip(rgb, 14.0, 224.0).astype(np.uint8), mode="RGB")
    d = ImageDraw.Draw(img)
    for _ in range(1400):
        rr = float(rng.uniform(0.06, 0.96))
        aa = float(rng.uniform(0.0, 2.0 * math.pi))
        cx = (0.5 + 0.5 * rr * math.cos(aa)) * (sz - 1)
        cy = (0.5 + 0.5 * rr * math.sin(aa)) * (sz - 1)
        tang = aa + math.pi * 0.5 + float(rng.uniform(-0.34, 0.34))
        hlen = float(rng.uniform(9.0, 26.0))
        x0, y0 = cx - math.cos(tang) * hlen, cy - math.sin(tang) * hlen
        x1, y1 = cx + math.cos(tang) * hlen, cy + math.sin(tang) * hlen
        b_gain = float(rng.uniform(0.55, 1.25)) * (1.0 - 0.30 * max(0.0, math.sin(aa)))
        col = (
            int(np.clip(162 * tint[0] * b_gain, 36, 222)),
            int(np.clip(136 * tint[1] * b_gain, 28, 198)),
            int(np.clip(78 * tint[2] * b_gain, 18, 134)),
        )
        d.line((x0, y0, x1, y1), fill=col, width=int(rng.integers(1, 4)))

    out_arr = np.asarray(img, dtype=np.uint8)
    Image.fromarray(out_arr, mode="RGB").save(out_rgb_path, optimize=True)

    if not out_nor_path.exists():
        # Strong tactile relief matching spiral crevices & random straw end-grain
        h_field = (1.0 - crevice * 0.85) + 0.28 * sub_wave + 0.22 * wob_fine
        Image.fromarray(_height_to_normal(h_field, strength=4.2), mode="RGB").save(out_nor_path, optimize=True)


def _build_bale_meshes(
    profile_name: str,
    twine_vs: Tuple[float, ...],
    seed: int,
    bulge_amp: float,
    squash_z: float,
) -> Dict[str, object]:
    """Build normalized round straw bale along horizontal +X axis in [-0.5, +0.5], radius=1.0,
    with slightly flattened ground contact resting flush at z = 0.000!
    """
    rng = np.random.default_rng(seed)
    n_circ = 56
    # 11 axial rings including beveled irregular end rims (x in [-0.5..+0.5])
    ax_spec = [
        (-0.500, 0.895),  # left outer cap bevel inner ring
        (-0.476, 0.962),  # left bevel mid
        (-0.435, 0.996),  # left shoulder
        (-0.370, 0.980),  # twine 1 cinch
        (-0.265, 1.018),  # barrel swell
        (-0.160, 0.982),  # twine 2 cinch
        (0.000,  1.022),  # mid barrel swell
        (0.160,  0.981),  # twine 3 cinch
        (0.265,  1.016),  # barrel swell
        (0.370,  0.978),  # twine 4 cinch
        (0.435,  0.996),  # right shoulder
        (0.476,  0.960),  # right bevel mid
        (0.500,  0.892),  # right outer cap bevel inner ring
    ]
    n_ax = len(ax_spec)

    # Smooth angular radial variation (organic oval/lumpy compression!)
    angles = np.linspace(0.0, 2.0 * math.pi, n_circ, endpoint=False)
    ang_wob = (
        0.020 * np.sin(angles * 2.0 + float(rng.uniform(0, 6.28)))
        + 0.015 * np.cos(angles * 3.0 + float(rng.uniform(0, 6.28)))
        + 0.009 * np.sin(angles * 5.0 + float(rng.uniform(0, 6.28)))
    )

    wrap = SubMesh(f"{profile_name}_wrap", smooth=True)
    caps = SubMesh(f"{profile_name}_caps", smooth=True)
    wisps = SubMesh(f"{profile_name}_wisps", smooth=True)

    # Build grid of (n_ax, n_circ+1, 3) vertices so wrap seam UV wraps cleanly 0 -> 1
    center_z = 1.0 - squash_z
    ring_pts: List[np.ndarray] = []
    for ai, (x_pos, r_base) in enumerate(ax_spec):
        is_rim = ai in (0, 1, n_ax - 2, n_ax - 1)
        row = np.zeros((n_circ, 3), dtype=np.float64)
        for ci, ang in enumerate(angles):
            r_j = float(rng.uniform(-0.011, 0.011)) if is_rim else float(rng.uniform(-0.004, 0.004))
            x_j = float(rng.uniform(-0.009, 0.009)) if is_rim else 0.0
            r = r_base + bulge_amp * float(ang_wob[ci]) + r_j
            ly = r * math.cos(ang)
            lz = r * math.sin(ang)
            # Softly flatten heavy underside contact patch against z = 0.0 (no knife crease!)
            wz = center_z + lz
            if wz < 0.14:
                # Smooth blend flattening bottom slightly toward z = 0.0
                t = max(0.0, (0.14 - wz) / 0.24)
                wz = wz * (1.0 - 0.72 * t)
                wz = max(0.0, wz)
            # Slightly push lower sides gently outward where heavy bale settles
            if lz < -0.55:
                ly *= 1.0 + 0.035 * ((-lz - 0.55) / 0.45)
            row[ci] = [x_pos + x_j, ly, wz]
        ring_pts.append(row)

    # Ground exact min_z to 0.000
    min_z = min(float(r[:, 2].min()) for r in ring_pts)
    for r in ring_pts:
        r[:, 2] -= min_z

    # --- Side wrap mesh (cylindrical UV: u = circumference, v = axial [-0.5..+0.5] -> [0..1]) ---
    cols = n_circ + 1
    w_verts = []
    w_uvs = []
    for ai, (x_pos, _) in enumerate(ax_spec):
        v_coord = x_pos + 0.5
        row_closed = np.vstack([ring_pts[ai], ring_pts[ai][0:1]])
        w_verts.append(row_closed)
        u_vals = np.linspace(0.0, 1.0, cols)
        w_uvs.append(np.column_stack([u_vals, np.full(cols, v_coord)]))
    w_verts_arr = np.vstack(w_verts)
    w_uvs_arr = np.vstack(w_uvs)
    w_faces = []
    for ai in range(n_ax - 1):
        b0, b1 = ai * cols, (ai + 1) * cols
        for ci in range(n_circ):
            a, b, c, d = b0 + ci, b0 + ci + 1, b1 + ci + 1, b1 + ci
            w_faces.append([a, b, c])
            w_faces.append([a, c, d])
    w_faces_arr = np.asarray(w_faces, dtype=np.int32)
    # Mathematically enforce OUTWARD winding (face normal dotted with radial vector from bale X axis > 0)!
    v0 = w_verts_arr[w_faces_arr[0, 0]]
    v1 = w_verts_arr[w_faces_arr[0, 1]]
    v2 = w_verts_arr[w_faces_arr[0, 2]]
    fn0 = np.cross(v1 - v0, v2 - v0)
    mid_c = (v0 + v1 + v2) / 3.0
    rad0 = np.array([0.0, mid_c[1], mid_c[2] - (center_z - min_z)])
    if float(np.dot(fn0, rad0)) < 0.0:
        w_faces_arr = w_faces_arr[:, [0, 2, 1]]
    wrap.add_raw(w_verts_arr, w_uvs_arr, w_faces_arr)

    # --- Spiral cut-straw end caps (circular planar UV centered at (0.5, 0.5)) ---
    for end_idx, sign_x in [(0, -1.0), (n_ax - 1, 1.0)]:
        rim = ring_pts[end_idx]
        c_pt = rim.mean(axis=0)
        c_pt[0] += sign_x * 0.008  # very subtle pillowed center crown
        # Mid concentric ring for smooth end-cap shading
        mid_ring = 0.52 * rim + 0.48 * c_pt[None, :]
        mid_ring[:, 0] += sign_x * 0.006
        cap_v = np.vstack([c_pt[None, :], mid_ring, rim])
        # Map local (Y, Z) onto circular cap UV (0..1)
        cap_uv = np.zeros((len(cap_v), 2), dtype=np.float64)
        for k, pt in enumerate(cap_v):
            uy = 0.5 + 0.48 * (pt[1] / 1.0)
            vz = 0.5 + 0.48 * ((pt[2] - c_pt[2]) / 1.0)
            cap_uv[k] = [uy, vz]
        cap_f = []
        for ci in range(n_circ):
            cj = (ci + 1) % n_circ
            m0, m1 = 1 + ci, 1 + cj
            r0, r1 = 1 + n_circ + ci, 1 + n_circ + cj
            cap_f.append([0, m0, m1])
            cap_f.append([m0, r0, r1])
            cap_f.append([m0, r1, m1])
        cap_f_arr = np.asarray(cap_f, dtype=np.int32)
        # Verify outward cap normal dotted with (sign_x, 0, 0) > 0!
        cv0, cv1, cv2 = cap_v[cap_f_arr[0, 0]], cap_v[cap_f_arr[0, 1]], cap_v[cap_f_arr[0, 2]]
        cfn = np.cross(cv1 - cv0, cv2 - cv0)
        if float(cfn[0] * sign_x) < 0.0:
            cap_f_arr = cap_f_arr[:, [0, 2, 1]]
        caps.add_raw(cap_v, cap_uv, cap_f_arr)

    # --- Subtle wispy edge straw ribbons tucked closely along rim bevels (NOT spikes!) ---
    for end_idx, sign_x in [(1, -1.0), (n_ax - 2, 1.0)]:
        rim = ring_pts[end_idx]
        for _ in range(16):
            ci = int(rng.integers(0, n_circ))
            pt = rim[ci].copy()
            if pt[2] < 0.14:
                continue  # keep bottom ground contact clean
            ang = angles[ci]
            out_r = np.array([sign_x * float(rng.uniform(0.012, 0.032)), math.cos(ang) * float(rng.uniform(0.014, 0.038)), math.sin(ang) * float(rng.uniform(0.010, 0.032))])
            tang = np.array([0.0, -math.sin(ang), math.cos(ang)]) * float(rng.uniform(0.008, 0.015))
            droop = np.array([0.0, 0.0, -float(rng.uniform(0.008, 0.022))])
            p0 = pt - tang * 0.5
            p1 = pt + tang * 0.5
            p2 = pt + out_r + droop + tang * 0.18
            p3 = pt + out_r + droop - tang * 0.18
            add_quad(wisps, [p0, p1, p2, p3], [[0.0, 0.0], [0.06, 0.0], [0.06, 0.06], [0.0, 0.06]])

    w_stats = wrap.write_obj(MESH_DIR / f"{profile_name}_wrap.obj")
    c_stats = caps.write_obj(MESH_DIR / f"{profile_name}_caps.obj")
    s_stats = wisps.write_obj(MESH_DIR / f"{profile_name}_wisps.obj")
    variant = profile_name[-1]
    return {
        "visuals": [
            {
                "name": "wrap",
                "mesh": f"bale_assets/meshes/{profile_name}_wrap.obj",
                "material": {
                    "albedo_map": f"bale_assets/textures/bale_wrap_{variant}.png",
                    "normal_map": "bale_assets/textures/bale_wrap_normal.png",
                    "roughness": 0.96,
                    "metalness": 0.0,
                },
                "stats": w_stats,
            },
            {
                "name": "caps",
                "mesh": f"bale_assets/meshes/{profile_name}_caps.obj",
                "material": {
                    "albedo_map": f"bale_assets/textures/bale_cap_{variant}.png",
                    "normal_map": "bale_assets/textures/bale_cap_normal.png",
                    "roughness": 0.97,
                    "metalness": 0.0,
                },
                "stats": c_stats,
            },
            {
                "name": "wisps",
                "mesh": f"bale_assets/meshes/{profile_name}_wisps.obj",
                "cast_shadows": False,
                "material": {
                    "diffuse": [0.46, 0.39, 0.24, 1.0],
                    "roughness": 0.97,
                    "metalness": 0.0,
                    "double_sided": True,
                },
                "stats": s_stats,
            },
        ],
        "center_z_factor": round(float(center_z - min_z), 4),
    }


def main() -> None:
    t0 = time.perf_counter()
    TEX_DIR.mkdir(parents=True, exist_ok=True)
    MESH_DIR.mkdir(parents=True, exist_ok=True)

    print("Downloading CC0 Poly Haven photographic straw/reed texture (reed_roof_04)...")
    raw_diff = np.asarray(Image.open(io.BytesIO(_fetch(STRAW_DIFF_URL))).convert("RGB"), dtype=np.uint8)
    raw_nor = np.asarray(Image.open(io.BytesIO(_fetch(STRAW_NOR_URL))).convert("RGB"), dtype=np.uint8)
    raw_diff = _orient_straw_horizontal(raw_diff)
    if raw_nor.shape[:2] != raw_diff.shape[:2]:
        raw_nor = np.rot90(raw_nor, k=1)
    # Crop off mossy roof-ridge strip on left edge of reed_roof_04 (keep pure clean straw!)
    crop_x = int(raw_diff.shape[1] * 0.14)
    raw_diff = raw_diff[:, crop_x:, :]
    raw_nor = raw_nor[:, crop_x:, :]

    tw_a = (0.14, 0.36, 0.64, 0.86)
    tw_b = (0.17, 0.42, 0.60, 0.84)
    _make_wrap_texture(raw_diff, raw_nor, TEX_DIR / "bale_wrap_a.png", TEX_DIR / "bale_wrap_normal.png", tw_a, seed=401, tint=(1.02, 0.99, 0.95))
    _make_wrap_texture(raw_diff, raw_nor, TEX_DIR / "bale_wrap_b.png", TEX_DIR / "bale_wrap_normal.png", tw_b, seed=402, tint=(0.94, 0.94, 0.90))
    _make_spiral_cap_texture(raw_diff, TEX_DIR / "bale_cap_a.png", TEX_DIR / "bale_cap_normal.png", seed=501, turns=6.8, tint=(1.04, 1.00, 0.95))
    _make_spiral_cap_texture(raw_diff, TEX_DIR / "bale_cap_b.png", TEX_DIR / "bale_cap_normal.png", seed=502, turns=7.6, tint=(0.99, 0.97, 0.92))

    profiles = {
        "bale_a": _build_bale_meshes("bale_a", tw_a, seed=601, bulge_amp=1.0, squash_z=0.055),
        "bale_b": _build_bale_meshes("bale_b", tw_b, seed=602, bulge_amp=1.35, squash_z=0.068),
    }

    manifest = {
        "schema_version": 1,
        "asset_root_rel": "bale_assets",
        "circumference_segments": 56,
        "axial_rings": 13,
        "profiles": profiles,
    }
    (HERE / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")

    prov = "\n".join([
        "# Bale Assets Provenance",
        "",
        "| Local File | Source Asset | License | URL |",
        "|---|---|---|---|",
        f"| `textures/bale_wrap_{{a,b}}.png`, `textures/bale_cap_{{a,b}}.png` | `reed_roof_04` (Poly Haven photo scan, processed into cylindrical wrap + concentric spiral end caps + twine/underside wear) | CC0 1.0 | {STRAW_DIFF_URL} |",
        f"| `textures/bale_wrap_normal.png` | `reed_roof_04` normal map + twine groove | CC0 1.0 | {STRAW_NOR_URL} |",
        "",
    ])
    (HERE / "PROVENANCE.md").write_text(prov, encoding="utf-8")
    total_tris = sum(int(v["stats"]["tris"]) for p in profiles.values() for v in p["visuals"])
    print(f"Done in {time.perf_counter() - t0:.1f}s: 2 bale profiles, {total_tris:,} total tris.")


if __name__ == "__main__":
    main()
