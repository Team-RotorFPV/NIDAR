"""Offline rural surroundings generator for NIDAR/sim/world/surroundings_assets/.

Builds a realistic rolling agricultural landscape extending outside the 400x250m arena
([-200, 200] x [-6, 244]), conforming precisely to Hydrogen's _surroundings_height(x, y):
  - Irregular farmland patchwork & seamless arena-border transition aprons (CC0 Poly Haven)
  - Multi-species broadleaf trees with curved branching bark trunks + cupped alpha-cutout sprays
  - Continuous uneven hedgerows tracing actual field parcel boundaries (no boxy repeated islands)
  - Distant weathered farm outbuildings (timber barns, plaster farmhouse, lean-tos, silos)
  - Roadside wooden utility poles OUTSIDE fence only (zero wires crossing arena or south approach)

All meshes are batched by material for very low Gazebo Harmonic ogre2 draw-call overhead.
Outputs meshes/*.obj and manifest.json read by pure-stdlib sim/world/surroundings.py.
"""

from __future__ import annotations

import json
import math
import sys
import time
from pathlib import Path
from typing import Dict, List, Sequence, Tuple

import numpy as np

HERE = Path(__file__).resolve().parent
MESH_DIR = HERE / "meshes"
WORLD_DIR = HERE.parent
REPO_ROOT = WORLD_DIR.parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))
if str(WORLD_DIR / "staging_assets") not in sys.path:
    sys.path.insert(0, str(WORLD_DIR / "staging_assets"))

from geom_lib import SubMesh, add_box, add_cylinder, add_quad, add_tube, rotation_matrix_xyz  # noqa: E402


# Exact copy of Hydrogen's sim/world/assets.py _surroundings_height(x, y) for guaranteed grounding
def terrain_height(x: float, y: float) -> float:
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


def _in_arena_or_approach(x: float, y: float, margin: float = 0.0) -> bool:
    # Arena + staging reserve
    if (-204.0 - margin) <= x <= (204.0 + margin) and (-32.0 - margin) <= y <= (248.0 + margin):
        return True
    # Keep central south approach corridor completely clear
    if y < -10.0 and abs(x) < (26.0 + margin * 0.5):
        return True
    return False


# ---------------------------------------------------------------------------
# Conforming Farmland Parcels & Dirt Track Ribbons
# ---------------------------------------------------------------------------

def _add_conforming_grid_patch(
    mesh: SubMesh,
    poly_xy: Sequence[Tuple[float, float]],
    uv_scale: float = 28.0,
    uv_angle: float = 0.0,
    z_lift: float = 0.14,
    subdiv_m: float = 28.0,
) -> None:
    """Conform an irregular convex/star-shaped polygon to terrain_height(x, y) via fan+ring mesh."""
    pts = np.asarray(poly_xy, dtype=np.float64)
    cx, cy = float(pts[:, 0].mean()), float(pts[:, 1].mean())
    max_r = float(np.max(np.hypot(pts[:, 0] - cx, pts[:, 1] - cy)))
    n_rings = max(2, min(10, int(math.ceil(max_r / subdiv_m))))
    n_ang = len(pts)

    ca, sa = math.cos(uv_angle), math.sin(uv_angle)
    def uv_of(x: float, y: float) -> Tuple[float, float]:
        rx = (x - cx) * ca - (y - cy) * sa
        ry = (x - cx) * sa + (y - cy) * ca
        return (rx / uv_scale, ry / uv_scale)

    verts: List[List[float]] = []
    uvs: List[List[float]] = []
    faces: List[List[int]] = []

    # Center vertex (0)
    verts.append([cx, cy, terrain_height(cx, cy) + z_lift])
    uvs.append(list(uv_of(cx, cy)))

    # Concentric rings from inner to outer; keep inner cleanly proud of coarser terrain mesh,
    # tapering outer skirt gently below terrain edge so ZERO jagged clipping islands appear!
    for r in range(1, n_rings + 1):
        t = r / n_rings
        lift = z_lift if r < n_rings else max(0.04, z_lift * 0.22)
        for i in range(n_ang):
            x = cx + (pts[i, 0] - cx) * t
            y = cy + (pts[i, 1] - cy) * t
            verts.append([x, y, terrain_height(x, y) + lift])
            uvs.append(list(uv_of(x, y)))

    # Inner fan
    for i in range(n_ang):
        j = (i + 1) % n_ang
        faces.append([0, 1 + i, 1 + j])

    # Ring strips
    for r in range(1, n_rings):
        b0 = 1 + (r - 1) * n_ang
        b1 = 1 + r * n_ang
        for i in range(n_ang):
            j = (i + 1) % n_ang
            faces.append([b0 + i, b1 + i, b1 + j])
            faces.append([b0 + i, b1 + j, b0 + j])

    mesh.add_raw(np.asarray(verts), np.asarray(uvs), np.asarray(faces, dtype=np.int32))


def _jitter_rect_poly(x0: float, y0: float, x1: float, y1: float, rng: np.random.Generator, jitter: float = 16.0, segs: int = 4) -> List[Tuple[float, float]]:
    """Convert rectangle bounds into an organic irregular polygon with natural edge wobble."""
    pts: List[Tuple[float, float]] = []
    edges = [
        ((x0, y0), (x1, y0)),
        ((x1, y0), (x1, y1)),
        ((x1, y1), (x0, y1)),
        ((x0, y1), (x0, y0)),
    ]
    for (ax, ay), (bx, by) in edges:
        dx, dy = bx - ax, by - ay
        elen = max(math.hypot(dx, dy), 1e-3)
        nx, ny = -dy / elen, dx / elen
        for s in range(segs):
            t = s / segs
            w = float(rng.uniform(-jitter, jitter)) * math.sin(math.pi * t)
            pts.append((ax + dx * t + nx * w, ay + dy * t + ny * w))
    return pts


def _add_track_ribbon(mesh: SubMesh, pts_xy: Sequence[Tuple[float, float]], half_w: float = 2.6, z_lift: float = 0.16) -> None:
    """Build a terrain-conforming curved dirt/gravel track ribbon."""
    pts = np.asarray(pts_xy, dtype=np.float64)
    # Catmull-Rom smooth subdivision
    smooth: List[np.ndarray] = []
    ext = np.vstack([pts[0:1], pts, pts[-1:]])
    for i in range(1, len(ext) - 2):
        p0, p1, p2, p3 = ext[i - 1], ext[i], ext[i + 1], ext[i + 2]
        for s in range(6):
            t = s / 6.0
            t2, t3 = t * t, t * t * t
            q = 0.5 * ((2 * p1) + (-p0 + p2) * t + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t2 + (-p0 + 3 * p1 - 3 * p2 + p3) * t3)
            smooth.append(q)
    smooth.append(pts[-1])

    verts, uvs, faces = [], [], []
    dist = 0.0
    for i, p in enumerate(smooth):
        if i > 0:
            dist += float(np.linalg.norm(p - smooth[i - 1]))
        if i == 0:
            t_vec = smooth[1] - smooth[0]
        elif i == len(smooth) - 1:
            t_vec = smooth[-1] - smooth[-2]
        else:
            t_vec = smooth[i + 1] - smooth[i - 1]
        t_len = max(float(np.linalg.norm(t_vec)), 1e-6)
        nx, ny = -t_vec[1] / t_len, t_vec[0] / t_len
        lx, ly = p[0] + nx * half_w, p[1] + ny * half_w
        rx, ry = p[0] - nx * half_w, p[1] - ny * half_w
        verts.append([lx, ly, terrain_height(lx, ly) + z_lift])
        verts.append([rx, ry, terrain_height(rx, ry) + z_lift])
        uvs.append([0.0, dist / 14.0])
        uvs.append([1.0, dist / 14.0])
        if i > 0:
            b = (i - 1) * 2
            faces.append([b, b + 1, b + 3])
            faces.append([b, b + 3, b + 2])
    mesh.add_raw(np.asarray(verts), np.asarray(uvs), np.asarray(faces, dtype=np.int32))


# ---------------------------------------------------------------------------
# Organic Multi-Limb Broadleaf Trees (cupped alpha-cutout branch sprays)
# ---------------------------------------------------------------------------

def _add_cupped_spray_card(
    mesh: SubMesh,
    origin: np.ndarray,
    direction: np.ndarray,
    width: float,
    height: float,
    roll: float = 0.0,
    cup: float = 0.16,
) -> None:
    """Add a slightly V-bent / cupped 2-quad foliage spray card (full 3D silhouette from all angles!)."""
    up_d = direction / max(float(np.linalg.norm(direction)), 1e-6)
    ref = np.array([0.0, 0.0, 1.0]) if abs(up_d[2]) < 0.90 else np.array([1.0, 0.0, 0.0])
    right = np.cross(up_d, ref)
    right /= max(float(np.linalg.norm(right)), 1e-6)
    fwd = np.cross(right, up_d)
    # Apply roll around up_d
    cr, sr = math.cos(roll), math.sin(roll)
    r_rot = right * cr + fwd * sr
    f_rot = -right * sr + fwd * cr

    hw = width * 0.5
    p_bot_c = origin
    p_top_c = origin + up_d * height
    bend = f_rot * (hw * cup)
    p_bot_l = origin - r_rot * hw + bend
    p_bot_r = origin + r_rot * hw + bend
    p_top_l = p_top_c - r_rot * hw + bend
    p_top_r = p_top_c + r_rot * hw + bend

    # Left half (UV u: 0 -> 0.5)
    add_quad(mesh, [p_bot_l, p_bot_c, p_top_c, p_top_l], [[0.0, 0.0], [0.5, 0.0], [0.5, 1.0], [0.0, 1.0]])
    # Right half (UV u: 0.5 -> 1.0)
    add_quad(mesh, [p_bot_c, p_bot_r, p_top_r, p_top_c], [[0.5, 0.0], [1.0, 0.0], [1.0, 1.0], [0.5, 1.0]])


def _add_broadleaf_tree(
    bark_mesh: SubMesh,
    leaf_mesh: SubMesh,
    x: float,
    y: float,
    species: str,
    scale: float,
    yaw: float,
    rng: np.random.Generator,
) -> None:
    """Append a realistic multi-limb broadleaf tree with cupped real-leaf alpha-cutout sprays."""
    z0 = terrain_height(x, y) - 0.55  # buried firmly into slope -> zero floating on hills!
    base = np.array([x, y, z0], dtype=np.float64)

    if species == "oak":
        trunk_h, r_base, n_limbs, spread_r, spray_sz, n_sprays, dead_limbs, base_scrub = 4.6, 0.44, 6, 4.4, 3.6, 36, 1, 2
    elif species == "ash":
        trunk_h, r_base, n_limbs, spread_r, spray_sz, n_sprays, dead_limbs, base_scrub = 6.2, 0.36, 5, 3.5, 3.2, 24, 1, 1
    elif species == "pasture":
        # Veteran gnarled spreading tree with open deadwood branches & base scrub
        trunk_h, r_base, n_limbs, spread_r, spray_sz, n_sprays, dead_limbs, base_scrub = 4.2, 0.52, 7, 5.4, 3.8, 40, 2, 3
    elif species == "sapling":
        trunk_h, r_base, n_limbs, spread_r, spray_sz, n_sprays, dead_limbs, base_scrub = 2.6, 0.16, 4, 1.8, 2.3, 14, 0, 1
    else:  # hawthorn / smaller field-margin tree
        trunk_h, r_base, n_limbs, spread_r, spray_sz, n_sprays, dead_limbs, base_scrub = 2.8, 0.26, 5, 2.7, 2.9, 22, 0, 2

    trunk_h *= scale
    r_base *= scale
    spread_r *= scale
    spray_sz *= scale

    # Slightly leaning organic trunk spline
    lean_x = float(rng.uniform(-0.45, 0.45)) * scale
    lean_y = float(rng.uniform(-0.45, 0.45)) * scale
    t_pts = [
        base,
        base + np.array([lean_x * 0.25, lean_y * 0.25, trunk_h * 0.38]),
        base + np.array([lean_x * 0.65, lean_y * 0.65, trunk_h * 0.72]),
        base + np.array([lean_x, lean_y, trunk_h]),
    ]
    add_tube(bark_mesh, t_pts, [r_base * 1.25, r_base * 0.85, r_base * 0.66, r_base * 0.48], n_seg=7)

    crown_tips: List[np.ndarray] = []
    fork_origin = t_pts[2] * 0.35 + t_pts[3] * 0.65
    for i in range(n_limbs):
        az = yaw + (i / n_limbs) * 2.0 * math.pi + float(rng.uniform(-0.34, 0.34))
        elev = float(rng.uniform(0.45, 0.98)) if species != "ash" else float(rng.uniform(0.68, 1.18))
        l_len = spread_r * float(rng.uniform(0.78, 1.16))
        mid = fork_origin + np.array([
            math.cos(az) * l_len * 0.52,
            math.sin(az) * l_len * 0.52,
            l_len * 0.48 * math.sin(elev),
        ])
        tip = fork_origin + np.array([
            math.cos(az) * l_len,
            math.sin(az) * l_len,
            l_len * 0.88 * math.sin(elev) + float(rng.uniform(0.3, 1.3)) * scale,
        ])
        add_tube(bark_mesh, [fork_origin, mid, tip], [r_base * 0.44, r_base * 0.28, r_base * 0.14], n_seg=5)
        crown_tips.append(mid)
        crown_tips.append(tip)

    # Central leader branch for realistic irregular crown apex
    leader_tip = t_pts[3] + np.array([lean_x * 0.4, lean_y * 0.4, spread_r * 0.85])
    add_tube(bark_mesh, [t_pts[3], leader_tip], [r_base * 0.38, r_base * 0.12], n_seg=5)
    crown_tips.append(leader_tip)

    # Occasional bare weathered deadwood snags/branches peeking past foliage (rural realism!)
    for _ in range(dead_limbs):
        d_az = yaw + float(rng.uniform(0.0, 2.0 * math.pi))
        d_elev = float(rng.uniform(0.32, 0.92))
        d_len = spread_r * float(rng.uniform(0.85, 1.25))
        d_mid = fork_origin + np.array([math.cos(d_az) * d_len * 0.55, math.sin(d_az) * d_len * 0.55, d_len * 0.45 * math.sin(d_elev)])
        d_tip = fork_origin + np.array([math.cos(d_az) * d_len, math.sin(d_az) * d_len, d_len * 0.72 * math.sin(d_elev) + 0.4 * scale])
        add_tube(bark_mesh, [fork_origin, d_mid, d_tip], [r_base * 0.26, r_base * 0.15, r_base * 0.06], n_seg=5)
        if rng.random() < 0.7:
            f_az = d_az + float(rng.uniform(-0.65, 0.65))
            f_tip = d_mid + np.array([math.cos(f_az) * d_len * 0.38, math.sin(f_az) * d_len * 0.38, 0.55 * scale])
            add_tube(bark_mesh, [d_mid, f_tip], [r_base * 0.13, r_base * 0.05], n_seg=4)

    # Subtle low scrub/bramble collar at base of mature trees (grounds trunks naturally!)
    if base_scrub > 0:
        for bs in range(base_scrub):
            ba = yaw + float(rng.uniform(0.0, 2.0 * math.pi))
            br = r_base * 1.8 + float(rng.uniform(0.4, 1.6)) * scale
            bx, by = x + math.cos(ba) * br, y + math.sin(ba) * br
            bz = terrain_height(bx, by) - 0.35
            sh = float(rng.uniform(1.1, 2.1)) * min(scale, 1.25)
            _add_cupped_spray_card(
                leaf_mesh,
                np.array([bx, by, bz]),
                np.array([math.cos(ba) * 0.3, math.sin(ba) * 0.3, 1.0]),
                sh * 1.35,
                sh,
                roll=ba,
                cup=0.22,
            )

    # Layered cupped alpha-cutout branch sprays radiating around limb tips
    for s_i in range(n_sprays):
        anchor = crown_tips[int(rng.integers(0, len(crown_tips)))]
        jitter = np.array([
            float(rng.uniform(-1.1, 1.1)),
            float(rng.uniform(-1.1, 1.1)),
            float(rng.uniform(-0.6, 0.85)),
        ]) * scale
        pos = anchor + jitter
        out_vec = pos - (fork_origin + np.array([0.0, 0.0, 0.8 * scale]))
        out_vec[2] = abs(out_vec[2]) * 0.65 + float(rng.uniform(0.25, 1.0))
        if np.linalg.norm(out_vec) < 0.2:
            out_vec = np.array([0.0, 0.0, 1.0])
        sz_w = spray_sz * float(rng.uniform(0.76, 1.22))
        sz_h = sz_w * float(rng.uniform(0.84, 1.14))
        _add_cupped_spray_card(
            leaf_mesh,
            pos - (out_vec / np.linalg.norm(out_vec)) * (sz_h * 0.28),
            out_vec,
            sz_w,
            sz_h,
            roll=float(rng.uniform(0.0, math.pi)),
            cup=float(rng.uniform(0.14, 0.28)),
        )


def _add_hedgerow_run(
    bark_mesh: SubMesh,
    shrub_mesh: SubMesh,
    p0: Tuple[float, float],
    p1: Tuple[float, float],
    rng: np.random.Generator,
    spacing_m: float = 3.8,
    height_range: Tuple[float, float] = (2.4, 4.4),
    gap_prob: float = 0.08,
) -> None:
    """Build an undulating organic field-margin hedgerow conforming to terrain slope."""
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    length = math.hypot(dx, dy)
    if length < 3.0:
        return
    ux, uy = dx / length, dy / length
    nx, ny = -uy, ux
    n_steps = max(2, int(round(length / spacing_m)))
    for i in range(n_steps + 1):
        t = i / n_steps
        x = p0[0] + dx * t + nx * float(rng.uniform(-1.3, 1.3))
        y = p0[1] + dy * t + ny * float(rng.uniform(-1.3, 1.3))
        if _in_arena_or_approach(x, y, margin=6.0):
            continue
        if rng.random() < gap_prob:
            continue
        z0 = terrain_height(x, y) - 0.55
        h = float(rng.uniform(*height_range))
        w = h * float(rng.uniform(1.05, 1.55))
        # Subtle internal woody stem
        if rng.random() < 0.55:
            add_cylinder(bark_mesh, (x, y, z0), (x + float(rng.uniform(-0.3, 0.3)), y + float(rng.uniform(-0.3, 0.3)), z0 + h * 0.65), 0.11, 0.05, n_seg=5)
        # 3 intersecting cupped shrub alpha-cutout sprays per clump -> solid organic volume from all angles!
        for k in range(3):
            az = math.atan2(uy, ux) + k * 1.05 + float(rng.uniform(-0.38, 0.38))
            tilt = float(rng.uniform(0.18, 0.52))
            direction = np.array([math.cos(az) * math.sin(tilt), math.sin(az) * math.sin(tilt), math.cos(tilt)])
            _add_cupped_spray_card(
                shrub_mesh,
                np.array([x + float(rng.uniform(-0.6, 0.6)), y + float(rng.uniform(-0.6, 0.6)), z0]),
                direction,
                w * float(rng.uniform(0.85, 1.18)),
                h * float(rng.uniform(0.82, 1.15)),
                roll=az + float(rng.uniform(-0.3, 0.3)),
                cup=0.22,
            )


# ---------------------------------------------------------------------------
# Subtle Distant Weathered Farm Outbuildings & Silos
# ---------------------------------------------------------------------------

def _add_gable_barn(
    wood_mesh: SubMesh,
    roof_mesh: SubMesh,
    x: float,
    y: float,
    yaw: float,
    lx: float,
    ly: float,
    wall_h: float,
    ridge_h: float,
) -> None:
    """Weathered pitched-roof rural timber barn with deep skirted foundation."""
    z0 = terrain_height(x, y)
    skirt = 2.4
    m = rotation_matrix_xyz(0.0, 0.0, yaw)
    c_base = np.array([x, y, z0], dtype=np.float64)

    def tr(pt: Sequence[float]) -> np.ndarray:
        return (np.asarray(pt, dtype=np.float64) @ m.T) + c_base

    # Main wall shell extending -2.4m underground so hillsides never expose floating corners
    add_box(wood_mesh, (lx, ly, wall_h + skirt), tr([0.0, 0.0, (wall_h - skirt) * 0.5]), m, uv_scale=0.35)
    # Gable triangle ends
    hx, hy = lx * 0.5, ly * 0.5
    for sx in (-1.0, 1.0):
        px = sx * hx
        p_l = tr([px, -hy, wall_h])
        p_r = tr([px, hy, wall_h])
        p_t = tr([px, 0.0, wall_h + ridge_h])
        if sx > 0:
            wood_mesh.add_raw(np.array([p_l, p_r, p_t]), np.array([[0, 0], [1, 0], [0.5, 0.6]]), np.array([[0, 1, 2]], dtype=np.int32))
        else:
            wood_mesh.add_raw(np.array([p_r, p_l, p_t]), np.array([[0, 0], [1, 0], [0.5, 0.6]]), np.array([[0, 1, 2]], dtype=np.int32))
    # Overhanging corrugated pitched roof planes
    oh_x, oh_y = 0.55, 0.60
    slope_drop = ridge_h * (oh_y / max(hy, 1e-3))
    for sy in (-1.0, 1.0):
        c0 = tr([-hx - oh_x, sy * (hy + oh_y), wall_h - slope_drop])
        c1 = tr([hx + oh_x, sy * (hy + oh_y), wall_h - slope_drop])
        c2 = tr([hx + oh_x, 0.0, wall_h + ridge_h + 0.06])
        c3 = tr([-hx - oh_x, 0.0, wall_h + ridge_h + 0.06])
        if sy > 0:
            add_quad(roof_mesh, [c1, c0, c3, c2], [[0, 0], [lx * 0.35, 0], [lx * 0.35, ly * 0.25], [0, ly * 0.25]], double_sided=True)
        else:
            add_quad(roof_mesh, [c0, c1, c2, c3], [[0, 0], [lx * 0.35, 0], [lx * 0.35, ly * 0.25], [0, ly * 0.25]], double_sided=True)


def _add_lean_to(wood_mesh: SubMesh, roof_mesh: SubMesh, x: float, y: float, yaw: float, lx: float, ly: float, h_low: float, h_high: float) -> None:
    z0 = terrain_height(x, y)
    skirt = 2.0
    m = rotation_matrix_xyz(0.0, 0.0, yaw)
    c_base = np.array([x, y, z0], dtype=np.float64)
    def tr(pt: Sequence[float]) -> np.ndarray:
        return (np.asarray(pt, dtype=np.float64) @ m.T) + c_base
    hx, hy = lx * 0.5, ly * 0.5
    # Back wall + 2 side walls + corner timber posts
    add_box(wood_mesh, (lx, 0.25, h_high + skirt), tr([0.0, hy - 0.12, (h_high - skirt) * 0.5]), m, uv_scale=0.35)
    for sx in (-1.0, 1.0):
        add_box(wood_mesh, (0.25, ly, h_low + skirt), tr([sx * (hx - 0.12), 0.0, (h_low - skirt) * 0.5]), m, uv_scale=0.35)
    add_quad(
        roof_mesh,
        [tr([-hx - 0.35, -hy - 0.45, h_low - 0.1]), tr([hx + 0.35, -hy - 0.45, h_low - 0.1]),
         tr([hx + 0.35, hy + 0.35, h_high + 0.12]), tr([-hx - 0.35, hy + 0.35, h_high + 0.12])],
        [[0, 0], [lx * 0.35, 0], [lx * 0.35, ly * 0.35], [0, ly * 0.35]],
        double_sided=True,
    )


def _add_silo(galv_mesh: SubMesh, x: float, y: float, radius: float, height: float) -> None:
    z0 = terrain_height(x, y) - 2.2
    add_cylinder(galv_mesh, (x, y, z0), (x, y, z0 + height + 2.2), radius, radius, n_seg=18)
    add_cylinder(galv_mesh, (x, y, z0 + height + 2.2), (x, y, z0 + height + 2.2 + radius * 0.85), radius + 0.15, 0.12, n_seg=18)


def _add_utility_pole_line(wood_mesh: SubMesh, wire_mesh: SubMesh, poles_xy: Sequence[Tuple[float, float]]) -> None:
    """Weathered roadside wooden utility poles with cross-arms and thin outer wires (OUTSIDE fence only!)."""
    ins_pts: List[List[np.ndarray]] = [[], [], []]
    for i, (px, py) in enumerate(poles_xy):
        assert _in_arena_or_approach(px, py, margin=2.0) is False, f"Pole inside arena/approach: {(px, py)}"
        z0 = terrain_height(px, py)
        # Orientation along pole line
        if i < len(poles_xy) - 1:
            dx, dy = poles_xy[i + 1][0] - px, poles_xy[i + 1][1] - py
        else:
            dx, dy = px - poles_xy[i - 1][0], py - poles_xy[i - 1][1]
        yaw = math.atan2(dy, dx)
        m = rotation_matrix_xyz(0.0, 0.0, yaw)
        top_z = z0 + 9.2
        add_cylinder(wood_mesh, (px, py, z0 - 0.9), (px, py, top_z), 0.17, 0.12, n_seg=8)
        # Cross-arm perpendicular to line
        arm_z = top_z - 0.55
        add_box(wood_mesh, (0.14, 2.55, 0.16), (px, py, arm_z), m, uv_scale=0.6)
        # 3 wire anchor points along cross-arm
        for wi, wy_off in enumerate([-1.05, 0.0, 1.05]):
            pt = np.array([px, py, arm_z + 0.18]) + (np.array([0.0, wy_off, 0.0]) @ m.T)
            add_cylinder(wire_mesh, pt - np.array([0.0, 0.0, 0.14]), pt + np.array([0.0, 0.0, 0.04]), 0.045, 0.032, n_seg=6)
            ins_pts[wi].append(pt)

    # Catenary droop wires strictly between consecutive OUTER poles
    for wi in range(3):
        pts = ins_pts[wi]
        for i in range(len(pts) - 1):
            a, b = pts[i], pts[i + 1]
            span = []
            for k in range(7):
                t = k / 6.0
                sag = 0.72 * 4.0 * t * (1.0 - t)
                span.append(a * (1.0 - t) + b * t - np.array([0.0, 0.0, sag]))
            add_tube(wire_mesh, span, 0.022, n_seg=4, cap_start=False, cap_end=False)


# ---------------------------------------------------------------------------
# Main Build
# ---------------------------------------------------------------------------

def main() -> None:
    t0 = time.perf_counter()
    MESH_DIR.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(202612)

    # Batched SubMeshes by material (minimizes ogre2 draw calls!)
    m_furrows = SubMesh("field_furrows", smooth=True)
    m_withered = SubMesh("field_withered", smooth=True)
    m_sparse = SubMesh("field_sparse", smooth=True)
    m_leafy = SubMesh("field_leafy", smooth=True)
    m_soil = SubMesh("field_soil", smooth=True)
    m_track = SubMesh("dirt_track", smooth=True)

    m_bark_oak = SubMesh("bark_oak", smooth=True)
    m_bark_grey = SubMesh("bark_grey", smooth=True)
    m_leaf_broad = SubMesh("leaf_broad", smooth=True)
    m_leaf_olive = SubMesh("leaf_olive", smooth=True)
    m_shrub = SubMesh("shrub", smooth=True)

    m_barn_wood = SubMesh("barn_wood", smooth=False)
    m_plaster = SubMesh("plaster_wall", smooth=False)
    m_roof_rust = SubMesh("roof_rust", smooth=False)
    m_roof_galv = SubMesh("roof_galv", smooth=False)
    m_poles_wood = SubMesh("poles_wood", smooth=True)
    m_wires = SubMesh("wires", smooth=True)

    m_verge_dry = SubMesh("verge_dry", smooth=True)
    m_verge_soil = SubMesh("verge_soil", smooth=True)
    m_bark_far = SubMesh("bark_far", smooth=True)
    m_leaf_far = SubMesh("leaf_far", smooth=True)

    # 1. Ragged RGBA-feathered transition verge patches (NO sharp polygon borders at south gate or arena edge!)
    # Scattered sparsely along outer hedgerow bases & field margins only (keeping south gate [-42, 42] clean!).
    def add_verge_blob(mesh: SubMesh, cx: float, cy: float, rx: float, ry: float, yaw: float, z_lift: float = 0.14) -> None:
        m_rot = rotation_matrix_xyz(0.0, 0.0, yaw)
        n = 4
        verts, uvs, faces = [], [], []
        for j in range(n + 1):
            tv = j / n
            ly = (tv * 2.0 - 1.0) * ry
            for i in range(n + 1):
                tu = i / n
                lx = (tu * 2.0 - 1.0) * rx
                wp = np.array([lx, ly, 0.0]) @ m_rot.T
                wx, wy = cx + float(wp[0]), cy + float(wp[1])
                verts.append([wx, wy, terrain_height(wx, wy) + z_lift])
                uvs.append([tu, tv])
        for j in range(n):
            for i in range(n):
                a = j * (n + 1) + i
                faces.append([a, a + 1, a + n + 2])
                faces.append([a, a + n + 2, a + n + 1])
        mesh.add_raw(np.asarray(verts), np.asarray(uvs), np.asarray(faces, dtype=np.int32))

    # Scatter irregular non-overlapping ragged grass/soil tufts along north, west, east margins & outer south flanks
    verge_anchors: List[Tuple[float, float]] = []
    for vx in np.linspace(-265.0, 265.0, 14):
        verge_anchors.append((float(vx) + float(rng.uniform(-10, 10)), 268.0 + float(rng.uniform(-8, 12))))
    for vy in np.linspace(-20.0, 250.0, 9):
        verge_anchors.append((-234.0 + float(rng.uniform(-10, 8)), float(vy) + float(rng.uniform(-10, 10))))
        verge_anchors.append((234.0 + float(rng.uniform(-8, 10)), float(vy) + float(rng.uniform(-10, 10))))
    for vx in [-190, -148, -108, -68, 68, 108, 148, 190]:
        verge_anchors.append((float(vx) + float(rng.uniform(-8, 8)), -44.0 + float(rng.uniform(-10, 6))))
    for vi, (vx, vy) in enumerate(verge_anchors):
        if _in_arena_or_approach(vx, vy, margin=6.0):
            continue
        use_soil = (vi % 4 == 0)
        rx = float(rng.uniform(14.0, 26.0))
        ry = float(rng.uniform(10.0, 18.0))
        add_verge_blob(m_verge_soil if use_soil else m_verge_dry, vx, vy, rx, ry, float(rng.uniform(0, 6.28)), z_lift=0.14 + (0.015 if use_soil else 0.0))

    # 2. Large Irregular Rural Agricultural Patchwork across outer rolling hills (edges justified by hedgerows!)
    # Removed harsh unhedged foreground wedges beside south gate — only credible distant/hedged fields!
    parcels = [
        # North midground farmland (framed by continuous hedgerows on parcel borders)
        ((-540, 308, -260, 540), m_furrows, 22.0, 0.12),
        ((-258, 322, 22, 560), m_withered, 30.0, 0.35),
        ((24, 316, 295, 575), m_furrows, 24.0, -0.22),
        ((296, 306, 610, 565), m_leafy, 32.0, 0.40),
        ((-880, 320, -545, 680), m_withered, 36.0, 0.25),
        ((-520, 545, -140, 880), m_sparse, 38.0, -0.15),
        ((-135, 565, 285, 920), m_soil, 28.0, 0.18),
        ((290, 578, 760, 940), m_furrows, 28.0, 0.52),
        # West hills
        ((-580, -45, -288, 298), m_leafy, 30.0, 0.30),
        ((-910, 15, -585, 315), m_furrows, 24.0, 0.08),
        ((-560, -340, -230, -50), m_withered, 30.0, -0.28),
        ((-920, -380, -565, 10), m_sparse, 38.0, 0.40),
        # East hills
        ((294, -42, 595, 296), m_furrows, 24.0, 1.35),
        ((600, -10, 920, 320), m_withered, 36.0, 0.22),
        ((242, -330, 585, -48), m_sparse, 30.0, 0.15),
        ((590, -390, 910, -15), m_leafy, 34.0, -0.30),
        # South hills well behind road flanks (strictly clear of [-68, +68] near gate -> ZERO sharp foreground wedges!)
        ((-320, -480, -76, -155), m_furrows, 24.0, 0.06),
        ((76, -480, 325, -155), m_withered, 30.0, -0.18),
        ((-340, -760, -72, -485), m_sparse, 36.0, 0.30),
        ((72, -760, 340, -485), m_furrows, 28.0, 1.48),
    ]
    for (x0, y0, x1, y1), mesh, uvs, ang in parcels:
        poly = _jitter_rect_poly(x0, y0, x1, y1, rng, jitter=20.0, segs=5)
        _add_conforming_grid_patch(mesh, poly, uv_scale=uvs, uv_angle=ang, z_lift=0.42, subdiv_m=24.0)

    # 3. Winding Rural Dirt/Gravel Tracks connecting outbuildings outside the fence
    _add_track_ribbon(m_track, [(-34, -420), (-38, -240), (-36, -90), (-260, -68), (-288, 120), (-284, 292), (-520, 340)], half_w=2.8, z_lift=0.52)
    _add_track_ribbon(m_track, [(240, -56), (295, -52), (318, 140), (315, 302), (560, 325)], half_w=2.6, z_lift=0.52)
    _add_track_ribbon(m_track, [(-284, 292), (-80, 316), (120, 314), (315, 302)], half_w=2.4, z_lift=0.52)

    # 4. Continuous Undulating Hedgerows tracing REAL field-parcel boundaries!
    hedgerow_runs = [
        # Outer north margin (organic curved runs with natural gateways)
        ((-270, 268), (-115, 276)), ((-95, 278), (48, 272)), ((76, 274), (255, 266)),
        # Outer west margin
        ((-234, -22), (-244, 118)), ((-242, 134), (-238, 258)),
        # Outer east margin
        ((232, -24), (240, 96)), ((238, 118), (236, 258)),
        # South flanks (outside +-34m approach corridor!)
        ((-228, -36), (-125, -42)), ((-106, -40), (-38, -34)),
        ((38, -36), (118, -42)), ((138, -40), (226, -34)),
        # Mid-distance agricultural parcel hedgerows (gives HUGE real countryside depth!)
        ((-540, 310), (-268, 308)), ((-258, 320), (22, 318)), ((24, 316), (292, 312)), ((298, 310), (595, 306)),
        ((-258, 322), (-256, 545)), ((22, 322), (24, 558)), ((295, 314), (298, 560)),
        ((-540, 542), (-260, 545)), ((-255, 560), (20, 556)), ((25, 568), (292, 562)),
        ((-560, -45), (-290, -42)), ((296, -42), (585, -45)),
        ((-288, -38), (-288, 285)), ((294, -38), (294, 288)),
        ((-230, -142), (-42, -138)), ((42, -138), (236, -142)),
        # Enclose fallow loam parcel & far south field borders so every field boundary is justified!
        ((-138, 565), (-135, 910)), ((282, 568), (288, 915)), ((-136, 912), (286, 916)),
        ((-318, -152), (-74, -155)), ((74, -155), (322, -152)),
        ((-75, -155), (-76, -478)), ((75, -155), (76, -478)),
    ]
    for p0, p1 in hedgerow_runs:
        _add_hedgerow_run(m_bark_grey, m_shrub, p0, p1, rng, spacing_m=3.1, height_range=(2.8, 5.2), gap_prob=0.08)

    # 5. Habitat-clustered varying-age Broadleaf Trees (hedgerows, drainage swales, farmsteads, 2 horizon tiers!)
    tree_placements: List[Tuple[float, float, str, float]] = []
    # Hedgerow & arena-perimeter framing clusters (mixed ages: sapling + oak + ash + hawthorn + veteran pasture!)
    for (p0, p1) in hedgerow_runs[:14]:
        dx, dy = p1[0] - p0[0], p1[1] - p0[1]
        n_groups = max(1, int(math.hypot(dx, dy) / 62.0))
        for _ in range(n_groups):
            t = float(rng.uniform(0.08, 0.92))
            gx = p0[0] + dx * t + float(rng.uniform(-8.0, 8.0))
            gy = p0[1] + dy * t + float(rng.uniform(-8.0, 8.0))
            # Organic uneven mini-group of 1..3 mixed-age trees
            for k in range(int(rng.integers(1, 4))):
                tx = gx + float(rng.uniform(-9.0, 9.0))
                ty = gy + float(rng.uniform(-8.0, 8.0))
                if _in_arena_or_approach(tx, ty, margin=14.0):
                    continue
                sp = str(rng.choice(["oak", "ash", "hawthorn", "sapling", "pasture"], p=[0.28, 0.24, 0.20, 0.16, 0.12]))
                tree_placements.append((tx, ty, sp, float(rng.uniform(0.84, 1.38))))

    # Scattered iconic solitary & paired trees anchored along outer field margins / swales
    for _ in range(36):
        ang = float(rng.uniform(0.0, 2.0 * math.pi))
        rad = float(rng.uniform(265.0, 620.0))
        tx = math.cos(ang) * rad
        ty = 115.0 + math.sin(ang) * rad * 0.88
        if _in_arena_or_approach(tx, ty, margin=18.0):
            continue
        sp = str(rng.choice(["oak", "ash", "pasture", "hawthorn", "sapling"], p=[0.30, 0.24, 0.20, 0.16, 0.10]))
        tree_placements.append((tx, ty, sp, float(rng.uniform(0.92, 1.48))))

    # Farmstead windbreak clusters framing the outbuildings
    farm_groves = [(-298, 304), (-272, 314), (-308, 282), (332, 316), (296, 322), (282, -70), (254, -46), (-286, -86), (-36, 428), (18, 434)]
    for gx, gy in farm_groves:
        for _ in range(3):
            tx = gx + float(rng.uniform(-16.0, 16.0))
            ty = gy + float(rng.uniform(-14.0, 14.0))
            sp = str(rng.choice(["oak", "ash", "pasture", "sapling"]))
            tree_placements.append((tx, ty, sp, float(rng.uniform(0.95, 1.44))))

    for i, (tx, ty, sp, sc) in enumerate(tree_placements):
        bark_m = m_bark_oak if (i % 2 == 0) else m_bark_grey
        leaf_m = m_leaf_broad if sp in ("oak", "hawthorn", "sapling") else m_leaf_olive
        _add_broadleaf_tree(bark_m, leaf_m, tx, ty, sp, sc, float(rng.uniform(0.0, 2.0 * math.pi)), rng)

    # TWO distinct silhouette distances breaking up the bare smooth green horizon hills (cast_shadows=False for speed!)
    # Tier 1: Mid-distance irregular ridge copses (440..660 m)
    # Tier 2: Far horizon undulating woodland belts (760..1120 m)
    far_groups = [
        # Tier 1 North/East/West/South flanks
        (-520, 610, 5, 1.4), (-380, 650, 4, 1.3), (-210, 640, 6, 1.5), (-20, 620, 5, 1.4),
        (170, 645, 5, 1.5), (340, 630, 6, 1.4), (510, 580, 4, 1.4),
        (-610, 290, 5, 1.4), (-640, 70, 4, 1.4), (-580, -160, 4, 1.3),
        (610, 250, 5, 1.4), (640, 30, 5, 1.4), (590, -190, 4, 1.3),
        (-280, -340, 4, 1.3), (280, -340, 4, 1.3),
        # Tier 2 Far ridge skyline (undulating woodland silhouettes perched right on the visible horizon crests!)
        (-780, 740, 7, 2.3), (-580, 780, 8, 2.4), (-380, 800, 8, 2.5), (-180, 810, 8, 2.4),
        (20, 815, 8, 2.5), (220, 805, 8, 2.4), (420, 790, 8, 2.4), (620, 760, 7, 2.3), (780, 710, 6, 2.2),
        (-760, 420, 6, 2.2), (-780, 140, 7, 2.4), (-760, -160, 6, 2.2),
        (760, 380, 7, 2.3), (780, 110, 6, 2.4), (740, -190, 6, 2.2),
        # South crest visible from staging_pad_fence looking south!
        (-420, -480, 7, 2.4), (-220, -520, 8, 2.5), (-40, -540, 6, 2.3), (140, -520, 7, 2.4), (340, -490, 7, 2.3), (520, -460, 6, 2.2),
        (-520, -680, 6, 2.2), (520, -680, 6, 2.2),
    ]
    far_tree_count = 0
    for gx, gy, n_t, sc_base in far_groups:
        for _ in range(n_t):
            tx = gx + float(rng.uniform(-48.0, 48.0))
            ty = gy + float(rng.uniform(-34.0, 34.0))
            if abs(tx) < 60.0 and ty < -40.0:
                continue
            sp = str(rng.choice(["oak", "ash", "pasture"], p=[0.42, 0.30, 0.28]))
            sc = sc_base * float(rng.uniform(0.76, 1.28))
            _add_broadleaf_tree(m_bark_far, m_leaf_far, tx, ty, sp, sc, float(rng.uniform(0.0, 2.0 * math.pi)), rng)
            far_tree_count += 1

    # 6. Subtle Distant Weathered Farm Outbuildings & Silos (strictly OUTSIDE fence!)
    # NW Farm Complex
    _add_gable_barn(m_barn_wood, m_roof_rust, -285.0, 294.0, 0.14, 14.0, 8.5, 4.4, 2.2)
    _add_lean_to(m_barn_wood, m_roof_galv, -271.0, 284.0, 0.14, 9.0, 5.4, 3.0, 4.2)
    _add_silo(m_roof_galv, -298.0, 284.0, 2.4, 9.6)
    # NE Farmstead
    _add_gable_barn(m_plaster, m_roof_galv, 315.0, 304.0, -0.22, 11.5, 7.6, 3.8, 2.1)
    _add_gable_barn(m_barn_wood, m_roof_rust, 300.0, 291.0, 1.35, 7.5, 4.8, 2.8, 1.4)
    # SE Field Barn
    _add_gable_barn(m_barn_wood, m_roof_rust, 268.0, -58.0, 0.35, 10.5, 6.5, 3.5, 1.8)
    # SW Pasture Shelter
    _add_lean_to(m_barn_wood, m_roof_rust, -272.0, -74.0, -0.42, 8.0, 4.8, 2.6, 3.6)
    # Far North Landmark Silo & Barn on horizon rise (visible looking north across arena!)
    _add_gable_barn(m_barn_wood, m_roof_rust, -18.0, 424.0, 0.08, 13.0, 8.0, 4.2, 2.1)
    _add_silo(m_roof_galv, -6.0, 422.0, 2.2, 9.0)
    _add_silo(m_roof_galv, -0.8, 423.0, 1.9, 7.6)

    # 7. Roadside Wooden Utility Poles (OUTSIDE fence ONLY — ZERO overhead wires crossing arena!)
    _add_utility_pole_line(m_poles_wood, m_wires, [(-34.0, -38.0), (-34.0, -82.0), (-34.0, -126.0), (-34.0, -170.0), (-34.0, -214.0), (-34.0, -258.0)])
    _add_utility_pole_line(m_poles_wood, m_wires, [(248.0, -24.0), (248.0, 24.0), (248.0, 72.0), (248.0, 120.0), (248.0, 168.0), (248.0, 216.0), (248.0, 264.0)])

    # Write batched OBJs & manifest.json
    layers = [
        ("field_furrows", m_furrows, {"albedo_map": "surroundings_assets/textures/field_furrows_albedo.png", "normal_map": "surroundings_assets/textures/field_furrows_normal.png", "roughness": 0.94, "metalness": 0.0}, False),
        ("field_withered", m_withered, {"albedo_map": "surroundings_assets/textures/field_withered_albedo.png", "roughness": 0.93, "metalness": 0.0}, False),
        ("field_sparse", m_sparse, {"albedo_map": "surroundings_assets/textures/field_sparse_albedo.png", "roughness": 0.93, "metalness": 0.0}, False),
        ("field_leafy", m_leafy, {"albedo_map": "surroundings_assets/textures/field_leafy_albedo.png", "roughness": 0.90, "metalness": 0.0}, False),
        ("field_soil", m_soil, {"albedo_map": "surroundings_assets/textures/field_soil_albedo.png", "roughness": 0.96, "metalness": 0.0}, False),
        ("verge_dry", m_verge_dry, {"albedo_map": "surroundings_assets/textures/verge_dry_feathered.png", "roughness": 0.95, "metalness": 0.0, "alpha_cutout": True}, False),
        ("verge_soil", m_verge_soil, {"albedo_map": "surroundings_assets/textures/verge_soil_feathered.png", "roughness": 0.96, "metalness": 0.0, "alpha_cutout": True}, False),
        ("dirt_track", m_track, {"albedo_map": "surroundings_assets/textures/dirt_track_albedo.png", "roughness": 0.92, "metalness": 0.0}, False),
        ("bark_oak", m_bark_oak, {"albedo_map": "surroundings_assets/textures/bark_oak_albedo.png", "normal_map": "surroundings_assets/textures/bark_oak_normal.png", "roughness": 0.94, "metalness": 0.0}, True),
        ("bark_grey", m_bark_grey, {"albedo_map": "surroundings_assets/textures/bark_grey_albedo.png", "roughness": 0.94, "metalness": 0.0}, True),
        ("leaf_broad", m_leaf_broad, {"albedo_map": "surroundings_assets/textures/leaf_broad_cutout.png", "roughness": 0.86, "metalness": 0.0, "double_sided": True, "alpha_cutout": True}, True),
        ("leaf_olive", m_leaf_olive, {"albedo_map": "surroundings_assets/textures/leaf_olive_cutout.png", "roughness": 0.86, "metalness": 0.0, "double_sided": True, "alpha_cutout": True}, True),
        ("bark_far", m_bark_far, {"albedo_map": "surroundings_assets/textures/bark_grey_albedo.png", "roughness": 0.94, "metalness": 0.0}, False),
        ("leaf_far", m_leaf_far, {"albedo_map": "surroundings_assets/textures/leaf_broad_cutout.png", "roughness": 0.88, "metalness": 0.0, "double_sided": True, "alpha_cutout": True}, False),
        ("shrub", m_shrub, {"albedo_map": "surroundings_assets/textures/shrub_cutout.png", "roughness": 0.88, "metalness": 0.0, "double_sided": True, "alpha_cutout": True}, True),
        ("barn_wood", m_barn_wood, {"albedo_map": "surroundings_assets/textures/barn_wood_albedo.png", "normal_map": "surroundings_assets/textures/barn_wood_normal.png", "roughness": 0.88, "metalness": 0.0}, True),
        ("plaster_wall", m_plaster, {"albedo_map": "surroundings_assets/textures/plaster_wall_albedo.png", "roughness": 0.92, "metalness": 0.0}, True),
        ("roof_rust", m_roof_rust, {"albedo_map": "surroundings_assets/textures/barn_roof_rust_albedo.png", "normal_map": "surroundings_assets/textures/barn_roof_rust_normal.png", "roughness": 0.62, "metalness": 0.45, "double_sided": True}, True),
        ("roof_galv", m_roof_galv, {"albedo_map": "surroundings_assets/textures/barn_roof_galv_albedo.png", "roughness": 0.48, "metalness": 0.65, "double_sided": True}, True),
        ("poles_wood", m_poles_wood, {"albedo_map": "surroundings_assets/textures/bark_grey_albedo.png", "roughness": 0.92, "metalness": 0.0}, True),
        ("wires", m_wires, {"diffuse": [0.16, 0.16, 0.17, 1.0], "roughness": 0.65, "metalness": 0.35}, False),
    ]

    entries = []
    total_tris = 0
    for name, sm, mat, cast_sh in layers:
        fname = f"{name}.obj"
        stats = sm.write_obj(MESH_DIR / fname)
        total_tris += int(stats["tris"])
        entries.append({
            "name": name,
            "mesh": f"surroundings_assets/meshes/{fname}",
            "material": mat,
            "cast_shadows": cast_sh,
            "stats": stats,
        })

    manifest = {
        "schema_version": 2,
        "asset_root_rel": "surroundings_assets",
        "num_trees": len(tree_placements) + far_tree_count,
        "num_mid_trees": len(tree_placements),
        "num_horizon_trees": far_tree_count,
        "num_hedgerow_runs": len(hedgerow_runs),
        "num_field_parcels": len(parcels),
        "num_verge_patches": len(verge_anchors),
        "total_tris": total_tris,
        "layers": entries,
    }
    (HERE / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    dt = time.perf_counter() - t0
    print(f"Done in {dt:.1f}s: {len(entries)} batched OBJ layers, {total_tris:,} tris, {len(tree_placements)} mid + {far_tree_count} horizon trees, {len(hedgerow_runs)} hedgerow runs, {len(parcels)} hedged parcels, {len(verge_anchors)} ragged verge anchors.")


if __name__ == "__main__":
    main()
