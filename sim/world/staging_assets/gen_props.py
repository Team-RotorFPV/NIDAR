"""High-detail procedural meshes for the NIDAR launch mat, canopies, GCS, and jury props.

All coordinates are right-handed ENU meters (X east, Y north, Z up), grounded to min_z = 0.0.
Front faces of tables, laptops, signs, antennas, and chairs default to facing +Y (NORTH)
unless rotated by placement yaw.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Dict, List, Sequence, Tuple

import numpy as np

from geom_lib import (
    SubMesh,
    add_box,
    add_cylinder,
    add_ellipsoid,
    add_loft,
    add_quad,
    add_sheet_grid,
    add_tube,
    make_ellipse_ring,
    rotation_matrix_xyz,
)

MAT_SIZE_M = 3.6576
MAT_TOP_Z = 0.012


def _finish_model(
    mesh_dir: Path,
    model_name: str,
    parts: List[Tuple[str, SubMesh, Dict[str, object]]],
    collision_boxes: List[Dict[str, object]] | None = None,
    ground: bool = True,
) -> Dict[str, object]:
    # Ground all sub-meshes together so lowest point touches z = 0.000
    all_lo = np.min([sm.bounds()[0] for _, sm, _ in parts], axis=0)
    if ground and abs(float(all_lo[2])) > 1e-6:
        shift_z = -float(all_lo[2])
        for _, sm, _ in parts:
            sm.transform(offset=(0.0, 0.0, shift_z))
    else:
        shift_z = 0.0

    visuals = []
    lo_list, hi_list = [], []
    for p_name, sm, mat in parts:
        fname = f"{model_name}_{p_name}.obj"
        stats = sm.write_obj(mesh_dir / fname)
        lo_list.append(stats["min"])
        hi_list.append(stats["max"])
        visuals.append({
            "name": p_name,
            "mesh": f"staging_assets/meshes/{fname}",
            "material": mat,
            "stats": stats,
        })
    bmin = np.min(np.asarray(lo_list), axis=0)
    bmax = np.max(np.asarray(hi_list), axis=0)
    if collision_boxes is None:
        size = np.maximum(bmax - bmin, 0.04)
        center = 0.5 * (bmin + bmax)
        collision_boxes = [{
            "center": [round(float(x), 4) for x in center],
            "size": [round(float(x), 4) for x in size],
        }]
    elif shift_z != 0.0:
        for cb in collision_boxes:
            cb["center"][2] = round(float(cb["center"][2]) + shift_z, 4)

    return {
        "visuals": visuals,
        "collision": collision_boxes,
        "bounds_min": [round(float(x), 4) for x in bmin],
        "bounds_max": [round(float(x), 4) for x in bmax],
    }


def _solid_mat(rgb: Sequence[float], rough: float = 0.55, metal: float = 0.0, spec: float = 0.25, emissive: Sequence[float] | None = None) -> Dict[str, object]:
    m: Dict[str, object] = {
        "ambient": [rgb[0] * 0.85, rgb[1] * 0.85, rgb[2] * 0.85, 1.0],
        "diffuse": [rgb[0], rgb[1], rgb[2], 1.0],
        "specular": [spec, spec, spec, 1.0],
        "roughness": rough,
        "metalness": metal,
    }
    if emissive is not None:
        m["emissive"] = [emissive[0], emissive[1], emissive[2], 1.0]
    return m


def _tex_mat(
    albedo: str,
    normal: str | None = None,
    rough_map: str | None = None,
    rough: float = 0.78,
    metal: float = 0.0,
    spec: float = 0.14,
    emissive_map: str | None = None,
    emissive: Sequence[float] | None = None,
    double_sided: bool = False,
) -> Dict[str, object]:
    m: Dict[str, object] = {
        "albedo_map": f"staging_assets/textures/{albedo}",
        "ambient": [0.85, 0.85, 0.85, 1.0],
        "diffuse": [1.0, 1.0, 1.0, 1.0],
        "specular": [spec, spec, spec, 1.0],
        "roughness": rough,
        "metalness": metal,
    }
    if normal:
        m["normal_map"] = f"staging_assets/textures/{normal}"
    if rough_map:
        m["roughness_map"] = f"staging_assets/textures/{rough_map}"
    if emissive_map:
        m["emissive_map"] = f"staging_assets/textures/{emissive_map}"
    if emissive is not None:
        m["emissive"] = [emissive[0], emissive[1], emissive[2], 1.0]
    if double_sided:
        m["double_sided"] = True
    return m


# ---------------------------------------------------------------------------
# 1. Weathered Pop-Up Field Canopies (6x3m and 3x3m)
# ---------------------------------------------------------------------------

def build_canopy(mesh_dir: Path, name: str, width_x: float, depth_y: float, tex_prefix: str) -> Dict[str, object]:
    hx, hy = width_x * 0.5, depth_y * 0.5
    eave_z = 2.12
    valance_h = 0.24
    peak_z = 2.98 if width_x <= 3.5 else 3.12
    # Ridge runs along X if 6x3, single point if 3x3
    ridge_hx = max(0.0, hx - hy)

    # 1) Sculpted canvas roof with realistic catenary sag between ridge & corners
    canvas = SubMesh("canvas", smooth=True)
    nx, ny = 20, 14
    xs = np.linspace(-hx, hx, nx)
    ys = np.linspace(-hy, hy, ny)
    grid = np.zeros((ny, nx, 3), dtype=np.float64)
    uvs = np.zeros((ny, nx, 2), dtype=np.float64)
    for j, y in enumerate(ys):
        for i, x in enumerate(xs):
            # Distance to nearest point on ridge segment [-ridge_hx, ridge_hx] x {0}
            rx = max(-ridge_hx, min(ridge_hx, x))
            dx = abs(x - rx) / max(hy, 1e-6)
            dy = abs(y) / max(hy, 1e-6)
            t_edge = max(dx, dy)  # 0 on ridge, 1 at eave
            # Slight concave fabric sag between ridge and eave
            sag = 0.085 * math.sin(math.pi * t_edge) * (0.45 + 0.55 * min(1.0, abs(x) / max(hx, 1e-6) + abs(y) / max(hy, 1e-6)))
            # Gentle ripple along eaves
            ripple = 0.014 * (t_edge ** 2) * math.sin(x * 3.1 + y * 2.4)
            z = peak_z - (peak_z - eave_z) * (t_edge ** 0.94) - sag + ripple
            grid[j, i] = [x, y, z]
            uvs[j, i] = [0.06 + 0.88 * (i / (nx - 1)), 0.06 + 0.88 * (j / (ny - 1))]
    add_sheet_grid(canvas, grid, uvs=uvs, double_sided=True)

    # 4 vertical valance flaps hanging slightly flared around eaves
    def add_valance(p0, p1, n_seg_v=14, outward=(0.0, 0.0)):
        vg = np.zeros((3, n_seg_v, 3), dtype=np.float64)
        vu = np.zeros((3, n_seg_v, 2), dtype=np.float64)
        for i in range(n_seg_v):
            t = i / (n_seg_v - 1)
            px = p0[0] + (p1[0] - p0[0]) * t
            py = p0[1] + (p1[1] - p0[1]) * t
            wave = 0.012 * math.sin(t * math.pi * 5.0)
            vg[0, i] = [px, py, eave_z]
            vg[1, i] = [px + outward[0] * 0.012, py + outward[1] * 0.012, eave_z - valance_h * 0.5]
            vg[2, i] = [px + outward[0] * (0.022 + wave), py + outward[1] * (0.022 + wave), eave_z - valance_h]
            vu[0, i] = [0.05 + 0.90 * t, 0.06]
            vu[1, i] = [0.05 + 0.90 * t, 0.03]
            vu[2, i] = [0.05 + 0.90 * t, 0.00]
        add_sheet_grid(canvas, vg, uvs=vu, double_sided=True)

    add_valance((-hx, -hy), (hx, -hy), 18, (0.0, -1.0))
    add_valance((hx, hy), (-hx, hy), 18, (0.0, 1.0))
    add_valance((hx, -hy), (hx, hy), 12, (1.0, 0.0))
    add_valance((-hx, hy), (-hx, -hy), 12, (-1.0, 0.0))

    # 2) Powder-coated steel telescoping legs + footplates + scissor truss arms
    # Heavy commercial 4-corner leg frame (no center post blocking operator seating/tables!).
    frame = SubMesh("frame", smooth=False)
    leg_xs = [-hx + 0.04, hx - 0.04]
    leg_ys = [-hy + 0.04, hy - 0.04]
    for lx in leg_xs:
        for ly in leg_ys:
            # Lower telescoping leg
            add_box(frame, (0.042, 0.042, 1.10), (lx, ly, 0.55))
            # Upper outer leg sleeve
            add_box(frame, (0.052, 0.052, eave_z - 0.95), (lx, ly, 0.95 + (eave_z - 0.95) * 0.5))
            # Footplate
            add_box(frame, (0.12, 0.12, 0.014), (lx, ly, 0.007))
            # Corner slider bracket
            add_box(frame, (0.076, 0.076, 0.076), (lx, ly, eave_z - 0.36))

    # Scissor truss X-bars along all bays
    z_top = eave_z - 0.08
    z_bot = eave_z - 0.42
    def add_scissor_span(p0, p1, bays):
        for b in range(bays):
            t0, t1 = b / bays, (b + 1) / bays
            a0 = np.array([p0[0] + (p1[0] - p0[0]) * t0, p0[1] + (p1[1] - p0[1]) * t0, z_top])
            a1 = np.array([p0[0] + (p1[0] - p0[0]) * t1, p0[1] + (p1[1] - p0[1]) * t1, z_bot])
            b0 = np.array([p0[0] + (p1[0] - p0[0]) * t0, p0[1] + (p1[1] - p0[1]) * t0, z_bot])
            b1 = np.array([p0[0] + (p1[0] - p0[0]) * t1, p0[1] + (p1[1] - p0[1]) * t1, z_top])
            add_cylinder(frame, a0, a1, 0.012, 0.012, n_seg=6)
            add_cylinder(frame, b0, b1, 0.012, 0.012, n_seg=6)

    for ly in leg_ys:
        add_scissor_span((-hx + 0.04, ly), (hx - 0.04, ly), 2 if width_x <= 3.5 else 4)
    for lx in (-hx + 0.04, hx - 0.04):
        add_scissor_span((lx, -hy + 0.04), (lx, hy - 0.04), 2)

    # Diagonal roof ribs tucked cleanly UNDER the catenary-sag canvas roof (zero poke-through!)
    rib_eave_z = eave_z - 0.19
    rib_peak_z = peak_z - 0.22
    peak_pts = [(-ridge_hx, 0.0, rib_peak_z), (ridge_hx, 0.0, rib_peak_z)] if ridge_hx > 0.05 else [(0.0, 0.0, rib_peak_z)]
    if ridge_hx > 0.05:
        add_cylinder(frame, peak_pts[0], peak_pts[1], 0.018, 0.018, n_seg=8)
    for px in (-ridge_hx, ridge_hx) if ridge_hx > 0.05 else (0.0,):
        add_cylinder(frame, (px, 0.0, eave_z - 0.24), (px, 0.0, rib_peak_z), 0.020, 0.020, n_seg=8)
        for ly in leg_ys:
            add_cylinder(frame, (px, ly, rib_eave_z), (px, 0.0, rib_peak_z), 0.013, 0.013, n_seg=6)
    for lx in (-hx + 0.04, hx - 0.04):
        p_near = peak_pts[0] if lx < 0 else peak_pts[-1]
        for ly in leg_ys:
            add_cylinder(frame, (lx, ly, rib_eave_z), p_near, 0.014, 0.014, n_seg=6)

    # 3) Canvas sandbag leg weights around each leg base
    sandbags = SubMesh("sandbags", smooth=True)
    for lx in leg_xs:
        for ly in leg_ys:
            for side_o in (-0.095, 0.095):
                add_ellipsoid(sandbags, (0.085, 0.072, 0.165), center=(lx + side_o, ly, 0.155), n_lat=7, n_lon=10)
            # Connector strap
            add_box(sandbags, (0.22, 0.05, 0.04), (lx, ly, 0.24))

    # 4) Angled tension guy lines + steel stakes at 4 outer corners
    ropes = SubMesh("guylines", smooth=True)
    stakes = SubMesh("stakes", smooth=True)
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            top_pt = (sx * (hx - 0.03), sy * (hy - 0.03), eave_z - 0.06)
            gnd_pt = (sx * (hx + 0.62), sy * (hy + 0.58), 0.02)
            add_cylinder(ropes, top_pt, gnd_pt, 0.0045, 0.0045, n_seg=5)
            add_cylinder(stakes, gnd_pt, (gnd_pt[0] + sx * 0.03, gnd_pt[1] + sy * 0.03, 0.09), 0.009, 0.008, n_seg=6)

    # 5) Subtle dark groundsheet tarp mat directly under canopy footprint (4mm thick, non-z-fighting)
    tarp = SubMesh("groundsheet", smooth=False)
    thx, thy = hx + 0.12, hy + 0.12
    add_box(tarp, (thx * 2.0, thy * 2.0, 0.005), (0.0, 0.0, 0.0025), uv_scale=0.65)

    # Collision ONLY for corner legs so operators/drones/kits can physically be under the canopy!
    col = []
    for lx in leg_xs:
        for ly in leg_ys:
            col.append({"center": [round(lx, 3), round(ly, 3), round(eave_z * 0.5, 3)], "size": [0.16, 0.16, round(eave_z, 3)]})
    # Plus thin roof slab collision
    col.append({"center": [0.0, 0.0, round(eave_z + 0.35, 3)], "size": [round(width_x, 3), round(depth_y, 3), 0.72]})

    parts = [
        ("canvas", canvas, _tex_mat(f"{tex_prefix}_albedo.png", f"{tex_prefix}_normal.png", f"{tex_prefix}_roughness.png", rough=0.86, spec=0.09, double_sided=True)),
        ("frame", frame, _solid_mat([0.22, 0.24, 0.26], rough=0.45, metal=0.72, spec=0.42)),
        ("sandbags", sandbags, _tex_mat("sandbag_albedo.png", "sandbag_normal.png", "sandbag_roughness.png", rough=0.94, spec=0.05)),
        ("guylines", ropes, _solid_mat([0.64, 0.58, 0.44], rough=0.90, metal=0.0, spec=0.06)),
        ("stakes", stakes, _solid_mat([0.46, 0.48, 0.50], rough=0.40, metal=0.82, spec=0.50)),
        ("groundsheet", tarp, _tex_mat("tarp_ground_albedo.png", "tarp_ground_normal.png", "tarp_ground_roughness.png", rough=0.84, spec=0.09)),
    ]
    return _finish_model(mesh_dir, name, parts, collision_boxes=col, ground=True)


# ---------------------------------------------------------------------------
# 3. Folding Field Table (1.80 m x 0.75 m x 0.74 m)
# ---------------------------------------------------------------------------

def build_folding_table(mesh_dir: Path) -> Dict[str, object]:
    w, d, h = 1.80, 0.75, 0.74
    top_t = 0.048
    top = SubMesh("top", smooth=True)
    add_box(top, (w, d, top_t), (0.0, 0.0, h - top_t * 0.5), bevel=0.012)

    steel = SubMesh("frame", smooth=False)
    # Underside steel apron rails
    add_box(steel, (w - 0.14, 0.032, 0.034), (0.0, d * 0.5 - 0.08, h - top_t - 0.017))
    add_box(steel, (w - 0.14, 0.032, 0.034), (0.0, -d * 0.5 + 0.08, h - top_t - 0.017))
    # Wishbone folding legs on left/right ends
    for sx in (-1.0, 1.0):
        lx = sx * (w * 0.5 - 0.14)
        for sy in (-1.0, 1.0):
            ly_top = sy * (d * 0.5 - 0.13)
            ly_bot = sy * (d * 0.5 - 0.09)
            add_cylinder(steel, (lx, ly_bot, 0.018), (lx, ly_top, h - top_t), 0.016, 0.016, n_seg=10)
        # Crossbar between pair of legs
        add_cylinder(steel, (lx, -d * 0.5 + 0.10, 0.22), (lx, d * 0.5 - 0.10, 0.22), 0.013, 0.013, n_seg=8)
        # Angled diagonal locking brace up to underside center
        add_cylinder(steel, (lx, 0.0, 0.36), (lx - sx * 0.34, 0.0, h - top_t - 0.015), 0.010, 0.010, n_seg=8)

    feet = SubMesh("feet", smooth=True)
    for sx in (-1.0, 1.0):
        lx = sx * (w * 0.5 - 0.14)
        for sy in (-1.0, 1.0):
            ly_bot = sy * (d * 0.5 - 0.09)
            add_cylinder(feet, (lx, ly_bot, 0.0), (lx, ly_bot, 0.024), 0.020, 0.019, n_seg=10)

    col = [{"center": [0.0, 0.0, h * 0.5], "size": [w, d, h]}]
    parts = [
        ("top", top, _tex_mat("hdpe_table_albedo.png", "hdpe_table_normal.png", "hdpe_table_roughness.png", rough=0.58, spec=0.22)),
        ("frame", steel, _solid_mat([0.28, 0.30, 0.32], rough=0.42, metal=0.72, spec=0.40)),
        ("feet", feet, _solid_mat([0.10, 0.10, 0.11], rough=0.82, metal=0.0, spec=0.12)),
    ]
    return _finish_model(mesh_dir, "folding_table", parts, collision_boxes=col)


# ---------------------------------------------------------------------------
# 4. Folding Camp Chair (fabric variants, facing +Y)
# ---------------------------------------------------------------------------

def build_camp_chair(mesh_dir: Path, name: str, fabric_tex: str) -> Dict[str, object]:
    sw, sd = 0.54, 0.50
    seat_z = 0.44
    back_z = 0.90

    frame = SubMesh("frame", smooth=True)
    # 4 crossed X-frame leg pairs
    corners = [(-sw * 0.5, -sd * 0.5), (sw * 0.5, -sd * 0.5), (sw * 0.5, sd * 0.5), (-sw * 0.5, sd * 0.5)]
    # Front/Back X's
    for y in (-sd * 0.5, sd * 0.5):
        add_cylinder(frame, (-sw * 0.5, y, 0.012), (sw * 0.5, y, seat_z), 0.012, 0.012, n_seg=8)
        add_cylinder(frame, (sw * 0.5, y, 0.012), (-sw * 0.5, y, seat_z), 0.012, 0.012, n_seg=8)
    # Left/Right X's
    for x in (-sw * 0.5, sw * 0.5):
        add_cylinder(frame, (x, -sd * 0.5, 0.012), (x, sd * 0.5, seat_z), 0.012, 0.012, n_seg=8)
        add_cylinder(frame, (x, sd * 0.5, 0.012), (x, -sd * 0.5, seat_z), 0.012, 0.012, n_seg=8)
        # Front armrest vertical post
        add_cylinder(frame, (x, sd * 0.5, seat_z), (x, sd * 0.5, seat_z + 0.21), 0.012, 0.012, n_seg=8)
        # Tall rear backrest upright leaning slightly back (-Y)
        add_cylinder(frame, (x, -sd * 0.5, seat_z), (x, -sd * 0.5 - 0.11, back_z), 0.013, 0.013, n_seg=8)
        # Rubber feet
        for y in (-sd * 0.5, sd * 0.5):
            add_cylinder(frame, (x, y, 0.0), (x, y, 0.022), 0.020, 0.018, n_seg=8)

    # Sagged canvas seat + gently reclined curved backrest + fabric armrests + cupholder
    cloth = SubMesh("cloth", smooth=True)
    sg = np.zeros((7, 7, 3), dtype=np.float64)
    for j in range(7):
        ty = j / 6.0
        for i in range(7):
            tx = i / 6.0
            x = -sw * 0.5 + sw * tx
            y = -sd * 0.5 + sd * ty
            sag = 0.048 * math.sin(math.pi * tx) * math.sin(math.pi * ty)
            sg[j, i] = [x, y, seat_z - sag]
    add_sheet_grid(cloth, sg, thickness=0.012)

    bg = np.zeros((7, 7, 3), dtype=np.float64)
    for j in range(7):
        tz = j / 6.0
        for i in range(7):
            tx = i / 6.0
            x = -sw * 0.5 + sw * tx
            y = -sd * 0.5 - 0.11 * tz - 0.042 * math.sin(math.pi * tx) * (0.4 + 0.6 * tz)
            z = seat_z + 0.02 + (back_z - seat_z - 0.04) * tz
            bg[j, i] = [x, y, z]
    add_sheet_grid(cloth, bg, thickness=0.012)

    for sx in (-1.0, 1.0):
        add_box(cloth, (0.095, sd + 0.08, 0.024), (sx * (sw * 0.5), -0.02, seat_z + 0.215), bevel=0.008)
    # Right armrest cupholder cylinder
    add_cylinder(cloth, (sw * 0.5 + 0.075, sd * 0.36, seat_z + 0.125), (sw * 0.5 + 0.075, sd * 0.36, seat_z + 0.22), 0.044, 0.048, n_seg=12)

    col = [{"center": [0.0, -0.03, 0.45], "size": [sw + 0.12, sd + 0.12, back_z]}]
    parts = [
        ("frame", frame, _solid_mat([0.20, 0.22, 0.24], rough=0.42, metal=0.76, spec=0.45)),
        ("cloth", cloth, _tex_mat(f"{fabric_tex}_albedo.png", f"{fabric_tex}_normal.png", f"{fabric_tex}_roughness.png", rough=0.88, spec=0.08)),
    ]
    return _finish_model(mesh_dir, name, parts, collision_boxes=col)


# ---------------------------------------------------------------------------
# 5. Ruggedized Laptop (screen facing -Y toward operator seated south!)
# ---------------------------------------------------------------------------

def build_laptop(mesh_dir: Path, name: str, screen_tex: str) -> Dict[str, object]:
    bw, bd, bh = 0.355, 0.245, 0.024
    body = SubMesh("chassis", smooth=True)
    # Base chassis
    add_box(body, (bw, bd, bh), (0.0, 0.0, bh * 0.5), bevel=0.005)
    # Lid hinged at back (+Y) edge, open ~106 degrees so LCD faces -Y (operator) & slightly +Z
    hinge_y = bd * 0.5 - 0.012
    lid_h = 0.235
    lid_t = 0.012
    tilt = math.radians(-18.0)  # tilted back slightly from vertical
    lm = rotation_matrix_xyz(tilt, 0.0, 0.0)
    lid_center = np.array([0.0, hinge_y, bh]) + (np.array([0.0, 0.0, lid_h * 0.5]) @ lm.T)
    add_box(body, (bw, lid_t, lid_h), lid_center, lm, bevel=0.004)
    # Hinge cylinder
    add_cylinder(body, (-bw * 0.38, hinge_y, bh), (bw * 0.38, hinge_y, bh), 0.009, 0.009, n_seg=8)

    # Keyboard deck quad sitting flush 1 mm above base top
    kb = SubMesh("keyboard", smooth=False)
    add_quad(
        kb,
        [[-bw * 0.46, -bd * 0.45, bh + 0.0012], [bw * 0.46, -bd * 0.45, bh + 0.0012],
         [bw * 0.46, bd * 0.40, bh + 0.0012], [-bw * 0.46, bd * 0.40, bh + 0.0012]],
        [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]],
    )

    # LCD screen quad on operator-facing (-Y) face of lid
    scr = SubMesh("screen", smooth=False)
    sw, sh = bw * 0.90, lid_h * 0.84
    corners_local = np.array([
        [-sw * 0.5, -lid_t * 0.5 - 0.0015, -sh * 0.5 + 0.005],
        [sw * 0.5, -lid_t * 0.5 - 0.0015, -sh * 0.5 + 0.005],
        [sw * 0.5, -lid_t * 0.5 - 0.0015, sh * 0.5 + 0.005],
        [-sw * 0.5, -lid_t * 0.5 - 0.0015, sh * 0.5 + 0.005],
    ])
    c_world = (corners_local @ lm.T) + lid_center
    add_quad(scr, c_world, [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]])

    col = [{"center": [0.0, 0.02, 0.12], "size": [bw, bd + 0.06, 0.25]}]
    parts = [
        ("chassis", body, _solid_mat([0.16, 0.17, 0.19], rough=0.48, metal=0.55, spec=0.35)),
        ("keyboard", kb, _tex_mat("laptop_keyboard.png", rough=0.62, spec=0.18)),
        ("screen", scr, _tex_mat(screen_tex, rough=0.28, spec=0.35, emissive_map=screen_tex, emissive=[0.26, 0.26, 0.26])),
    ]
    return _finish_model(mesh_dir, name, parts, collision_boxes=col)


# ---------------------------------------------------------------------------
# 6. Hooded Outdoor Field Monitor on Stand (facing -Y toward operator)
# ---------------------------------------------------------------------------

def build_field_monitor(mesh_dir: Path) -> Dict[str, object]:
    mw, mh, mt = 0.58, 0.355, 0.032
    center_z = 0.285
    body = SubMesh("chassis", smooth=False)
    # Heavy flat base plate + vertical arm
    add_box(body, (0.28, 0.22, 0.016), (0.0, 0.03, 0.008))
    add_box(body, (0.062, 0.036, 0.28), (0.0, 0.06, 0.15))
    # Monitor bezel shell
    add_box(body, (mw, mt, mh), (0.0, 0.0, center_z), bevel=0.006)
    # Sun-hood flaps (top + left + right protruding toward -Y)
    hood_d = 0.14
    add_box(body, (mw + 0.012, hood_d, 0.008), (0.0, -hood_d * 0.5 - mt * 0.5 + 0.01, center_z + mh * 0.5 + 0.004))
    for sx in (-1.0, 1.0):
        add_box(body, (0.008, hood_d * 0.85, mh), (sx * (mw * 0.5 + 0.004), -hood_d * 0.42 - mt * 0.5 + 0.01, center_z))

    scr = SubMesh("screen", smooth=False)
    sw, sh = mw * 0.92, mh * 0.88
    add_quad(
        scr,
        [[-sw * 0.5, -mt * 0.5 - 0.0018, center_z - sh * 0.5],
         [sw * 0.5, -mt * 0.5 - 0.0018, center_z - sh * 0.5],
         [sw * 0.5, -mt * 0.5 - 0.0018, center_z + sh * 0.5],
         [-sw * 0.5, -mt * 0.5 - 0.0018, center_z + sh * 0.5]],
        [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]],
    )
    parts = [
        ("chassis", body, _solid_mat([0.14, 0.15, 0.16], rough=0.52, metal=0.42, spec=0.28)),
        ("screen", scr, _tex_mat("screen_gcs_map.png", rough=0.30, spec=0.32, emissive_map="screen_gcs_map.png", emissive=[0.28, 0.28, 0.28])),
    ]
    return _finish_model(mesh_dir, "field_monitor", parts)


# ---------------------------------------------------------------------------
# 7. Rugged Pelican-Style Hard Cases (Large, Medium, Open with Foam + Spares)
# ---------------------------------------------------------------------------

def build_pelican_case(mesh_dir: Path, name: str, size: Tuple[float, float, float], rgb: Sequence[float], wheels: bool = False, opened: bool = False) -> Dict[str, object]:
    lx, ly, lz = size
    shell = SubMesh("shell", smooth=False)
    hw = SubMesh("hardware", smooth=False)

    base_h = lz * 0.72
    lid_h = lz * 0.28
    add_box(shell, (lx, ly, base_h), (0.0, 0.0, base_h * 0.5), bevel=0.016)
    # Side reinforcement ribs
    for ri in np.linspace(-lx * 0.36, lx * 0.36, 5):
        add_box(shell, (0.022, ly + 0.014, base_h * 0.80), (float(ri), 0.0, base_h * 0.48))
    # Carry handles on front & sides
    add_box(hw, (lx * 0.28, 0.036, 0.026), (0.0, -ly * 0.5 - 0.018, base_h * 0.62))
    for sx in (-1.0, 1.0):
        add_box(hw, (0.034, ly * 0.34, 0.026), (sx * (lx * 0.5 + 0.016), 0.0, base_h * 0.60))
    # Twin front draw latches & pressure valve
    for sx in (-1.0, 1.0):
        add_box(hw, (0.052, 0.024, 0.085), (sx * lx * 0.27, -ly * 0.5 - 0.010, base_h - 0.025))
    add_cylinder(hw, (0.0, -ly * 0.5 - 0.002, base_h * 0.42), (0.0, -ly * 0.5 - 0.014, base_h * 0.42), 0.016, 0.016, n_seg=10)

    if wheels:
        for sx in (-1.0, 1.0):
            add_cylinder(hw, (sx * (lx * 0.5 - 0.06), ly * 0.5 - 0.03, 0.042), (sx * (lx * 0.5 - 0.01), ly * 0.5 - 0.03, 0.042), 0.042, 0.042, n_seg=12)
        # Retracted tow handle bar on west end
        add_box(hw, (0.026, ly * 0.36, 0.024), (-lx * 0.5 - 0.018, 0.0, base_h * 0.85))

    parts = [
        ("shell", shell, _solid_mat(rgb, rough=0.50, metal=0.05, spec=0.28)),
        ("hardware", hw, _solid_mat([0.11, 0.12, 0.13], rough=0.45, metal=0.42, spec=0.35)),
    ]

    if opened:
        # Open lid hinged at +Y edge rotated ~104° back
        ang = math.radians(-104.0)
        lm = rotation_matrix_xyz(ang, 0.0, 0.0)
        hinge = np.array([0.0, ly * 0.5, base_h])
        lid_c = hinge + (np.array([0.0, -ly * 0.5, lid_h * 0.5]) @ lm.T)
        add_box(shell, (lx, ly, lid_h), lid_c, lm, bevel=0.014)

        foam = SubMesh("foam", smooth=False)
        add_box(foam, (lx - 0.045, ly - 0.045, 0.028), (0.0, 0.0, base_h - 0.012))
        # Foam slab inside open lid
        fl_c = hinge + (np.array([0.0, -ly * 0.5, lid_h * 0.18]) @ lm.T)
        add_box(foam, (lx - 0.055, ly - 0.055, 0.022), fl_c, lm)
        parts.append(("foam", foam, _tex_mat("pelican_foam_albedo.png", "pelican_foam_normal.png", rough=0.96, spec=0.03)))

        # Spare carbon props + battery pack resting inside the foam tray!
        spares = SubMesh("spares", smooth=True)
        for py in (-0.08, -0.04, 0.00):
            add_box(spares, (lx * 0.52, 0.028, 0.006), (-lx * 0.14, py, base_h + 0.008), rotation_matrix_xyz(0.0, 0.0, 0.12))
        # Yellow/amber battery pack block
        bat = SubMesh("battery", smooth=False)
        add_box(bat, (0.14, 0.085, 0.048), (lx * 0.24, 0.05, base_h + 0.018))
        parts.append(("spares", spares, _solid_mat([0.12, 0.13, 0.14], rough=0.34, metal=0.25, spec=0.45)))
        parts.append(("battery", bat, _solid_mat([0.82, 0.56, 0.14], rough=0.48, metal=0.10, spec=0.25)))
    else:
        add_box(shell, (lx + 0.004, ly + 0.004, lid_h), (0.0, 0.0, base_h + lid_h * 0.5), bevel=0.014)
        # Subtle top ribs on lid
        for ri in np.linspace(-lx * 0.34, lx * 0.34, 4):
            add_box(shell, (0.026, ly * 0.80, 0.010), (float(ri), 0.0, lz + 0.003))

    return _finish_model(mesh_dir, name, parts)


# ---------------------------------------------------------------------------
# 8. Telemetry & LoRa Antenna Mast Tripod (aimed +Y north, height ~3.45 m)
# ---------------------------------------------------------------------------

def build_antenna_mast_tripod(mesh_dir: Path) -> Dict[str, object]:
    metal = SubMesh("metal", smooth=True)
    radome = SubMesh("radome", smooth=True)
    cable = SubMesh("cable", smooth=True)
    bag = SubMesh("sandbag", smooth=True)

    hub_z = 1.05
    spread = 0.78
    for i in range(3):
        ang = math.radians(30.0 + i * 120.0)
        fx, fy = spread * math.cos(ang), spread * math.sin(ang)
        add_cylinder(metal, (fx, fy, 0.015), (0.0, 0.0, hub_z), 0.020, 0.022, n_seg=10)
        # Foot pad
        add_cylinder(metal, (fx, fy, 0.0), (fx, fy, 0.025), 0.042, 0.036, n_seg=10)
        # Mid spreader brace
        add_cylinder(metal, (fx * 0.55, fy * 0.55, hub_z * 0.45), (0.0, 0.0, hub_z * 0.48), 0.010, 0.010, n_seg=8)

    # Center sandbag draped over spreader for wind stability
    add_ellipsoid(bag, (0.19, 0.16, 0.11), center=(0.0, 0.0, hub_z * 0.48 + 0.04), n_lat=7, n_lon=10)

    # Telescoping mast sections up to 3.05 m + LoRa omni tip at ~3.55 m
    add_cylinder(metal, (0.0, 0.0, 0.35), (0.0, 0.0, 1.85), 0.028, 0.028, n_seg=12)
    add_cylinder(metal, (0.0, 0.0, 1.85), (0.0, 0.0, 2.75), 0.022, 0.022, n_seg=12)
    add_cylinder(metal, (0.0, 0.0, 2.75), (0.0, 0.0, 3.05), 0.017, 0.017, n_seg=10)
    # Crossbar arm at 2.82 m
    add_cylinder(metal, (-0.52, 0.0, 2.82), (0.52, 0.0, 2.82), 0.016, 0.016, n_seg=10)
    add_box(metal, (0.08, 0.08, 0.07), (0.0, 0.0, 2.82))

    # 1) LoRa 868 MHz vertical fiberglass omni whip at top center
    add_cylinder(metal, (0.0, 0.0, 3.05), (0.0, 0.0, 3.16), 0.024, 0.022, n_seg=10)
    add_cylinder(radome, (0.0, 0.0, 3.16), (0.0, 0.0, 3.68), 0.018, 0.012, n_seg=12)

    # 2) 5.8 GHz flat directional patch panel on WEST arm facing +Y (north)
    pm = rotation_matrix_xyz(math.radians(12.0), 0.0, 0.0)
    add_box(radome, (0.28, 0.042, 0.28), (-0.42, 0.05, 2.86), pm, bevel=0.008)
    add_box(metal, (0.06, 0.06, 0.08), (-0.42, -0.01, 2.84))

    # 3) 2.4 GHz directional Yagi boom + 5 graduated elements on EAST arm pointing +Y (north)
    add_cylinder(metal, (0.44, -0.22, 2.86), (0.44, 0.56, 2.94), 0.011, 0.010, n_seg=8)
    for k, (ey, elen) in enumerate([(-0.14, 0.22), (0.02, 0.19), (0.18, 0.165), (0.34, 0.15), (0.50, 0.135)]):
        ez = 2.86 + (ey + 0.22) * (0.08 / 0.78)
        add_cylinder(metal, (0.44 - elen, ey, ez), (0.44 + elen, ey, ez), 0.0045, 0.0045, n_seg=6)

    # Helical coax feedline spiraling neatly down mast to coiled ground tail
    t_vals = np.linspace(0.0, 1.0, 40)
    pts = [[0.036 * math.cos(t * 14.0), 0.036 * math.sin(t * 14.0), 2.80 - t * 2.55] for t in t_vals]
    pts.extend([[0.12, -0.20, 0.12], [0.22, -0.36, 0.018], [0.35, -0.42, 0.018]])
    add_tube(cable, pts, 0.008, n_seg=6)

    col = [{"center": [0.0, 0.0, 1.55], "size": [0.95, 0.95, 3.10]}]
    parts = [
        ("metal", metal, _solid_mat([0.24, 0.26, 0.28], rough=0.38, metal=0.80, spec=0.50)),
        ("radome", radome, _solid_mat([0.88, 0.87, 0.84], rough=0.44, metal=0.0, spec=0.32)),
        ("cable", cable, _solid_mat([0.08, 0.08, 0.09], rough=0.68, metal=0.05, spec=0.18)),
        ("sandbag", bag, _tex_mat("sandbag_albedo.png", "sandbag_normal.png", "sandbag_roughness.png", rough=0.94, spec=0.05)),
    ]
    return _finish_model(mesh_dir, "antenna_mast_tripod", parts, collision_boxes=col)


# ---------------------------------------------------------------------------
# 9. Weather / Anemometer / Windsock Mast (height ~3.30 m)
# ---------------------------------------------------------------------------

def build_weather_mast(mesh_dir: Path) -> Dict[str, object]:
    metal = SubMesh("metal", smooth=True)
    sock = SubMesh("windsock", smooth=True)
    bag = SubMesh("sandbag", smooth=True)

    hub_z = 0.98
    spread = 0.72
    for i in range(3):
        ang = math.radians(i * 120.0)
        fx, fy = spread * math.cos(ang), spread * math.sin(ang)
        add_cylinder(metal, (fx, fy, 0.015), (0.0, 0.0, hub_z), 0.018, 0.020, n_seg=10)
        add_cylinder(metal, (fx, fy, 0.0), (fx, fy, 0.022), 0.038, 0.034, n_seg=10)
        add_cylinder(metal, (fx * 0.55, fy * 0.55, hub_z * 0.45), (0.0, 0.0, hub_z * 0.48), 0.009, 0.009, n_seg=8)
    add_ellipsoid(bag, (0.17, 0.15, 0.10), center=(0.0, 0.0, hub_z * 0.48 + 0.04), n_lat=7, n_lon=10)

    add_cylinder(metal, (0.0, 0.0, 0.30), (0.0, 0.0, 3.22), 0.022, 0.016, n_seg=12)
    # 3-cup anemometer at top
    for i in range(3):
        a = math.radians(i * 120.0)
        ex, ey = 0.14 * math.cos(a), 0.14 * math.sin(a)
        add_cylinder(metal, (0.0, 0.0, 3.22), (ex, ey, 3.22), 0.005, 0.005, n_seg=6)
        add_ellipsoid(metal, (0.026, 0.026, 0.026), center=(ex, ey, 3.22), n_lat=6, n_lon=8)

    # Side arm + tapered sagging orange/white windsock blowing gently ESE
    arm_y_z = 2.66
    add_cylinder(metal, (0.0, 0.0, arm_y_z), (0.28, -0.06, arm_y_z), 0.009, 0.009, n_seg=8)
    # Tapered cloth cone along gently drooping curve
    rings = []
    v_coords = []
    dir_x, dir_y = 0.94, -0.34
    perp_x, perp_y = -dir_y, dir_x
    for k in range(10):
        t = k / 9.0
        dist = 0.28 + t * 0.92
        cx = dist * dir_x
        cy = dist * dir_y
        cz = arm_y_z - 0.16 * (t ** 1.65)
        r = 0.145 * (1.0 - 0.56 * t)
        ang = np.linspace(0.0, 2.0 * math.pi, 16, endpoint=False)
        ring = np.column_stack([
            cx + r * 0.35 * np.cos(ang) * perp_x,
            cy + r * np.cos(ang) * perp_y,
            cz + r * np.sin(ang),
        ])
        rings.append(ring)
        v_coords.append(t)
    add_loft(sock, rings, v_coords=v_coords, cap_start=False, cap_end=False)

    col = [{"center": [0.0, 0.0, 1.60], "size": [0.85, 0.85, 3.20]}]
    parts = [
        ("metal", metal, _solid_mat([0.32, 0.34, 0.36], rough=0.40, metal=0.78, spec=0.48)),
        ("windsock", sock, _tex_mat("windsock_albedo.png", rough=0.86, spec=0.08, double_sided=True)),
        ("sandbag", bag, _tex_mat("sandbag_albedo.png", "sandbag_normal.png", "sandbag_roughness.png", rough=0.94, spec=0.05)),
    ]
    return _finish_model(mesh_dir, "weather_mast", parts, collision_boxes=col)


# ---------------------------------------------------------------------------
# 10. Ground Radio Transceiver, RC Transmitter, Generator, Jerrycan
# ---------------------------------------------------------------------------

def build_radio_station(mesh_dir: Path) -> Dict[str, object]:
    body = SubMesh("body", smooth=False)
    acc = SubMesh("accents", smooth=True)
    add_box(body, (0.26, 0.18, 0.105), (0.0, 0.0, 0.0525), bevel=0.006)
    # Dual knurled rotary dials & switches on operator (-Y) front
    for dx in (-0.075, 0.065):
        add_cylinder(acc, (dx, -0.09, 0.055), (dx, -0.112, 0.055), 0.018, 0.016, n_seg=12)
    # Dual tilted black SMA rubber-duck antennas on rear (+Y)
    for sx in (-0.08, 0.08):
        add_cylinder(acc, (sx, 0.07, 0.105), (sx + sx * 0.18, 0.09, 0.285), 0.008, 0.0055, n_seg=8)
    lcd = SubMesh("lcd", smooth=False)
    add_quad(lcd, [[-0.045, -0.0915, 0.038], [0.032, -0.0915, 0.038], [0.032, -0.0915, 0.072], [-0.045, -0.0915, 0.072]])
    parts = [
        ("body", body, _solid_mat([0.18, 0.20, 0.22], rough=0.46, metal=0.58, spec=0.38)),
        ("accents", acc, _solid_mat([0.09, 0.09, 0.10], rough=0.60, metal=0.20, spec=0.22)),
        ("lcd", lcd, _solid_mat([0.22, 0.62, 0.36], rough=0.30, spec=0.25, emissive=[0.12, 0.35, 0.18])),
    ]
    return _finish_model(mesh_dir, "radio_station", parts)


def build_rc_transmitter(mesh_dir: Path) -> Dict[str, object]:
    body = SubMesh("body", smooth=True)
    metal = SubMesh("metal", smooth=True)
    # Angled ergonomic body on desk stand
    tilt = math.radians(26.0)
    bm = rotation_matrix_xyz(tilt, 0.0, 0.0)
    add_box(body, (0.21, 0.18, 0.056), (0.0, 0.0, 0.068), bm, bevel=0.012)
    # Twin gimbal rings & silver sticks
    for sx in (-0.058, 0.058):
        p0 = (np.array([sx, -0.005, 0.028]) @ bm.T) + np.array([0.0, 0.0, 0.068])
        p1 = (np.array([sx, -0.005, 0.068]) @ bm.T) + np.array([0.0, 0.0, 0.068])
        add_cylinder(metal, p0, p1, 0.0045, 0.0035, n_seg=8)
    # Small desk stand
    add_box(metal, (0.14, 0.11, 0.008), (0.0, 0.01, 0.004))
    add_cylinder(metal, (-0.06, 0.04, 0.008), (-0.06, 0.03, 0.065), 0.006, 0.006, n_seg=6)
    add_cylinder(metal, (0.06, 0.04, 0.008), (0.06, 0.03, 0.065), 0.006, 0.006, n_seg=6)
    # Folding antenna bar on rear (+Y)
    add_box(body, (0.095, 0.018, 0.014), (0.0, 0.105, 0.115))
    parts = [
        ("body", body, _solid_mat([0.14, 0.15, 0.16], rough=0.52, metal=0.10, spec=0.22)),
        ("metal", metal, _solid_mat([0.66, 0.68, 0.70], rough=0.30, metal=0.86, spec=0.62)),
    ]
    return _finish_model(mesh_dir, "rc_transmitter", parts)


def build_field_generator(mesh_dir: Path) -> Dict[str, object]:
    shell = SubMesh("shell", smooth=True)
    cage = SubMesh("cage", smooth=True)
    panel = SubMesh("panel", smooth=False)
    mat_pad = SubMesh("drip_mat", smooth=False)

    # Rubber oil-drip ground mat
    add_box(mat_pad, (0.78, 0.62, 0.008), (0.0, 0.0, 0.004))
    # Inverter body
    add_box(shell, (0.56, 0.36, 0.44), (0.0, 0.0, 0.255), bevel=0.024)
    # Roll cage bars / top carry handle
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            add_cylinder(cage, (sx * 0.295, sy * 0.195, 0.01), (sx * 0.295, sy * 0.195, 0.50), 0.014, 0.014, n_seg=8)
        add_cylinder(cage, (sx * 0.295, -0.195, 0.50), (sx * 0.295, 0.195, 0.50), 0.014, 0.014, n_seg=8)
    for sy in (-1.0, 1.0):
        add_cylinder(cage, (-0.295, sy * 0.195, 0.50), (0.295, sy * 0.195, 0.50), 0.014, 0.014, n_seg=8)
    # Control panel facing +X (east toward camp!)
    add_quad(
        panel,
        [[0.281, -0.135, 0.12], [0.281, 0.135, 0.12], [0.281, 0.135, 0.39], [0.281, -0.135, 0.39]],
        [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]],
    )
    # Fuel cap on top
    add_cylinder(cage, (-0.12, 0.0, 0.475), (-0.12, 0.0, 0.508), 0.036, 0.034, n_seg=12)

    parts = [
        ("drip_mat", mat_pad, _solid_mat([0.11, 0.11, 0.12], rough=0.88, metal=0.0, spec=0.08)),
        ("shell", shell, _solid_mat([0.82, 0.62, 0.12], rough=0.46, metal=0.12, spec=0.30)),
        ("cage", cage, _solid_mat([0.14, 0.15, 0.16], rough=0.42, metal=0.72, spec=0.42)),
        ("panel", panel, _tex_mat("generator_panel.png", rough=0.52, spec=0.22)),
    ]
    return _finish_model(mesh_dir, "field_generator", parts)


def build_fuel_jerrycan(mesh_dir: Path) -> Dict[str, object]:
    can = SubMesh("can", smooth=False)
    cap = SubMesh("cap", smooth=True)
    add_box(can, (0.34, 0.17, 0.42), (0.0, 0.0, 0.21), bevel=0.016)
    add_box(can, (0.22, 0.038, 0.05), (0.0, 0.0, 0.445))
    add_cylinder(cap, (0.11, 0.0, 0.42), (0.13, 0.0, 0.47), 0.026, 0.024, n_seg=10)
    parts = [
        ("can", can, _solid_mat([0.66, 0.11, 0.10], rough=0.44, metal=0.35, spec=0.36)),
        ("cap", cap, _solid_mat([0.14, 0.14, 0.15], rough=0.55, metal=0.20, spec=0.25)),
    ]
    return _finish_model(mesh_dir, "fuel_jerrycan", parts)


# ---------------------------------------------------------------------------
# 11. Cable Protector Ramps, Cable Coils, Safety Cones, Fire Extinguisher
# ---------------------------------------------------------------------------

def build_cable_ramp(mesh_dir: Path) -> Dict[str, object]:
    base = SubMesh("rubber", smooth=False)
    lid = SubMesh("yellow_lid", smooth=False)
    # 1.0m long x 0.30m wide x 0.048m tall trapezoidal rubber ramp
    w_bot, w_top, h = 0.30, 0.18, 0.046
    l_half = 0.50
    rings = [
        np.array([[-l_half, -w_bot * 0.5, 0.0], [l_half, -w_bot * 0.5, 0.0], [l_half, w_bot * 0.5, 0.0], [-l_half, w_bot * 0.5, 0.0]]),
        np.array([[-l_half, -w_top * 0.5, h], [l_half, -w_top * 0.5, h], [l_half, w_top * 0.5, h], [-l_half, w_top * 0.5, h]]),
    ]
    add_loft(base, rings, cap_start=True, cap_end=True)
    # Hinged yellow diamond-plate cover slightly proud on top
    add_box(lid, (0.98, 0.155, 0.012), (0.0, 0.0, h + 0.004), uv_scale=1.6)
    col = [{"center": [0.0, 0.0, 0.028], "size": [1.00, 0.30, 0.056]}]
    parts = [
        ("rubber", base, _solid_mat([0.10, 0.10, 0.11], rough=0.88, metal=0.0, spec=0.08)),
        ("yellow_lid", lid, _tex_mat("cable_ramp_yellow_albedo.png", "cable_ramp_yellow_normal.png", rough=0.58, spec=0.22)),
    ]
    return _finish_model(mesh_dir, "cable_ramp", parts, collision_boxes=col)


def build_cable_coil(mesh_dir: Path, name: str, rgb: Sequence[float], radius: float = 0.18) -> Dict[str, object]:
    coil = SubMesh("coil", smooth=True)
    t_vals = np.linspace(0.0, 2.0 * math.pi * 4.5, 96)
    pts = []
    for t in t_vals:
        r = radius * (0.86 + 0.16 * (t / (2.0 * math.pi * 4.5)))
        z = 0.011 + 0.019 * (t / (2.0 * math.pi * 4.5))
        pts.append([r * math.cos(t), r * math.sin(t), z])
    add_tube(coil, pts, 0.010, n_seg=7)
    parts = [("coil", coil, _solid_mat(rgb, rough=0.56, metal=0.0, spec=0.22))]
    return _finish_model(mesh_dir, name, parts)


def build_safety_cone(mesh_dir: Path) -> Dict[str, object]:
    base = SubMesh("base", smooth=False)
    body = SubMesh("cone", smooth=True)
    add_box(base, (0.36, 0.36, 0.036), (0.0, 0.0, 0.018), bevel=0.008)
    # Tapered cone mapped v=0 bottom -> v=1 top for orange/white reflective bands!
    rings = []
    v_coords = []
    for k, (z, r) in enumerate([(0.034, 0.145), (0.34, 0.088), (0.56, 0.052), (0.71, 0.030)]):
        rings.append(make_ellipse_ring((0.0, 0.0, z), r, r, n_seg=20))
        v_coords.append(k / 3.0)
    add_loft(body, rings, v_coords=v_coords, cap_start=True, cap_end=True)
    col = [{"center": [0.0, 0.0, 0.35], "size": [0.34, 0.34, 0.71]}]
    parts = [
        ("base", base, _solid_mat([0.10, 0.10, 0.11], rough=0.86, metal=0.0, spec=0.08)),
        ("cone", body, _tex_mat("safety_cone_albedo.png", rough=0.46, spec=0.34)),
    ]
    return _finish_model(mesh_dir, "safety_cone", parts, collision_boxes=col)


def build_fire_extinguisher(mesh_dir: Path) -> Dict[str, object]:
    cyl = SubMesh("cylinder", smooth=True)
    label = SubMesh("label", smooth=True)
    metal = SubMesh("valve", smooth=True)
    hose = SubMesh("hose", smooth=True)

    # Domed cylinder + steel floor ring
    add_cylinder(metal, (0.0, 0.0, 0.0), (0.0, 0.0, 0.024), 0.088, 0.088, n_seg=18)
    add_cylinder(cyl, (0.0, 0.0, 0.024), (0.0, 0.0, 0.44), 0.084, 0.084, n_seg=20)
    add_ellipsoid(cyl, (0.084, 0.084, 0.068), center=(0.0, 0.0, 0.44), n_lat=8, n_lon=20, phi_range=(0.0, math.pi * 0.5))
    # Wrap-around instruction label cylinder
    add_cylinder(label, (0.0, 0.0, 0.16), (0.0, 0.0, 0.34), 0.0852, 0.0852, n_seg=24, cap_start=False, cap_end=False)
    # Brass neck + lever + curved hose
    add_cylinder(metal, (0.0, 0.0, 0.50), (0.0, 0.0, 0.555), 0.024, 0.022, n_seg=10)
    add_box(metal, (0.11, 0.022, 0.014), (0.04, 0.0, 0.562), rotation_matrix_xyz(0.0, -0.22, 0.0))
    add_box(metal, (0.095, 0.020, 0.014), (0.036, 0.0, 0.538))
    add_tube(hose, [(-0.02, 0.0, 0.53), (-0.095, 0.0, 0.50), (-0.112, 0.0, 0.36), (-0.105, 0.0, 0.22), (-0.118, 0.0, 0.12)], 0.012, n_seg=8)
    parts = [
        ("cylinder", cyl, _solid_mat([0.70, 0.09, 0.08], rough=0.34, metal=0.22, spec=0.48)),
        ("label", label, _tex_mat("extinguisher_label.png", rough=0.45, spec=0.22)),
        ("valve", metal, _solid_mat([0.72, 0.58, 0.24], rough=0.32, metal=0.84, spec=0.60)),
        ("hose", hose, _solid_mat([0.10, 0.10, 0.11], rough=0.78, metal=0.0, spec=0.14)),
    ]
    return _finish_model(mesh_dir, "fire_extinguisher", parts)


# ---------------------------------------------------------------------------
# 12. Hydration Cooler, Water Jug, First-Aid Kit, A-Frame Sign
# ---------------------------------------------------------------------------

def build_water_cooler(mesh_dir: Path) -> Dict[str, object]:
    body = SubMesh("body", smooth=False)
    lid = SubMesh("lid", smooth=False)
    add_box(body, (0.64, 0.38, 0.34), (0.0, 0.0, 0.17), bevel=0.018)
    add_box(lid, (0.65, 0.39, 0.085), (0.0, 0.0, 0.382), bevel=0.016)
    for sx in (-1.0, 1.0):
        add_box(lid, (0.032, 0.18, 0.030), (sx * 0.33, 0.0, 0.28))
    parts = [
        ("body", body, _solid_mat([0.16, 0.38, 0.68], rough=0.44, metal=0.0, spec=0.32)),
        ("lid", lid, _solid_mat([0.86, 0.86, 0.84], rough=0.42, metal=0.0, spec=0.34)),
    ]
    return _finish_model(mesh_dir, "water_cooler", parts)


def build_water_jug(mesh_dir: Path) -> Dict[str, object]:
    jug = SubMesh("jug", smooth=True)
    cap = SubMesh("cap", smooth=True)
    rings = [
        make_ellipse_ring((0.0, 0.0, 0.0), 0.132, 0.132, 18),
        make_ellipse_ring((0.0, 0.0, 0.34), 0.132, 0.132, 18),
        make_ellipse_ring((0.0, 0.0, 0.42), 0.082, 0.082, 18),
        make_ellipse_ring((0.0, 0.0, 0.48), 0.036, 0.036, 18),
    ]
    add_loft(jug, rings, cap_start=True, cap_end=False)
    add_cylinder(cap, (0.0, 0.0, 0.47), (0.0, 0.0, 0.505), 0.040, 0.038, n_seg=14)
    parts = [
        ("jug", jug, _solid_mat([0.46, 0.68, 0.84], rough=0.22, metal=0.0, spec=0.58)),
        ("cap", cap, _solid_mat([0.16, 0.42, 0.72], rough=0.48, metal=0.0, spec=0.26)),
    ]
    return _finish_model(mesh_dir, "water_jug", parts)


def build_first_aid_kit(mesh_dir: Path) -> Dict[str, object]:
    case = SubMesh("case", smooth=False)
    top_q = SubMesh("top_label", smooth=False)
    red = SubMesh("latches", smooth=False)
    add_box(case, (0.34, 0.24, 0.12), (0.0, 0.0, 0.06), bevel=0.012)
    add_quad(top_q, [[-0.145, -0.098, 0.1215], [0.145, -0.098, 0.1215], [0.145, 0.098, 0.1215], [-0.145, 0.098, 0.1215]])
    for sx in (-0.09, 0.09):
        add_box(red, (0.042, 0.022, 0.036), (sx, -0.126, 0.088))
    add_box(red, (0.11, 0.024, 0.028), (0.0, -0.132, 0.055))
    parts = [
        ("case", case, _solid_mat([0.88, 0.87, 0.84], rough=0.42, metal=0.0, spec=0.32)),
        ("top_label", top_q, _tex_mat("first_aid_albedo.png", rough=0.44, spec=0.28)),
        ("latches", red, _solid_mat([0.74, 0.14, 0.14], rough=0.45, metal=0.0, spec=0.30)),
    ]
    return _finish_model(mesh_dir, "first_aid_kit", parts)


def build_aframe_sign(mesh_dir: Path) -> Dict[str, object]:
    frame = SubMesh("frame", smooth=False)
    face = SubMesh("face", smooth=False)
    w, h, t = 0.56, 0.88, 0.032
    tilt = math.radians(13.0)
    # Front panel tilted back toward +Y, back panel tilted toward -Y
    for side in (-1.0, 1.0):
        lm = rotation_matrix_xyz(side * tilt, 0.0, 0.0)
        c = np.array([0.0, side * 0.20, h * 0.48])
        add_box(frame, (w, t, h), c, lm, bevel=0.008)
        # Graphic quad on outward face
        y_off = side * (t * 0.5 + 0.002)
        gw, gh = w * 0.90, h * 0.84
        if side < 0:
            qc = np.array([[-gw * 0.5, y_off, -gh * 0.5], [gw * 0.5, y_off, -gh * 0.5],
                           [gw * 0.5, y_off, gh * 0.5], [-gw * 0.5, y_off, gh * 0.5]])
        else:
            qc = np.array([[gw * 0.5, y_off, -gh * 0.5], [-gw * 0.5, y_off, -gh * 0.5],
                           [-gw * 0.5, y_off, gh * 0.5], [gw * 0.5, y_off, gh * 0.5]])
        add_quad(face, (qc @ lm.T) + c, [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]])
    # Top hinge cap
    add_box(frame, (w * 0.96, 0.14, 0.038), (0.0, 0.0, h * 0.96))
    parts = [
        ("frame", frame, _solid_mat([0.84, 0.66, 0.14], rough=0.48, metal=0.0, spec=0.28)),
        ("face", face, _tex_mat("sign_flightline.png", rough=0.52, spec=0.20)),
    ]
    return _finish_model(mesh_dir, "aframe_sign", parts)


# ---------------------------------------------------------------------------
# 13. Tabletop Jury & Battery Bay Accessories
# ---------------------------------------------------------------------------

def build_clipboard(mesh_dir: Path) -> Dict[str, object]:
    board = SubMesh("board", smooth=False)
    paper = SubMesh("paper", smooth=False)
    clip = SubMesh("clip", smooth=False)
    add_box(board, (0.23, 0.32, 0.008), (0.0, 0.0, 0.004))
    add_quad(paper, [[-0.105, -0.145, 0.0095], [0.105, -0.145, 0.0095], [0.105, 0.140, 0.0095], [-0.105, 0.140, 0.0095]])
    add_box(clip, (0.10, 0.032, 0.018), (0.0, 0.142, 0.014))
    parts = [
        ("board", board, _tex_mat("wood_albedo.png", rough=0.72, spec=0.14)),
        ("paper", paper, _tex_mat("clipboard_score.png", rough=0.88, spec=0.06)),
        ("clip", clip, _solid_mat([0.62, 0.64, 0.66], rough=0.28, metal=0.88, spec=0.65)),
    ]
    return _finish_model(mesh_dir, "clipboard", parts)


def build_timer_box(mesh_dir: Path) -> Dict[str, object]:
    body = SubMesh("body", smooth=False)
    face = SubMesh("face", smooth=False)
    tilt = math.radians(-18.0)
    lm = rotation_matrix_xyz(tilt, 0.0, 0.0)
    c = np.array([0.0, 0.0, 0.105])
    add_box(body, (0.42, 0.075, 0.175), c, lm, bevel=0.008)
    add_box(body, (0.42, 0.15, 0.016), (0.0, 0.02, 0.008))
    fc = np.array([[-0.19, -0.039, -0.072], [0.19, -0.039, -0.072], [0.19, -0.039, 0.072], [-0.19, -0.039, 0.072]])
    add_quad(face, (fc @ lm.T) + c, [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]])
    parts = [
        ("body", body, _solid_mat([0.14, 0.15, 0.16], rough=0.48, metal=0.40, spec=0.32)),
        ("face", face, _tex_mat("timer_face.png", rough=0.28, spec=0.30, emissive_map="timer_face.png", emissive=[0.30, 0.30, 0.30])),
    ]
    return _finish_model(mesh_dir, "timer_box", parts)


def build_walkie_talkie(mesh_dir: Path) -> Dict[str, object]:
    body = SubMesh("body", smooth=False)
    add_box(body, (0.068, 0.064, 0.038), (0.0, 0.0, 0.019))  # dock base
    add_box(body, (0.056, 0.034, 0.132), (0.0, 0.0, 0.082), bevel=0.006)
    add_cylinder(body, (0.016, 0.0, 0.148), (0.016, 0.0, 0.258), 0.0055, 0.004, n_seg=8)
    parts = [("body", body, _solid_mat([0.14, 0.15, 0.16], rough=0.52, metal=0.12, spec=0.25))]
    return _finish_model(mesh_dir, "walkie_talkie", parts)


def build_megaphone(mesh_dir: Path) -> Dict[str, object]:
    horn = SubMesh("horn", smooth=True)
    grip = SubMesh("grip", smooth=False)
    rings = [
        make_ellipse_ring((-0.11, 0.0, 0.105), 0.042, 0.042, 18, rotation_matrix_xyz(0.0, math.pi * 0.5, 0.0)),
        make_ellipse_ring((0.02, 0.0, 0.105), 0.068, 0.068, 18, rotation_matrix_xyz(0.0, math.pi * 0.5, 0.0)),
        make_ellipse_ring((0.15, 0.0, 0.105), 0.105, 0.105, 18, rotation_matrix_xyz(0.0, math.pi * 0.5, 0.0)),
    ]
    add_loft(horn, rings, cap_start=True, cap_end=False)
    add_box(grip, (0.036, 0.032, 0.105), (-0.06, 0.0, 0.052), rotation_matrix_xyz(0.0, -0.22, 0.0))
    parts = [
        ("horn", horn, _solid_mat([0.86, 0.85, 0.82], rough=0.38, metal=0.0, spec=0.36)),
        ("grip", grip, _solid_mat([0.74, 0.16, 0.14], rough=0.45, metal=0.0, spec=0.30)),
    ]
    return _finish_model(mesh_dir, "megaphone", parts)


def build_tool_box(mesh_dir: Path) -> Dict[str, object]:
    box = SubMesh("box", smooth=False)
    hw = SubMesh("hardware", smooth=False)
    add_box(box, (0.46, 0.22, 0.21), (0.0, 0.0, 0.105), bevel=0.010)
    add_box(hw, (0.20, 0.030, 0.028), (0.0, 0.0, 0.225))
    for sx in (-0.12, 0.12):
        add_box(hw, (0.034, 0.018, 0.044), (sx, -0.115, 0.15))
    parts = [
        ("box", box, _solid_mat([0.68, 0.14, 0.12], rough=0.40, metal=0.45, spec=0.38)),
        ("hardware", hw, _solid_mat([0.16, 0.17, 0.18], rough=0.38, metal=0.72, spec=0.48)),
    ]
    return _finish_model(mesh_dir, "tool_box", parts)


def build_lipo_ammo_can(mesh_dir: Path) -> Dict[str, object]:
    can = SubMesh("can", smooth=False)
    add_box(can, (0.30, 0.155, 0.19), (0.0, 0.0, 0.095), bevel=0.008)
    add_box(can, (0.312, 0.168, 0.028), (0.0, 0.0, 0.182), bevel=0.004)
    add_box(can, (0.048, 0.024, 0.068), (-0.162, 0.0, 0.145))
    parts = [("can", can, _solid_mat([0.28, 0.32, 0.23], rough=0.58, metal=0.42, spec=0.28))]
    return _finish_model(mesh_dir, "lipo_ammo_can", parts)


def generate_all_props(mesh_dir: Path) -> Dict[str, object]:
    props: Dict[str, object] = {}
    props["canopy_gcs"] = build_canopy(mesh_dir, "canopy_gcs", 6.0, 3.0, "canopy_gcs")
    props["canopy_jury"] = build_canopy(mesh_dir, "canopy_jury", 6.0, 3.0, "canopy_jury")
    props["canopy_equip"] = build_canopy(mesh_dir, "canopy_equip", 3.0, 3.0, "canopy_equip")
    props["canopy_firstaid"] = build_canopy(mesh_dir, "canopy_firstaid", 3.0, 3.0, "canopy_firstaid")
    props["folding_table"] = build_folding_table(mesh_dir)
    props["camp_chair_olive"] = build_camp_chair(mesh_dir, "camp_chair_olive", "chair_olive")
    props["camp_chair_navy"] = build_camp_chair(mesh_dir, "camp_chair_navy", "chair_navy")
    props["camp_chair_charcoal"] = build_camp_chair(mesh_dir, "camp_chair_charcoal", "chair_charcoal")
    props["laptop_gcs"] = build_laptop(mesh_dir, "laptop_gcs", "screen_gcs_map.png")
    props["laptop_jury"] = build_laptop(mesh_dir, "laptop_jury", "screen_jury_timer.png")
    props["laptop_diag"] = build_laptop(mesh_dir, "laptop_diag", "screen_link_diag.png")
    props["field_monitor"] = build_field_monitor(mesh_dir)
    props["pelican_large_black"] = build_pelican_case(mesh_dir, "pelican_large_black", (0.86, 0.56, 0.34), [0.14, 0.15, 0.16], wheels=True, opened=False)
    props["pelican_large_olive"] = build_pelican_case(mesh_dir, "pelican_large_olive", (0.76, 0.52, 0.32), [0.30, 0.34, 0.25], wheels=True, opened=False)
    props["pelican_medium_yellow"] = build_pelican_case(mesh_dir, "pelican_medium_yellow", (0.56, 0.42, 0.24), [0.82, 0.62, 0.14], wheels=False, opened=False)
    props["pelican_open_black"] = build_pelican_case(mesh_dir, "pelican_open_black", (0.58, 0.44, 0.22), [0.14, 0.15, 0.16], wheels=False, opened=True)
    props["antenna_mast_tripod"] = build_antenna_mast_tripod(mesh_dir)
    props["weather_mast"] = build_weather_mast(mesh_dir)
    props["radio_station"] = build_radio_station(mesh_dir)
    props["rc_transmitter"] = build_rc_transmitter(mesh_dir)
    props["field_generator"] = build_field_generator(mesh_dir)
    props["fuel_jerrycan"] = build_fuel_jerrycan(mesh_dir)
    props["cable_ramp"] = build_cable_ramp(mesh_dir)
    props["cable_coil_yellow"] = build_cable_coil(mesh_dir, "cable_coil_yellow", [0.82, 0.64, 0.12], 0.18)
    props["cable_coil_black"] = build_cable_coil(mesh_dir, "cable_coil_black", [0.11, 0.11, 0.12], 0.16)
    props["safety_cone"] = build_safety_cone(mesh_dir)
    props["fire_extinguisher"] = build_fire_extinguisher(mesh_dir)
    props["water_cooler"] = build_water_cooler(mesh_dir)
    props["water_jug"] = build_water_jug(mesh_dir)
    props["first_aid_kit"] = build_first_aid_kit(mesh_dir)
    props["aframe_sign"] = build_aframe_sign(mesh_dir)
    props["clipboard"] = build_clipboard(mesh_dir)
    props["timer_box"] = build_timer_box(mesh_dir)
    props["walkie_talkie"] = build_walkie_talkie(mesh_dir)
    props["megaphone"] = build_megaphone(mesh_dir)
    props["tool_box"] = build_tool_box(mesh_dir)
    props["lipo_ammo_can"] = build_lipo_ammo_can(mesh_dir)
    return props
