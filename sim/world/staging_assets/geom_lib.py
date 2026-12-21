"""Pure-numpy Wavefront OBJ mesh builder for offline Gazebo Harmonic asset generation.

Every sub-mesh represents a single material group so each SDF <visual> binds a single
explicit <material><pbr><metal> block with zero .mtl ambiguity in gz-rendering (ogre2).
Coordinates are right-handed ENU meters (X east, Y north, Z up).
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Iterable, Sequence

import numpy as np


def normalize(v: np.ndarray, eps: float = 1e-9) -> np.ndarray:
    n = np.linalg.norm(v, axis=-1, keepdims=True)
    return np.where(n > eps, v / np.maximum(n, eps), np.array([0.0, 0.0, 1.0]))


def rotation_matrix_xyz(roll: float = 0.0, pitch: float = 0.0, yaw: float = 0.0) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


def frame_from_tangent(tangent: np.ndarray, up_hint: np.ndarray | None = None) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    t = normalize(np.asarray(tangent, dtype=np.float64))
    if up_hint is None:
        up_hint = np.array([0.0, 0.0, 1.0]) if abs(t[2]) < 0.92 else np.array([1.0, 0.0, 0.0])
    else:
        up_hint = np.asarray(up_hint, dtype=np.float64)
        if abs(float(np.dot(t, normalize(up_hint)))) > 0.96:
            up_hint = np.array([1.0, 0.0, 0.0]) if abs(t[0]) < 0.8 else np.array([0.0, 1.0, 0.0])
    b = normalize(np.cross(up_hint, t))
    n = normalize(np.cross(t, b))
    return n, b, t


class SubMesh:
    """Single-material triangle mesh with vertices, UVs, and optional hard/smooth normals."""

    def __init__(self, name: str, smooth: bool = True) -> None:
        self.name = name
        self.smooth = smooth
        self._verts: list[np.ndarray] = []
        self._uvs: list[np.ndarray] = []
        self._faces: list[np.ndarray] = []  # indices into verts & uvs (same indexing)
        self._flat_normals: list[np.ndarray] | None = None if smooth else []
        self._v_count = 0

    def add_raw(
        self,
        verts: np.ndarray,
        uvs: np.ndarray,
        faces: np.ndarray,
        smooth_override: bool | None = None,
    ) -> None:
        verts = np.asarray(verts, dtype=np.float64).reshape(-1, 3)
        uvs = np.asarray(uvs, dtype=np.float64).reshape(-1, 2)
        faces = np.asarray(faces, dtype=np.int32).reshape(-1, 3)
        if len(verts) == 0 or len(faces) == 0:
            return
        use_smooth = self.smooth if smooth_override is None else smooth_override
        offset = self._v_count
        self._verts.append(verts)
        self._uvs.append(uvs)
        self._faces.append(faces + offset)
        self._v_count += len(verts)
        if self._flat_normals is not None:
            v0 = verts[faces[:, 0]]
            v1 = verts[faces[:, 1]]
            v2 = verts[faces[:, 2]]
            fn = normalize(np.cross(v1 - v0, v2 - v0))
            self._flat_normals.append(fn)
        elif not use_smooth:
            # If mixing flat faces into smooth mesh, duplicate vertices beforehand (helper handles it).
            pass

    def merge_arrays(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        if not self._verts:
            return np.zeros((0, 3)), np.zeros((0, 2)), np.zeros((0, 3), dtype=np.int32)
        return np.vstack(self._verts), np.vstack(self._uvs), np.vstack(self._faces)

    def transform(self, mat3: np.ndarray | None = None, offset: Sequence[float] | None = None) -> None:
        for i, v in enumerate(self._verts):
            if mat3 is not None:
                v = v @ mat3.T
            if offset is not None:
                v = v + np.asarray(offset, dtype=np.float64)
            self._verts[i] = v
        if self._flat_normals is not None and mat3 is not None:
            for i, fn in enumerate(self._flat_normals):
                self._flat_normals[i] = normalize(fn @ mat3.T)

    def bounds(self) -> tuple[np.ndarray, np.ndarray]:
        v, _, _ = self.merge_arrays()
        if len(v) == 0:
            return np.zeros(3), np.zeros(3)
        return v.min(axis=0), v.max(axis=0)

    def write_obj(self, path: Path) -> dict[str, object]:
        path.parent.mkdir(parents=True, exist_ok=True)
        verts, uvs, faces = self.merge_arrays()
        if len(verts) == 0 or len(faces) == 0:
            raise ValueError(f"SubMesh {self.name} is empty")

        lines: list[str] = [f"# Procedural mesh: {self.name}", f"o {self.name}"]
        for x, y, z in verts:
            lines.append(f"v {x:.5f} {y:.5f} {z:.5f}")
        for u, w in uvs:
            lines.append(f"vt {u:.5f} {w:.5f}")

        if self.smooth:
            vn = np.zeros_like(verts)
            v0 = verts[faces[:, 0]]
            v1 = verts[faces[:, 1]]
            v2 = verts[faces[:, 2]]
            face_area_n = np.cross(v1 - v0, v2 - v0)
            np.add.at(vn, faces[:, 0], face_area_n)
            np.add.at(vn, faces[:, 1], face_area_n)
            np.add.at(vn, faces[:, 2], face_area_n)
            vn = normalize(vn)
            for nx, ny, nz in vn:
                lines.append(f"vn {nx:.5f} {ny:.5f} {nz:.5f}")
            for a, b, c in faces + 1:
                lines.append(f"f {a}/{a}/{a} {b}/{b}/{b} {c}/{c}/{c}")
        else:
            assert self._flat_normals is not None
            fn = np.vstack(self._flat_normals)
            for nx, ny, nz in fn:
                lines.append(f"vn {nx:.5f} {ny:.5f} {nz:.5f}")
            for fi, (a, b, c) in enumerate(faces + 1, start=1):
                lines.append(f"f {a}/{a}/{fi} {b}/{b}/{fi} {c}/{c}/{fi}")

        path.write_text("\n".join(lines) + "\n", encoding="utf-8")
        lo, hi = verts.min(axis=0), verts.max(axis=0)
        return {
            "verts": int(len(verts)),
            "tris": int(len(faces)),
            "min": [round(float(x), 4) for x in lo],
            "max": [round(float(x), 4) for x in hi],
        }


def add_loft(
    mesh: SubMesh,
    rings: Sequence[np.ndarray],
    u_coords: Sequence[float] | None = None,
    v_coords: Sequence[float] | None = None,
    cap_start: bool = True,
    cap_end: bool = True,
    flip_winding: bool = False,
) -> None:
    """Loft a closed tube through a list of (N, 3) rings with optional end caps."""
    n_rings = len(rings)
    if n_rings < 2:
        raise ValueError("add_loft requires at least 2 rings")
    n_seg = len(rings[0])
    if any(len(r) != n_seg for r in rings):
        raise ValueError(f"add_loft requires equal ring sizes, got {[len(r) for r in rings]}")
    # Duplicate seam vertex so UV wraps cleanly 0 -> 1 without seam stretching.
    cols = n_seg + 1
    if u_coords is None:
        u_vals = np.linspace(0.0, 1.0, cols)
    else:
        u_vals = np.asarray(u_coords, dtype=np.float64)
        if len(u_vals) == n_seg:
            u_vals = np.append(u_vals, u_vals[0] + 1.0)
    if v_coords is None:
        v_vals = np.linspace(0.0, 1.0, n_rings)
    else:
        v_vals = np.asarray(v_coords, dtype=np.float64)

    verts = []
    uvs = []
    for r_i, ring in enumerate(rings):
        ring_arr = np.asarray(ring, dtype=np.float64)
        ring_closed = np.vstack([ring_arr, ring_arr[0:1]])
        verts.append(ring_closed)
        uv_row = np.column_stack([u_vals, np.full(cols, v_vals[r_i])])
        uvs.append(uv_row)

    verts_arr = np.vstack(verts)
    uvs_arr = np.vstack(uvs)
    faces = []
    for r in range(n_rings - 1):
        base0 = r * cols
        base1 = (r + 1) * cols
        for s in range(n_seg):
            a = base0 + s
            b = base0 + s + 1
            c = base1 + s + 1
            d = base1 + s
            if not flip_winding:
                faces.append([a, b, c])
                faces.append([a, c, d])
            else:
                faces.append([a, c, b])
                faces.append([a, d, c])

    # Auto-check outward winding using radial vectors from ring centers.
    v_arr_check = np.asarray(verts_arr)
    center_0 = np.mean(np.asarray(rings[0]), axis=0)
    center_mid = np.mean(np.asarray(rings[n_rings // 2]), axis=0)
    f0 = faces[0]
    tri_n = np.cross(v_arr_check[f0[1]] - v_arr_check[f0[0]], v_arr_check[f0[2]] - v_arr_check[f0[0]])
    radial = ((v_arr_check[f0[0]] + v_arr_check[f0[1]] + v_arr_check[f0[2]]) / 3.0) - (
        0.5 * (center_0 + np.mean(np.asarray(rings[1]), axis=0))
    )
    need_flip = bool(np.dot(tri_n, radial) < 0.0)
    if need_flip:
        faces = [[a, c, b] for a, b, c in faces]

    # End caps (use center vertex with outward normal aligned to axis).
    if cap_start:
        c0 = np.mean(np.asarray(rings[0]), axis=0)
        axis_in = center_mid - c0 if np.linalg.norm(center_mid - c0) > 1e-6 else np.array([0.0, 0.0, 1.0])
        c_idx = len(verts_arr)
        verts_arr = np.vstack([verts_arr, c0[None, :]])
        uvs_arr = np.vstack([uvs_arr, np.array([[0.5, 0.0]])])
        for s in range(n_seg):
            a = s
            b = s + 1
            tn = np.cross(verts_arr[b] - verts_arr[c_idx], verts_arr[a] - verts_arr[c_idx])
            if np.dot(tn, -axis_in) >= 0.0:
                faces.append([c_idx, b, a])
            else:
                faces.append([c_idx, a, b])

    if cap_end:
        ce = np.mean(np.asarray(rings[-1]), axis=0)
        axis_out = ce - center_mid if np.linalg.norm(ce - center_mid) > 1e-6 else np.array([0.0, 0.0, 1.0])
        c_idx = len(verts_arr)
        verts_arr = np.vstack([verts_arr, ce[None, :]])
        uvs_arr = np.vstack([uvs_arr, np.array([[0.5, 1.0]])])
        base = (n_rings - 1) * cols
        for s in range(n_seg):
            a = base + s
            b = base + s + 1
            tn = np.cross(verts_arr[a] - verts_arr[c_idx], verts_arr[b] - verts_arr[c_idx])
            if np.dot(tn, axis_out) >= 0.0:
                faces.append([c_idx, a, b])
            else:
                faces.append([c_idx, b, a])

    mesh.add_raw(verts_arr, uvs_arr, np.asarray(faces, dtype=np.int32))


def make_ellipse_ring(
    center: Sequence[float],
    rx: float,
    ry: float,
    n_seg: int = 16,
    mat3: np.ndarray | None = None,
    super_p: float = 2.0,
) -> np.ndarray:
    """Create a ring of points in local XY plane (superellipse if super_p != 2)."""
    angles = np.linspace(0.0, 2.0 * math.pi, n_seg, endpoint=False)
    ca = np.cos(angles)
    sa = np.sin(angles)
    if abs(super_p - 2.0) > 1e-3:
        exp = 2.0 / super_p
        xs = rx * np.sign(ca) * (np.abs(ca) ** exp)
        ys = ry * np.sign(sa) * (np.abs(sa) ** exp)
    else:
        xs = rx * ca
        ys = ry * sa
    pts = np.column_stack([xs, ys, np.zeros(n_seg)])
    if mat3 is not None:
        pts = pts @ mat3.T
    return pts + np.asarray(center, dtype=np.float64)


def add_tube(
    mesh: SubMesh,
    points: Sequence[Sequence[float]],
    radii: float | Sequence[float],
    n_seg: int = 10,
    cap_start: bool = True,
    cap_end: bool = True,
    uv_scale_v: float = 1.0,
) -> None:
    """Sweep a circular cross-section along a 3D polyline using parallel transport."""
    pts = np.asarray(points, dtype=np.float64)
    if len(pts) < 2:
        return
    if isinstance(radii, (int, float)):
        r_arr = np.full(len(pts), float(radii))
    else:
        r_arr = np.asarray(radii, dtype=np.float64)

    tangents = np.zeros_like(pts)
    tangents[0] = normalize(pts[1] - pts[0])
    tangents[-1] = normalize(pts[-1] - pts[-2])
    for i in range(1, len(pts) - 1):
        t = normalize(pts[i] - pts[i - 1]) + normalize(pts[i + 1] - pts[i])
        tangents[i] = normalize(t) if np.linalg.norm(t) > 1e-6 else normalize(pts[i + 1] - pts[i])

    n0, b0, _ = frame_from_tangent(tangents[0])
    rings = []
    cur_n = n0
    cum_len = [0.0]
    for i in range(len(pts)):
        t = tangents[i]
        if i > 0:
            cum_len.append(cum_len[-1] + float(np.linalg.norm(pts[i] - pts[i - 1])))
            # Parallel transport previous normal onto plane perpendicular to t
            cur_n = cur_n - float(np.dot(cur_n, t)) * t
            if np.linalg.norm(cur_n) < 1e-6:
                cur_n, _, _ = frame_from_tangent(t)
            else:
                cur_n = normalize(cur_n)
        cur_b = normalize(np.cross(t, cur_n))
        ang = np.linspace(0.0, 2.0 * math.pi, n_seg, endpoint=False)
        r = r_arr[i]
        ring = pts[i][None, :] + r * (np.cos(ang)[:, None] * cur_n[None, :] + np.sin(ang)[:, None] * cur_b[None, :])
        rings.append(ring)

    total = max(cum_len[-1], 1e-6)
    v_coords = [c / total * uv_scale_v for c in cum_len]
    add_loft(mesh, rings, v_coords=v_coords, cap_start=cap_start, cap_end=cap_end)


def add_cylinder(
    mesh: SubMesh,
    p0: Sequence[float],
    p1: Sequence[float],
    r0: float,
    r1: float | None = None,
    n_seg: int = 16,
    cap_start: bool = True,
    cap_end: bool = True,
    uv_scale_v: float = 1.0,
) -> None:
    if r1 is None:
        r1 = r0
    add_tube(mesh, [p0, p1], [r0, r1], n_seg=n_seg, cap_start=cap_start, cap_end=cap_end, uv_scale_v=uv_scale_v)


def add_box(
    mesh: SubMesh,
    size: Sequence[float],
    center: Sequence[float] = (0.0, 0.0, 0.0),
    mat3: np.ndarray | None = None,
    uv_scale: float = 1.0,
    bevel: float = 0.0,
) -> None:
    """Add a box (or subtly chamfered box when bevel > 0) with clean face UVs."""
    sx, sy, sz = float(size[0]), float(size[1]), float(size[2])
    hx, hy, hz = sx * 0.5, sy * 0.5, sz * 0.5
    if bevel > 0.0:
        b = min(bevel, hx * 0.35, hy * 0.35, hz * 0.35)
        # Beveled box built from 4 inset rectangular rings along Z (bottom, bottom+b, top-b, top).
        def rect_ring(ax: float, ay: float, z: float) -> np.ndarray:
            ix, iy = max(ax - b * 0.4, 1e-5), max(ay - b * 0.4, 1e-5)
            return np.array([
                [ix, -ay, z],
                [ax, -iy, z],
                [ax, iy, z],
                [ix, ay, z],
                [-ix, ay, z],
                [-ax, iy, z],
                [-ax, -iy, z],
                [-ix, -ay, z],
            ], dtype=np.float64)

        rings = [
            rect_ring(hx - b, hy - b, -hz),
            rect_ring(hx, hy, -hz + b),
            rect_ring(hx, hy, hz - b),
            rect_ring(hx - b, hy - b, hz),
        ]
        # Transform rings
        out_rings = []
        for r in rings:
            rr = r @ mat3.T if mat3 is not None else r
            rr = rr + np.asarray(center, dtype=np.float64)
            out_rings.append(rr)
        add_loft(mesh, out_rings, cap_start=True, cap_end=True)
        return

    # Sharp 24-vertex box so flat normals and face UVs stay razor crisp.
    faces_spec = [
        # normal, corners CCW viewed from outside, (u_len, v_len)
        ([0, 0, 1], [[-hx, -hy, hz], [hx, -hy, hz], [hx, hy, hz], [-hx, hy, hz]], (sx, sy)),
        ([0, 0, -1], [[-hx, hy, -hz], [hx, hy, -hz], [hx, -hy, -hz], [-hx, -hy, -hz]], (sx, sy)),
        ([1, 0, 0], [[hx, -hy, -hz], [hx, hy, -hz], [hx, hy, hz], [hx, -hy, hz]], (sy, sz)),
        ([-1, 0, 0], [[-hx, hy, -hz], [-hx, -hy, -hz], [-hx, -hy, hz], [-hx, hy, hz]], (sy, sz)),
        ([0, 1, 0], [[hx, hy, -hz], [-hx, hy, -hz], [-hx, hy, hz], [hx, hy, hz]], (sx, sz)),
        ([0, -1, 0], [[-hx, -hy, -hz], [hx, -hy, -hz], [hx, -hy, hz], [-hx, -hy, hz]], (sx, sz)),
    ]
    verts = []
    uvs = []
    faces = []
    c = np.asarray(center, dtype=np.float64)
    for fi, (_, corners, (ul, vl)) in enumerate(faces_spec):
        base = fi * 4
        arr = np.asarray(corners, dtype=np.float64)
        if mat3 is not None:
            arr = arr @ mat3.T
        arr = arr + c
        verts.append(arr)
        uvs.append(np.array([[0.0, 0.0], [ul * uv_scale, 0.0], [ul * uv_scale, vl * uv_scale], [0.0, vl * uv_scale]]))
        faces.append([base, base + 1, base + 2])
        faces.append([base, base + 2, base + 3])
    mesh.add_raw(np.vstack(verts), np.vstack(uvs), np.asarray(faces, dtype=np.int32))


def add_quad(
    mesh: SubMesh,
    corners: Sequence[Sequence[float]],
    uvs: Sequence[Sequence[float]] | None = None,
    double_sided: bool = False,
) -> None:
    """Add a single UV-mapped quad (4 corners CCW for outward normal)."""
    c = np.asarray(corners, dtype=np.float64)
    if uvs is None:
        uv_arr = np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]])
    else:
        uv_arr = np.asarray(uvs, dtype=np.float64)
    mesh.add_raw(c, uv_arr, np.array([[0, 1, 2], [0, 2, 3]], dtype=np.int32))
    if double_sided:
        mesh.add_raw(c, uv_arr, np.array([[0, 2, 1], [0, 3, 2]], dtype=np.int32))


def add_ellipsoid(
    mesh: SubMesh,
    radii: Sequence[float],
    center: Sequence[float] = (0.0, 0.0, 0.0),
    mat3: np.ndarray | None = None,
    n_lat: int = 12,
    n_lon: int = 18,
    phi_range: tuple[float, float] = (-math.pi * 0.5, math.pi * 0.5),
    cap_start: bool = False,
    cap_end: bool = False,
) -> None:
    """Add a UV-mapped ellipsoid (or spherical cap/dome when phi_range restricted)."""
    rx, ry, rz = float(radii[0]), float(radii[1]), float(radii[2])
    phi0, phi1 = phi_range
    # Avoid exact degenerate pole radius for clean normals.
    eps = 0.03
    phis = np.linspace(max(phi0, -math.pi * 0.5 + eps), min(phi1, math.pi * 0.5 - eps), n_lat)
    rings = []
    for phi in phis:
        cp, sp = math.cos(phi), math.sin(phi)
        ang = np.linspace(0.0, 2.0 * math.pi, n_lon, endpoint=False)
        pts = np.column_stack([rx * cp * np.cos(ang), ry * cp * np.sin(ang), np.full(n_lon, rz * sp)])
        if mat3 is not None:
            pts = pts @ mat3.T
        pts = pts + np.asarray(center, dtype=np.float64)
        rings.append(pts)
    add_loft(
        mesh,
        rings,
        cap_start=cap_start or (phi0 <= -math.pi * 0.5 + 0.06),
        cap_end=cap_end or (phi1 >= math.pi * 0.5 - 0.06),
    )


def add_sheet_grid(
    mesh: SubMesh,
    grid: np.ndarray,
    uvs: np.ndarray | None = None,
    double_sided: bool = False,
    thickness: float = 0.0,
) -> None:
    """Build a quad-mesh surface from (R, C, 3) grid points with optional solid thickness."""
    rows, cols, _ = grid.shape
    if uvs is None:
        u = np.linspace(0.0, 1.0, cols)
        v = np.linspace(0.0, 1.0, rows)
        uu, vv = np.meshgrid(u, v)
        uv_grid = np.stack([uu, vv], axis=-1)
    else:
        uv_grid = np.asarray(uvs, dtype=np.float64)

    verts_top = grid.reshape(-1, 3)
    uvs_top = uv_grid.reshape(-1, 2)
    faces_top = []
    for r in range(rows - 1):
        for c in range(cols - 1):
            a = r * cols + c
            b = a + 1
            cc = (r + 1) * cols + c + 1
            d = (r + 1) * cols + c
            faces_top.append([a, b, cc])
            faces_top.append([a, cc, d])
    faces_top_arr = np.asarray(faces_top, dtype=np.int32)
    mesh.add_raw(verts_top, uvs_top, faces_top_arr)

    if thickness > 0.0:
        verts_bot = verts_top.copy()
        verts_bot[:, 2] -= thickness
        faces_bot = faces_top_arr[:, [0, 2, 1]]
        mesh.add_raw(verts_bot, uvs_top, faces_bot)
        # Side skirts
        def stitch(idx_list: Iterable[int]) -> None:
            idxs = list(idx_list)
            sv, su, sf = [], [], []
            for k in range(len(idxs) - 1):
                i0, i1 = idxs[k], idxs[k + 1]
                base = len(sv)
                sv.extend([verts_top[i0], verts_top[i1], verts_bot[i1], verts_bot[i0]])
                su.extend([uvs_top[i0], uvs_top[i1], uvs_top[i1], uvs_top[i0]])
                sf.extend([[base, base + 2, base + 1], [base, base + 3, base + 2]])
            mesh.add_raw(np.asarray(sv), np.asarray(su), np.asarray(sf, dtype=np.int32))

        stitch(range(cols))
        stitch([r * cols + (cols - 1) for r in range(rows)])
        stitch([((rows - 1) * cols + c) for c in range(cols - 1, -1, -1)])
        stitch([r * cols for r in range(rows - 1, -1, -1)])
    elif double_sided:
        mesh.add_raw(verts_top, uvs_top, faces_top_arr[:, [0, 2, 1]])
