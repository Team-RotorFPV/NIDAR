"""Mission area planner for RescueSwarm."""

from __future__ import annotations

import hashlib
import heapq
import json
import math
import secrets
from typing import Any, Sequence

from shapely.geometry import GeometryCollection, LineString, MultiLineString, MultiPolygon, Point, Polygon
from shapely.geometry.base import BaseGeometry
from shapely.ops import split, unary_union

from gcs.kml_loader import check_boundary
from shared.geo import distance, is_inside, to_gps

PLAN_VERSION = 1

# Canonical ArduPilot MAVLink 2 frames & commands
MAV_FRAME_GLOBAL = 0
MAV_FRAME_GLOBAL_RELATIVE_ALT = 3
MAV_CMD_NAV_WAYPOINT = 16
MAV_CMD_NAV_LOITER_UNLIM = 17
MAV_CMD_NAV_TAKEOFF = 22
MAV_CMD_DO_CHANGE_SPEED = 178

_SETUP_KEYS = (
    "origin",
    "boundary",
    "fence",
    "sectors",
    "strips",
    "waiting",
    "strip_wp_index",
    "settings",
    "drones",
    "version",
)


def _require_polygon(boundary: Sequence[Sequence[float]] | Polygon, *, require_closed: bool = False) -> Polygon:
    if isinstance(boundary, Polygon):
        poly = boundary
    else:
        pts = [(float(p[0]), float(p[1])) for p in boundary]
        if len(pts) < (4 if require_closed else 3):
            raise ValueError("Boundary must have at least 4 points (closed ring)")
        if require_closed and distance(pts[0], pts[-1]) > 0.5:
            raise ValueError("Boundary ring must be closed at entry")
        poly = Polygon(pts)
    if poly.is_empty or not poly.is_valid or poly.area <= 0.0 or poly.interiors:
        raise ValueError("Boundary must be a valid simple polygon without holes")
    return poly


def _close_ring(coords: Sequence[Sequence[float]]) -> list[list[float]]:
    ring = [[float(p[0]), float(p[1])] for p in coords]
    if len(ring) >= 2 and ring[0] != ring[-1]:
        ring.append([ring[0][0], ring[0][1]])
    return ring


def _poly_to_ring(geom: BaseGeometry) -> list[list[float]]:
    if not isinstance(geom, Polygon) or geom.is_empty or geom.interiors:
        raise ValueError("Geometry must be a single contiguous polygon without holes")
    return _close_ring(list(geom.exterior.coords))


def _poly_len(pts: Sequence[Sequence[float]]) -> float:
    return sum(distance(a, b) for a, b in zip(pts, pts[1:]))


def make_geofence(
    boundary: Sequence[Sequence[float]] | Polygon,
    margin_m: float,
    pad: Sequence[float] = (0.0, 0.0),
) -> list[list[float]]:
    """Shrink `boundary` inward by `margin_m` and return a closed [x, y] fence ring."""
    poly = _require_polygon(boundary, require_closed=not isinstance(boundary, Polygon))
    if margin_m < 0.0:
        raise ValueError("margin_m must be non-negative")
    fenced = poly.buffer(-float(margin_m), join_style="mitre", mitre_limit=2.0)
    if not isinstance(fenced, Polygon) or fenced.is_empty or not fenced.is_valid or fenced.area <= 0.0:
        raise ValueError(f"Boundary collapses or splits under {margin_m} m geofence margin")
    if not fenced.contains(Point(float(pad[0]), float(pad[1]))):
        raise ValueError("Pad does not remain inside the geofence")
    return _close_ring(list(fenced.exterior.coords))


def _split_at_angle(poly: Polygon, pad: tuple[float, float], theta: float):
    minx, miny, maxx, maxy = poly.bounds
    ext = math.hypot(maxx - minx, maxy - miny) + 100.0
    dx, dy = math.cos(theta), math.sin(theta)
    nx, ny = -dy, dx
    px, py = pad
    line = LineString([(px - ext * dx, py - ext * dy), (px + ext * dx, py + ext * dy)])
    cut = poly.intersection(line)
    cut_len = float(cut.length) if not cut.is_empty else 0.0

    pos, neg = [], []
    for g in split(poly, line).geoms:
        if isinstance(g, Polygon) and g.area > 1e-6:
            rep = g.representative_point()
            (pos if (rep.x - px) * nx + (rep.y - py) * ny >= 0.0 else neg).append(g)
    return (unary_union(pos) if pos else None), (unary_union(neg) if neg else None), cut_len


def _equal_split_candidates(poly: Polygon, pad: tuple[float, float]):
    total = poly.area
    samples = []
    for i in range(180):
        th = math.pi * i / 180
        gp, gn, _ = _split_at_angle(poly, pad, th)
        samples.append((th, (gp.area if gp else 0.0) - (gn.area if gn else 0.0)))

    tol = 1e-4 * total
    if all(abs(d) <= tol for _, d in samples):
        # Symmetric polygon: polygon edge orientations (+ perpendiculars) and cardinal axes
        edge_angles = {0.0, 90.0}
        coords = list(poly.exterior.coords)
        for p1, p2 in zip(coords, coords[1:]):
            if distance(p1, p2) > 1e-3:
                ang = math.degrees(math.atan2(p2[1] - p1[1], p2[0] - p1[0])) % 180.0
                edge_angles.update((round(ang, 4), round((ang + 90.0) % 180.0, 4)))
        roots = [math.radians(a) for a in sorted(edge_angles)]
    else:
        roots = []
        for i in range(180):
            t0, d0 = samples[i]
            t1, d1 = samples[i + 1] if i + 1 < 180 else (math.pi, -samples[0][1])
            if abs(d0) <= tol:
                roots.append(t0)
            elif d0 * d1 < 0.0:
                lo, hi, d_lo = t0, t1, d0
                for _ in range(40):
                    mid = 0.5 * (lo + hi)
                    gp, gn, _ = _split_at_angle(poly, pad, mid)
                    dm = (gp.area if gp else 0.0) - (gn.area if gn else 0.0)
                    if d_lo * dm <= 0.0:
                        hi = mid
                    else:
                        lo, d_lo = mid, dm
                roots.append(0.5 * (lo + hi))

    out = []
    prev = -10.0
    for th in sorted(roots):
        if th - prev <= math.radians(1.0):
            continue
        prev = th
        gp, gn, cut_len = _split_at_angle(poly, pad, th)
        if isinstance(gp, Polygon) and isinstance(gn, Polygon) and abs(gp.area - gn.area) <= 0.01 * total:
            ca, cb = gp.representative_point(), gn.representative_point()
            g1, g2 = (gp, gn) if (ca.x, ca.y) >= (cb.x, cb.y) else (gn, gp)
            out.append((th, g1, g2, cut_len))
    if not out:
        raise ValueError("Cannot split boundary into two equal contiguous sectors through pad")
    return out


def split_sectors(
    boundary: Sequence[Sequence[float]] | Polygon,
    pad: Sequence[float] = (0.0, 0.0),
    preferred_angle_deg: float | None = None,
) -> tuple[list[list[float]], list[list[float]]]:
    """Cut `boundary` into two equal-area contiguous halves through `pad`."""
    poly = _require_polygon(boundary, require_closed=not isinstance(boundary, Polygon))
    pad_xy = (float(pad[0]), float(pad[1]))
    if not poly.contains(Point(pad_xy)):
        raise ValueError("Pad must lie inside the boundary to split sectors")

    cands = _equal_split_candidates(poly, pad_xy)
    if preferred_angle_deg is None:
        _, g1, g2, _ = min(cands, key=lambda c: c[3])
    else:
        pref = math.radians(preferred_angle_deg) % math.pi
        _, g1, g2, _ = min(cands, key=lambda c: (round(min(abs(c[0] - pref), math.pi - abs(c[0] - pref)), 6), c[3]))
    return _poly_to_ring(g1), _poly_to_ring(g2)


def safe_route(
    start: Sequence[float],
    end: Sequence[float],
    fence: Sequence[Sequence[float]] | Polygon,
    safety_inset_m: float = 0.25,
) -> list[list[float]]:
    """Return shortest polyline from `start` to `end` staying strictly inside `fence`."""
    fence_poly = _require_polygon(fence)
    s_pt, e_pt = [float(start[0]), float(start[1])], [float(end[0]), float(end[1])]
    if not is_inside([s_pt], fence_poly) or not is_inside([e_pt], fence_poly):
        raise ValueError(f"Route endpoints {s_pt} -> {e_pt} must lie inside geofence")
    if is_inside([s_pt, e_pt], fence_poly):
        return [s_pt, e_pt]

    nav_pts: list[list[float]] = []
    for inset in (safety_inset_m, 0.05, 0.0):
        cand = fence_poly.buffer(-inset, join_style="mitre", mitre_limit=2.0) if inset > 0.0 else fence_poly
        if not cand.is_empty:
            polys = [cand] if isinstance(cand, Polygon) else list(cand.geoms)
            pts = [[float(vx), float(vy)] for p in polys for vx, vy in list(p.exterior.coords)[:-1]]
            nav_pts = [pt for pt in pts if is_inside([pt], fence_poly)]
            if nav_pts:
                break

    nodes = [s_pt, *nav_pts, e_pt]
    n = len(nodes)
    dist_arr, prev = [math.inf] * n, [-1] * n
    dist_arr[0] = 0.0
    heap: list[tuple[float, int]] = [(0.0, 0)]
    while heap:
        cd, u = heapq.heappop(heap)
        if cd > dist_arr[u]:
            continue
        if u == n - 1:
            break
        for v in range(n):
            if v != u and is_inside([nodes[u], nodes[v]], fence_poly):
                nd = cd + distance(nodes[u], nodes[v])
                if nd < dist_arr[v]:
                    dist_arr[v], prev[v] = nd, u
                    heapq.heappush(heap, (nd, v))

    if math.isinf(dist_arr[-1]):
        raise ValueError(f"No safe path inside geofence between {s_pt} and {e_pt}")
    path: list[list[float]] = []
    cur = n - 1
    while cur != -1:
        path.append(nodes[cur])
        cur = prev[cur]
    path.reverse()
    if not is_inside(path, fence_poly):
        raise ValueError("Computed avoidance route leaves geofence")
    return path


def _iter_lines(geom: BaseGeometry) -> list[LineString]:
    if geom.is_empty:
        return []
    if isinstance(geom, LineString):
        return [geom]
    if isinstance(geom, (MultiLineString, GeometryCollection)):
        return [ln for g in geom.geoms for ln in _iter_lines(g)]
    return []


def make_strips(
    sector_poly: Polygon,
    scan_clip: Polygon | MultiPolygon,
    angle_deg: float,
    spacing_m: float,
    pad: tuple[float, float],
    fence_poly: Polygon,
) -> list[dict[str, Any]]:
    """Parallel strips at this angle inside `scan_clip`, in the order they are flown from the pad."""
    th = math.radians(angle_deg)
    ux, uy = math.cos(th), math.sin(th)
    vx, vy = -uy, ux
    coords = list(sector_poly.exterior.coords)
    v_vals = [x * vx + y * vy for x, y in coords]
    u_vals = [x * ux + y * uy for x, y in coords]
    v_min, v_max = min(v_vals), max(v_vals)
    width = v_max - v_min
    if width <= 0.0:
        return []

    n = max(1, math.ceil(width / float(spacing_m)))
    w = width / n
    u_mid = 0.5 * (min(u_vals) + max(u_vals))
    minx, miny, maxx, maxy = sector_poly.bounds
    ext = math.hypot(maxx - minx, maxy - miny) + 100.0

    segs: list[tuple[list[float], list[float]]] = []
    for i in range(n):
        vi = v_min + (i + 0.5) * w
        cx, cy = u_mid * ux + vi * vx, u_mid * uy + vi * vy
        line = LineString([(cx - ext * ux, cy - ext * uy), (cx + ext * ux, cy + ext * uy)])
        for seg in _iter_lines(scan_clip.intersection(line)):
            if seg.length >= 1.0:
                sc = list(seg.coords)
                segs.append(([float(sc[0][0]), float(sc[0][1])], [float(sc[-1][0]), float(sc[-1][1])]))
    if not segs:
        return []

    segs.sort(key=lambda ab: (min(distance(pad, ab[0]), distance(pad, ab[1])),
                              distance(pad, [0.5 * (ab[0][0] + ab[1][0]), 0.5 * (ab[0][1] + ab[1][1])])))

    ordered: list[dict[str, Any]] = []
    prev = [pad[0], pad[1]]
    for idx, (a, b) in enumerate(segs, start=1):
        da = _poly_len(safe_route(prev, a, fence_poly))
        db = _poly_len(safe_route(prev, b, fence_poly))
        start, end = (a, b) if da <= db else (b, a)
        ordered.append({"number": idx, "start": start, "end": end, "length_m": round(distance(start, end), 3)})
        prev = end
    return ordered


def footprint(drone: dict[str, Any]) -> tuple[float, float]:
    """Width and depth in metres of the ground in one image."""
    camera = drone["camera"]
    return drone["height_m"] * camera["width"] / camera["focal_px"], drone["height_m"] * camera["height"] / camera["focal_px"]


def _swept_rect(start: Sequence[float], end: Sequence[float], footprint_w_m: float, footprint_h_m: float) -> Polygon:
    dx, dy = float(end[0]) - float(start[0]), float(end[1]) - float(start[1])
    length = math.hypot(dx, dy)
    if length <= 1e-6:
        return Point(float(start[0]), float(start[1])).buffer(0.5 * footprint_h_m)
    ux, uy = dx / length, dy / length
    vx, vy = -uy, ux
    hw, hh = 0.5 * footprint_w_m, 0.5 * footprint_h_m
    sx, sy = float(start[0]), float(start[1])
    ex, ey = float(end[0]), float(end[1])
    return Polygon([
        (sx - hh * ux - hw * vx, sy - hh * uy - hw * vy),
        (ex + hh * ux - hw * vx, ey + hh * uy - hw * vy),
        (ex + hh * ux + hw * vx, ey + hh * uy + hw * vy),
        (sx - hh * ux + hw * vx, sy - hh * uy + hw * vy),
    ])


def _unseen_area_m2(
    target_poly: Polygon | MultiPolygon,
    strips: Sequence[dict[str, Any]],
    footprint_w_m: float,
    footprint_h_m: float,
) -> float:
    if not strips:
        return float(target_poly.area)
    covered = unary_union([_swept_rect(s["start"], s["end"], footprint_w_m, footprint_h_m) for s in strips])
    return float(target_poly.difference(covered).area)


def _check_sector_strips(scan_clip: Polygon | MultiPolygon, strips: Sequence[dict[str, Any]]) -> None:
    if not strips:
        raise ValueError("No strips generated for sector")
    # Ensure every significant component of scan_clip receives at least one strip
    comps = [scan_clip] if isinstance(scan_clip, Polygon) else [g for g in scan_clip.geoms if g.area > 100.0]
    lines = [LineString([s["start"], s["end"]]) for s in strips]
    for comp in comps:
        if not any(comp.intersects(ln) for ln in lines):
            raise ValueError("Sector component has no strip coverage")


def _estimate_time_s(
    strips: Sequence[dict[str, Any]],
    fence_poly: Polygon,
    pad: tuple[float, float],
    height_m: float,
    speed_mps: float,
    climb_mps: float,
    turn_s: float,
) -> float:
    pad_pt = [pad[0], pad[1]]
    t = height_m / climb_mps + _poly_len(safe_route(pad_pt, strips[0]["start"], fence_poly)) / speed_mps
    for i, st in enumerate(strips):
        t += distance(st["start"], st["end"]) / speed_mps
        if i + 1 < len(strips):
            t += max(turn_s, _poly_len(safe_route(st["end"], strips[i + 1]["start"], fence_poly)) / speed_mps)
    return t + _poly_len(safe_route(strips[-1]["end"], pad_pt, fence_poly)) / speed_mps


def _candidate_angles(poly: Polygon, step_deg: float = 5.0) -> list[float]:
    angles = {round((i * step_deg) % 180.0, 4) for i in range(int(round(180.0 / step_deg)))}
    coords = list(poly.exterior.coords)
    for p1, p2 in zip(coords, coords[1:]):
        if distance(p1, p2) > 1e-3:
            ang = math.degrees(math.atan2(p2[1] - p1[1], p2[0] - p1[0])) % 180.0
            angles.update((round(ang, 4), round((ang + 90.0) % 180.0, 4)))
    return sorted(angles)


def make_waiting_points(
    fence: Sequence[Sequence[float]] | Polygon,
    pad: Sequence[float],
    radius_m: float,
    min_radius_m: float,
    drone_ids: Sequence[str],
) -> dict[str, list[float]]:
    """Place separated waiting points inside `fence`, never closer than `min_radius_m`."""
    fence_poly = _require_polygon(fence)
    px, py = float(pad[0]), float(pad[1])
    if not is_inside([[px, py]], fence_poly):
        raise ValueError("Pad is outside geofence")
    if radius_m < min_radius_m:
        raise ValueError(f"Waiting radius {radius_m} m cannot be less than {min_radius_m} m")

    inner = fence_poly.buffer(-1.0, join_style="mitre", mitre_limit=2.0)
    search_poly = inner if (isinstance(inner, Polygon) and not inner.is_empty and inner.contains(Point(px, py))) else fence_poly

    radii = [radius_m]
    if 0.85 * radius_m >= min_radius_m:
        radii.append(0.85 * radius_m)
    if min_radius_m not in radii:
        radii.append(min_radius_m)

    candidates: list[list[float]] = []
    for r in radii:
        pts = [
            [px + r * math.cos(math.radians(d)), py + r * math.sin(math.radians(d))]
            for d in range(0, 360, 5)
        ]
        valid = [pt for pt in pts if is_inside([pt], search_poly) and is_inside([[px, py], pt], fence_poly)]
        if len(valid) >= len(drone_ids):
            candidates = valid
            break

    if len(candidates) < len(drone_ids):
        raise ValueError(f"Cannot place {len(drone_ids)} waiting points >= {min_radius_m} m inside geofence")

    chosen = [candidates[0]]
    while len(chosen) < len(drone_ids):
        chosen.append(max(candidates, key=lambda c: min(distance(c, s) for s in chosen)))
    return {str(did): [float(pt[0]), float(pt[1])] for did, pt in zip(drone_ids, chosen)}


def strips_to_mission(
    strips: Sequence[dict[str, Any]],
    height: float,
    speed: float,
    *,
    origin: Sequence[float] | None = None,
    own_sector: int | None = None,
    fence: Sequence[Sequence[float]] | Polygon | None = None,
    pad: Sequence[float] = (0.0, 0.0),
) -> list[dict[str, Any]]:
    """Build ArduPilot Auto mission: home, takeoff, speed, own strips, gate, helper strips, end gate."""
    pad_xy = (float(pad[0]), float(pad[1]))
    fence_poly = _require_polygon(fence) if fence is not None else None
    items: list[dict[str, Any]] = []

    def _emit(
        cmd: int,
        name: str,
        x: float,
        y: float,
        alt: float,
        role: str,
        *,
        frame: int = MAV_FRAME_GLOBAL_RELATIVE_ALT,
        p1: float = 0.0,
        p2: float = 0.0,
        p3: float = 0.0,
        strip_num: int | None = None,
    ) -> None:
        spatial = cmd in (MAV_CMD_NAV_WAYPOINT, MAV_CMD_NAV_TAKEOFF, MAV_CMD_NAV_LOITER_UNLIM)
        lat, lon = to_gps(x, y, origin) if (origin is not None and spatial) else (0.0, 0.0)
        items.append(
            {
                "seq": len(items),
                "command": int(cmd),
                "command_name": name,
                "frame": int(frame),
                "x": float(x),
                "y": float(y),
                "lat": float(lat),
                "lon": float(lon),
                "alt": float(alt),
                "param1": float(p1),
                "param2": float(p2),
                "param3": float(p3),
                "param4": 0.0,
                "strip_number": strip_num,
                "role": role,
            }
        )

    _emit(MAV_CMD_NAV_WAYPOINT, "NAV_WAYPOINT", pad_xy[0], pad_xy[1], 0.0, "home", frame=MAV_FRAME_GLOBAL)
    _emit(MAV_CMD_NAV_TAKEOFF, "NAV_TAKEOFF", pad_xy[0], pad_xy[1], float(height), "takeoff")
    _emit(MAV_CMD_DO_CHANGE_SPEED, "DO_CHANGE_SPEED", 0.0, 0.0, 0.0, "speed", frame=MAV_FRAME_GLOBAL, p1=1.0, p2=float(speed), p3=-1.0)

    own = [dict(s) for s in strips] if own_sector is None else [dict(s) for s in strips if s.get("sector") == own_sector]
    helper = [] if own_sector is None else sorted(
        (dict(s) for s in strips if s.get("sector") != own_sector),
        key=lambda st: (
            max(distance(pad_xy, st["start"]), distance(pad_xy, st["end"])),
            distance(pad_xy, [0.5 * (st["start"][0] + st["end"][0]), 0.5 * (st["start"][1] + st["end"][1])]),
        ),
        reverse=True,
    )

    cur = [pad_xy[0], pad_xy[1]]

    def _emit_group(group: Sequence[dict[str, Any]]) -> None:
        nonlocal cur
        for st in group:
            s_pt = [float(st["start"][0]), float(st["start"][1])]
            e_pt = [float(st["end"][0]), float(st["end"][1])]
            if fence_poly is not None:
                for mid in safe_route(cur, s_pt, fence_poly)[1:-1]:
                    _emit(MAV_CMD_NAV_WAYPOINT, "NAV_WAYPOINT", mid[0], mid[1], float(height), "transit")
                if not is_inside([s_pt, e_pt], fence_poly):
                    raise ValueError(f"Strip {st.get('number')} leaves geofence")
            _emit(MAV_CMD_NAV_WAYPOINT, "NAV_WAYPOINT", s_pt[0], s_pt[1], float(height), "strip_start", strip_num=int(st["number"]))
            _emit(MAV_CMD_NAV_WAYPOINT, "NAV_WAYPOINT", e_pt[0], e_pt[1], float(height), "strip_end", strip_num=int(st["number"]))
            cur = e_pt

    _emit_group(own)
    _emit(MAV_CMD_NAV_LOITER_UNLIM, "NAV_LOITER_UNLIM", cur[0], cur[1], float(height), "hover_gate")
    if helper:
        _emit_group(helper)
        _emit(MAV_CMD_NAV_LOITER_UNLIM, "NAV_LOITER_UNLIM", cur[0], cur[1], float(height), "end_gate")
    return items


def _validate_connectors(
    mission: Sequence[dict[str, Any]],
    strips: Sequence[dict[str, Any]],
    own_sector: int,
    fence_poly: Polygon,
    waiting_pt: Sequence[float],
    pad_xy: tuple[float, float],
) -> list[dict[str, Any]]:
    """Verify every flown mission connector and waiting return; report any non-direct dynamic jumps."""
    nav_pts = [
        [float(it["x"]), float(it["y"])]
        for it in mission
        if it["command"] in (MAV_CMD_NAV_WAYPOINT, MAV_CMD_NAV_TAKEOFF, MAV_CMD_NAV_LOITER_UNLIM)
    ]
    for a, b in zip(nav_pts, nav_pts[1:]):
        if not is_inside([a, b], fence_poly):
            raise ValueError(f"Flown mission connector {a} -> {b} crosses outside geofence")

    wp = [float(waiting_pt[0]), float(waiting_pt[1])]
    if not is_inside([[pad_xy[0], pad_xy[1]], wp], fence_poly):
        raise ValueError("Pad to waiting point path crosses outside geofence")

    unsafe_dynamic: list[dict[str, Any]] = []
    own_ends = [s for s in strips if s["sector"] == own_sector]
    helper_starts = [s for s in strips if s["sector"] != own_sector]
    for st in strips:
        if not is_inside([st["end"], wp], fence_poly):
            safe_route(st["end"], wp, fence_poly)
            unsafe_dynamic.append({"kind": "return_to_waiting", "strip": st["number"], "scout": str(own_sector)})
    for s_own in own_ends:
        for s_help in helper_starts:
            if not is_inside([s_own["end"], s_help["start"]], fence_poly):
                safe_route(s_own["end"], s_help["start"], fence_poly)
                unsafe_dynamic.append({"kind": "helper_jump", "from_strip": s_own["number"], "to_strip": s_help["number"], "scout": str(own_sector)})
    return unsafe_dynamic


def _setup_payload(data: dict[str, Any]) -> dict[str, Any]:
    payload = {k: data[k] for k in _SETUP_KEYS}
    if "mission_id" in data:
        payload["mission_id"] = str(data["mission_id"])
    payload["origin"] = [float(payload["origin"][0]), float(payload["origin"][1])]
    payload["version"] = int(payload["version"])
    payload["strip_wp_index"] = {
        str(sid): {str(k): int(v) for k, v in idx_map.items()}
        for sid, idx_map in payload["strip_wp_index"].items()
    }
    return payload


def new_mission(plan: dict[str, Any]) -> dict[str, Any]:
    """Tag a plan with a fresh mission ID so re-planning the same field resets drone progress."""
    out = {**plan, "mission_id": secrets.token_hex(8)}
    out["checksum"] = recompute_checksum(out)
    return out


def recompute_checksum(data: dict[str, Any]) -> str:
    """Deterministically compute the setup checksum over setup_data fields (excluding checksum)."""
    canonical = json.dumps(_setup_payload(data), sort_keys=True, separators=(",", ":"), ensure_ascii=True)
    return hashlib.sha256(canonical.encode("utf-8")).hexdigest()[:16]


def setup_data(plan: dict[str, Any]) -> dict[str, Any]:
    """Extract the canonical setup bundle sent to every drone Pi, with verified checksum."""
    out = _setup_payload(plan)
    out["checksum"] = recompute_checksum(out)
    return out


def make_plan(
    boundary: Sequence[Sequence[float]],
    origin: Sequence[float],
    settings: dict[str, Any],
    drones: dict[str, dict[str, Any]],
) -> dict[str, Any]:
    """Create a validated JSON-serializable mission plan from closed [x, y] boundary and configs."""
    fence_margin_m = float(settings["fence_margin_m"])
    chk = check_boundary(boundary, fence_margin_m)
    if not chk:
        raise ValueError(chk.reason)

    bnd_poly = _require_polygon(boundary, require_closed=True)
    origin_ll = [float(origin[0]), float(origin[1])]
    pad_xy = (0.0, 0.0)

    spacing_m = float(settings["strip_spacing_m"])
    end_margin_m = float(settings["strip_end_margin_m"])
    waiting_m = float(settings["waiting_point_m"])
    min_wait_m = float(settings["pad_clear_m"])
    climb_mps, turn_s = float(settings["climb_mps"]), float(settings["turn_s"])

    fence_ring = make_geofence(bnd_poly, margin_m=fence_margin_m, pad=pad_xy)
    fence_poly = _require_polygon(fence_ring)
    waiting = make_waiting_points(
        fence_poly, pad=pad_xy, radius_m=waiting_m, min_radius_m=min_wait_m, drone_ids=tuple(sorted(map(str, drones)))
    )

    scan_area = bnd_poly.buffer(-end_margin_m, join_style="mitre", mitre_limit=2.0)
    if scan_area.is_empty:
        raise ValueError(f"Boundary collapses under {end_margin_m} m end margin")

    d1, d2 = drones["1"], drones["2"]
    # Either scout can fly any strip, so coverage is bounded by the smallest scout footprint
    fw, fh = (min(sizes) for sizes in zip(footprint(d1), footprint(d2)))
    cand_angles = _candidate_angles(bnd_poly, step_deg=5.0)
    best = None
    for _, g1, g2, _ in _equal_split_candidates(bnd_poly, pad_xy):
        c1, c2 = g1.intersection(scan_area).intersection(fence_poly), g2.intersection(scan_area).intersection(fence_poly)
        if c1.is_empty or c2.is_empty:
            continue
        for ang in cand_angles:
            s1 = make_strips(g1, c1, ang, spacing_m, pad_xy, fence_poly)
            s2 = make_strips(g2, c2, ang, spacing_m, pad_xy, fence_poly)
            if not s1 or not s2:
                continue
            try:
                _check_sector_strips(c1, s1)
                _check_sector_strips(c2, s2)
                t1 = _estimate_time_s(s1, fence_poly, pad_xy, float(d1["height_m"]), float(d1["speed_mps"]), climb_mps, turn_s)
                t2 = _estimate_time_s(s2, fence_poly, pad_xy, float(d2["height_m"]), float(d2["speed_mps"]), climb_mps, turn_s)
            except ValueError:
                continue
            unseen = _unseen_area_m2(bnd_poly, s1 + s2, fw, fh)
            # Prioritize full coverage (unseen <= 0.1 m^2), then minimal residual, then fastest scan
            key = (unseen > 0.1, round(unseen, 2), max(t1, t2), t1 + t2)
            if best is None or key < best[0]:
                best = (key, unseen, ang, g1, g2, s1, s2, t1, t2)

    if best is None:
        raise ValueError("Unable to produce a safe strip plan covering both sectors")
    _, unseen_m2, best_ang, sec1_geom, sec2_geom, strips_1, strips_2, t1_s, t2_s = best

    all_strips: list[dict[str, Any]] = []
    for sec_id, sec_strips in ((1, strips_1), (2, strips_2)):
        for st in sec_strips:
            all_strips.append(
                {
                    "number": len(all_strips) + 1,
                    "sector": sec_id,
                    "start": st["start"],
                    "end": st["end"],
                    "length_m": st["length_m"],
                }
            )

    missions = {
        "1": strips_to_mission(all_strips, float(d1["height_m"]), float(d1["speed_mps"]), origin=origin_ll, own_sector=1, fence=fence_poly, pad=pad_xy),
        "2": strips_to_mission(all_strips, float(d2["height_m"]), float(d2["speed_mps"]), origin=origin_ll, own_sector=2, fence=fence_poly, pad=pad_xy),
        "3": [],
    }

    unsafe_dynamic = (
        _validate_connectors(missions["1"], all_strips, 1, fence_poly, waiting["1"], pad_xy)
        + _validate_connectors(missions["2"], all_strips, 2, fence_poly, waiting["2"], pad_xy)
    )

    strip_wp_index = {
        sid: {
            str(it["strip_number"]): int(it["seq"])
            for it in missions[sid]
            if it.get("role") == "strip_start" and it.get("strip_number") is not None
        }
        for sid in ("1", "2")
    }

    plan = {
        "origin": origin_ll,
        "boundary": _close_ring(list(bnd_poly.exterior.coords)),
        "fence": fence_ring,
        "sectors": {"1": _poly_to_ring(sec1_geom), "2": _poly_to_ring(sec2_geom)},
        "strips": all_strips,
        "waiting": waiting,
        "missions": missions,
        "strip_wp_index": strip_wp_index,
        "unsafe_direct_jumps": unsafe_dynamic,
        "estimate": {
            "angle_deg": float(best_ang),
            "strip_spacing_m": float(spacing_m),
            "total_strips": len(all_strips),
            "sector_strips": {"1": len(strips_1), "2": len(strips_2)},
            "sector_area_m2": {"1": round(float(sec1_geom.area), 2), "2": round(float(sec2_geom.area), 2)},
            "strip_length_m": {
                "1": round(sum(s["length_m"] for s in strips_1), 2),
                "2": round(sum(s["length_m"] for s in strips_2), 2),
            },
            "scout_scan_s": {"1": round(t1_s, 1), "2": round(t2_s, 1)},
            "total_scan_s": round(max(t1_s, t2_s), 1),
            "unseen_area_m2": round(unseen_m2, 2),
            "coverage_pct": round(100.0 * max(0.0, 1.0 - unseen_m2 / bnd_poly.area), 3),
            "complete_coverage": unseen_m2 <= 0.1,
        },
        "settings": settings,
        "drones": drones,
        "version": PLAN_VERSION,
    }
    plan["checksum"] = recompute_checksum(plan)
    return plan
