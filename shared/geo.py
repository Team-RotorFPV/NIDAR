"""Local tangent-plane geometry helpers for RescueSwarm (pure Python, no Shapely required).

Coordinate convention:
- origin: [lat, lon] in decimal degrees (WGS84)
- points: [x, y] in local metres from origin (x = East, y = North)
"""

from __future__ import annotations

import math
from typing import Any, Sequence

_WGS84_A = 6378137.0
_WGS84_F = 1.0 / 298.257223563
_WGS84_E2 = _WGS84_F * (2.0 - _WGS84_F)
_EPS = 1e-9


def _radii_at_lat(lat_deg: float) -> tuple[float, float]:
    """Return (M, N * cos(lat)) in metres per radian at latitude `lat_deg`."""
    lat_rad = math.radians(lat_deg)
    sin_lat = math.sin(lat_rad)
    cos_lat = math.cos(lat_rad)
    denom = math.sqrt(1.0 - _WGS84_E2 * sin_lat * sin_lat)
    m = _WGS84_A * (1.0 - _WGS84_E2) / (denom ** 3)
    n_cos = (_WGS84_A / denom) * cos_lat
    return m, n_cos


def to_metres(lat: float, lon: float, origin: Sequence[float]) -> list[float]:
    """Convert GPS [lat, lon] into local [x, y] metres (East, North) from `origin`."""
    lat0, lon0 = float(origin[0]), float(origin[1])
    m, n_cos = _radii_at_lat(lat0)
    dlat = math.radians(float(lat) - lat0)
    dlon = math.radians(float(lon) - lon0)
    return [float(dlon * n_cos), float(dlat * m)]


def to_gps(x: float, y: float, origin: Sequence[float]) -> list[float]:
    """Convert local [x, y] metres (East, North) back into GPS [lat, lon]."""
    lat0, lon0 = float(origin[0]), float(origin[1])
    m, n_cos = _radii_at_lat(lat0)
    if abs(n_cos) < 1e-12:
        raise ValueError("Cannot convert local East offset at geographic pole")
    lat = lat0 + math.degrees(float(y) / m)
    lon = lon0 + math.degrees(float(x) / n_cos)
    return [float(lat), float(lon)]


def distance(a: Sequence[float], b: Sequence[float]) -> float:
    """Euclidean 2D distance in metres between two [x, y] points."""
    return math.hypot(float(b[0]) - float(a[0]), float(b[1]) - float(a[1]))


def _extract_ring(fence: Any) -> list[tuple[float, float]] | None:
    coords = list(fence.exterior.coords) if hasattr(fence, "exterior") else list(fence)
    pts = [(float(p[0]), float(p[1])) for p in coords]
    if len(pts) >= 2 and pts[0] == pts[-1]:
        pts = pts[:-1]
    if len(pts) < 3:
        return None
    return pts


def polygon_area_m2(ring: Any) -> float:
    """Return polygon area in square metres using the shoelace formula."""
    pts = _extract_ring(ring)
    if pts is None:
        return 0.0
    area2 = 0.0
    n = len(pts)
    for i in range(n):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % n]
        area2 += x1 * y2 - x2 * y1
    return abs(area2) * 0.5


def _on_segment(px: float, py: float, ax: float, ay: float, bx: float, by: float) -> bool:
    seg_len = math.hypot(bx - ax, by - ay)
    if seg_len <= _EPS:
        return math.hypot(px - ax, py - ay) <= _EPS
    cross = (bx - ax) * (py - ay) - (by - ay) * (px - ax)
    if abs(cross) > _EPS * max(1.0, seg_len):
        return False
    return (
        min(ax, bx) - _EPS <= px <= max(ax, bx) + _EPS
        and min(ay, by) - _EPS <= py <= max(ay, by) + _EPS
    )


def _point_in_or_on(px: float, py: float, poly: Sequence[tuple[float, float]]) -> bool:
    n = len(poly)
    inside = False
    for i in range(n):
        ax, ay = poly[i]
        bx, by = poly[(i + 1) % n]
        if _on_segment(px, py, ax, ay, bx, by):
            return True
        if (ay > py) != (by > py):
            x_int = ax + (py - ay) * (bx - ax) / (by - ay)
            if px < x_int:
                inside = not inside
    return inside


def _segment_inside(
    ax: float,
    ay: float,
    bx: float,
    by: float,
    poly: Sequence[tuple[float, float]],
) -> bool:
    if not (_point_in_or_on(ax, ay, poly) and _point_in_or_on(bx, by, poly)):
        return False

    rx, ry = bx - ax, by - ay
    len2 = rx * rx + ry * ry
    if len2 <= _EPS * _EPS:
        return True

    ts = [0.0, 1.0]
    n = len(poly)
    for i in range(n):
        cx, cy = poly[i]
        dx, dy = poly[(i + 1) % n]
        sx, sy = dx - cx, dy - cy
        denom = rx * sy - ry * sx
        if abs(denom) > 1e-12:
            t = ((cx - ax) * sy - (cy - ay) * sx) / denom
            u = ((cx - ax) * ry - (cy - ay) * rx) / denom
            if -_EPS <= t <= 1.0 + _EPS and -_EPS <= u <= 1.0 + _EPS:
                ts.append(min(1.0, max(0.0, t)))
        else:
            for ex, ey in ((cx, cy), (dx, dy)):
                if _on_segment(ex, ey, ax, ay, bx, by):
                    t = ((ex - ax) * rx + (ey - ay) * ry) / len2
                    ts.append(min(1.0, max(0.0, t)))

    ts.sort()
    for t0, t1 in zip(ts, ts[1:]):
        if t1 - t0 <= 1e-9:
            continue
        tm = 0.5 * (t0 + t1)
        if not _point_in_or_on(ax + tm * rx, ay + tm * ry, poly):
            return False
    return True


def is_inside(path: Sequence[Sequence[float]], fence: Any) -> bool:
    """Return True iff the entire `path` (points or polyline) lies inside or on `fence`."""
    if not path:
        return False
    poly = _extract_ring(fence)
    if poly is None or polygon_area_m2(poly) <= 0.0:
        return False

    pts = [(float(p[0]), float(p[1])) for p in path]
    if len(pts) == 1:
        return _point_in_or_on(pts[0][0], pts[0][1], poly)

    for (ax, ay), (bx, by) in zip(pts, pts[1:]):
        if not _segment_inside(ax, ay, bx, by, poly):
            return False
    return True
