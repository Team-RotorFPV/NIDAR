"""KML boundary loader and validator for RescueSwarm."""

from __future__ import annotations

import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

from shapely.geometry import Point, Polygon

from shared.geo import distance, to_metres


def _local_tag(tag: str) -> str:
    return tag.rsplit("}", 1)[-1]


def _find_polygon_coordinates(root: ET.Element) -> str:
    """Extract the single outer LinearRing coordinates from a KML tree, rejecting ambiguity/holes."""
    polygons = [elem for elem in root.iter() if _local_tag(elem.tag) == "Polygon"]
    if len(polygons) != 1:
        raise ValueError(f"Ambiguous KML: expected exactly 1 <Polygon>, found {len(polygons)}")
    poly = polygons[0]

    inner = [elem for elem in poly.iter() if _local_tag(elem.tag) == "innerBoundaryIs"]
    if inner:
        raise ValueError("KML polygon with holes (<innerBoundaryIs>) is not supported")

    outers = [elem for elem in poly.iter() if _local_tag(elem.tag) == "outerBoundaryIs"]
    if len(outers) != 1:
        raise ValueError(f"Expected exactly 1 <outerBoundaryIs>, found {len(outers)}")

    rings = [elem for elem in outers[0].iter() if _local_tag(elem.tag) == "LinearRing"]
    if len(rings) != 1:
        raise ValueError(f"Expected exactly 1 <LinearRing> in <outerBoundaryIs>, found {len(rings)}")

    coords = [elem for elem in rings[0].iter() if _local_tag(elem.tag) == "coordinates" and elem.text]
    if len(coords) != 1 or not coords[0].text:
        raise ValueError("Expected exactly 1 non-empty <coordinates> in <LinearRing>")
    return coords[0].text


def load_kml(file: str | Path) -> list[list[float]]:
    """Parse a single-polygon KML outer boundary into [[lat, lon], ...] pairs."""
    path = Path(file)
    if not path.is_file():
        raise FileNotFoundError(f"KML file not found: {path}")

    tree = ET.parse(path)
    coord_text = _find_polygon_coordinates(tree.getroot())

    points: list[list[float]] = []
    for token in coord_text.strip().split():
        parts = token.split(",")
        if len(parts) < 2:
            raise ValueError(f"Malformed KML coordinate tuple: {token!r}")
        lon, lat = float(parts[0]), float(parts[1])
        if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
            raise ValueError(f"KML coordinate out of WGS84 bounds: lat={lat}, lon={lon}")
        points.append([lat, lon])

    if len(points) < 3:
        raise ValueError(f"KML boundary must have at least 3 points, got {len(points)}")
    return points


def boundary_to_metres(
    boundary_gps: Sequence[Sequence[float]],
    origin: Sequence[float],
) -> list[list[float]]:
    """Convert a GPS [[lat, lon], ...] boundary ring to local [x, y] metres."""
    return [to_gps_pt for to_gps_pt in (to_metres(pt[0], pt[1], origin) for pt in boundary_gps)]


@dataclass(frozen=True)
class BoundaryCheck:
    """Result of validating a mission boundary."""

    ok: bool
    reason: str
    area_ha: float
    issues: list[str]

    def __bool__(self) -> bool:
        return self.ok


def check_boundary(boundary: Sequence[Sequence[float]], fence_margin_m: float) -> BoundaryCheck:
    """Validate a boundary in metres from the pad: closed, valid, and the pad inside its fence. Any size is allowed."""
    issues: list[str] = []
    if len(boundary) < 4:
        return BoundaryCheck(
            ok=False,
            reason="Boundary must be a closed ring with at least 4 points",
            area_ha=0.0,
            issues=["Boundary has fewer than 4 points"],
        )

    if distance(boundary[0], boundary[-1]) > 0.5:
        issues.append("Boundary ring is not closed (first and last point differ)")

    poly = Polygon(boundary)
    if not poly.is_valid or poly.area <= 0.0:
        issues.append("Boundary is not a valid non-self-intersecting polygon")
        return BoundaryCheck(ok=False, reason="; ".join(issues), area_ha=0.0, issues=issues)

    area_ha = float(poly.area) / 10000.0

    pad_pt = Point(0.0, 0.0)
    if not poly.contains(pad_pt):
        issues.append("Pad is not inside the boundary")
    elif fence_margin_m > 0.0:
        fence_poly = poly.buffer(-fence_margin_m, join_style="mitre", mitre_limit=2.0)
        if fence_poly.is_empty or not fence_poly.contains(pad_pt):
            issues.append(
                f"Pad is too close to the boundary edge (< {fence_margin_m:.1f} m fence margin)"
            )

    ok = len(issues) == 0
    return BoundaryCheck(ok=ok, reason="OK" if ok else "; ".join(issues), area_ha=area_ha, issues=issues)
