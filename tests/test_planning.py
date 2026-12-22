"""Tests for shared.geo, shared.settings, gcs.kml_loader, and gcs.planner."""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import pytest
from shapely.geometry import Polygon

from gcs.kml_loader import boundary_to_metres, check_boundary, load_kml
from gcs.planner import (
    MAV_CMD_DO_CHANGE_SPEED,
    MAV_CMD_NAV_LOITER_UNLIM,
    MAV_CMD_NAV_TAKEOFF,
    MAV_CMD_NAV_WAYPOINT,
    MAV_FRAME_GLOBAL,
    MAV_FRAME_GLOBAL_RELATIVE_ALT,
    make_geofence,
    make_plan,
    make_waiting_points,
    recompute_checksum,
    safe_route,
    setup_data,
)
from shared.geo import distance, is_inside, to_gps, to_metres
from shared.settings import load_mission_bundle, load_settings

ORIGIN = [12.9716, 79.1586]
REF_BOUNDARY_XY = [
    [-200.0, -6.0],
    [200.0, -6.0],
    [200.0, 244.0],
    [-200.0, 244.0],
    [-200.0, -6.0],
]
REF_KML = Path(__file__).resolve().parent / "data" / "reference.kml"
REF_KML_ORIGIN = [-35.363261, 149.165230]


def _rotate_ring(ring, deg: float):
    rad = math.radians(deg)
    c, s = math.cos(rad), math.sin(rad)
    return [[x * c - y * s, x * s + y * c] for x, y in ring]


def test_shared_geo_imports_without_shapely(monkeypatch):
    monkeypatch.setitem(sys.modules, "shapely", None)
    monkeypatch.setitem(sys.modules, "shapely.geometry", None)
    import importlib
    import shared.geo as geo_mod

    reloaded = importlib.reload(geo_mod)
    u_fence = [[-100, 0], [100, 0], [100, 140], [40, 140], [40, 40], [-40, 40], [-40, 140], [-100, 140], [-100, 0]]
    assert reloaded.is_inside([[-70, 100]], u_fence)
    assert not reloaded.is_inside([[-70, 100], [70, 100]], u_fence)
    assert reloaded.is_inside([[-70, 100], [-70, 20], [70, 20], [70, 100]], u_fence)


def test_geo_roundtrip_and_distance():
    for x, y in ([0.0, 0.0], [185.5, 210.25], [-140.0, -5.5], [12.34, -98.76]):
        lat, lon = to_gps(x, y, ORIGIN)
        rx, ry = to_metres(lat, lon, ORIGIN)
        assert rx == pytest.approx(x, abs=1e-6)
        assert ry == pytest.approx(y, abs=1e-6)

    lat_e, lon_e = to_gps(100.0, 0.0, ORIGIN)
    assert lon_e > ORIGIN[1] and lat_e == pytest.approx(ORIGIN[0], abs=1e-9)
    lat_n, lon_n = to_gps(0.0, 100.0, ORIGIN)
    assert lat_n > ORIGIN[0] and lon_n == pytest.approx(ORIGIN[1], abs=1e-9)
    assert distance([0, 0], [3, 4]) == pytest.approx(5.0)


def test_settings_load_real_configs():
    settings, drones = load_mission_bundle()
    assert settings["strip_spacing_m"] == 19
    assert set(drones.keys()) == {"1", "2", "3"}
    assert load_settings(Path(__file__).resolve().parent.parent / "config" / "mission.yaml") == settings


def test_reference_kml_and_checksum_roundtrip():
    settings, drones = load_mission_bundle()
    bnd_gps = load_kml(REF_KML)
    bnd_xy = boundary_to_metres(bnd_gps, REF_KML_ORIGIN)
    chk = check_boundary(bnd_xy, settings["fence_margin_m"])
    assert chk, chk.reason
    assert chk.area_ha == pytest.approx(10.0, rel=0.02)
    plan = make_plan(bnd_xy, REF_KML_ORIGIN, settings, drones)
    sd = setup_data(plan)

    # Checksum must match across plan, setup_data, and JSON round-trip!
    assert plan["checksum"] == sd["checksum"]
    assert plan["checksum"] == recompute_checksum(plan)
    assert plan["checksum"] == recompute_checksum(sd)
    assert plan["checksum"] == recompute_checksum(json.loads(json.dumps(plan)))
    assert plan["checksum"] == recompute_checksum(json.loads(json.dumps(sd)))
    assert all(isinstance(k, str) for sid in ("1", "2") for k in plan["strip_wp_index"][sid])


def test_kml_loader_rejects_ambiguous_holes_and_bad_area(tmp_path: Path):
    gps_ring = [to_gps(x, y, ORIGIN) for x, y in REF_BOUNDARY_XY]
    coords_str = " ".join(f"{lon:.8f},{lat:.8f},0" for lat, lon in gps_ring)

    # Ambiguous two polygons
    two_poly = tmp_path / "two.kml"
    two_poly.write_text(
        f"""<kml xmlns="http://www.opengis.net/kml/2.2"><Document>
        <Placemark><Polygon><outerBoundaryIs><LinearRing><coordinates>{coords_str}</coordinates></LinearRing></outerBoundaryIs></Polygon></Placemark>
        <Placemark><Polygon><outerBoundaryIs><LinearRing><coordinates>{coords_str}</coordinates></LinearRing></outerBoundaryIs></Polygon></Placemark>
        </Document></kml>""",
        encoding="utf-8",
    )
    with pytest.raises(ValueError, match="Ambiguous"):
        load_kml(two_poly)

    # Polygon with hole
    hole_kml = tmp_path / "hole.kml"
    hole_kml.write_text(
        f"""<kml xmlns="http://www.opengis.net/kml/2.2"><Placemark><Polygon>
        <outerBoundaryIs><LinearRing><coordinates>{coords_str}</coordinates></LinearRing></outerBoundaryIs>
        <innerBoundaryIs><LinearRing><coordinates>{coords_str}</coordinates></LinearRing></innerBoundaryIs>
        </Polygon></Placemark></kml>""",
        encoding="utf-8",
    )
    with pytest.raises(ValueError, match="holes"):
        load_kml(hole_kml)

    assert not check_boundary(REF_BOUNDARY_XY[:-1], 3)


@pytest.mark.parametrize("width,depth", [(60, 50), (100, 100), (150, 80), (600, 400)])
def test_a_field_of_any_size_gets_a_complete_plan(width, depth):
    settings, drones = load_mission_bundle()
    w, d = width / 2, depth
    plan = make_plan([[-w, -6], [w, -6], [w, d - 6], [-w, d - 6], [-w, -6]], ORIGIN, settings, drones)
    assert plan["estimate"]["complete_coverage"] and not plan["unsafe_direct_jumps"]
    for d1, p1 in plan["waiting"].items():
        assert distance(p1, [0, 0]) >= settings["pad_clear_m"] - 1e-6
        assert all(distance(p1, p2) > 10 for d2, p2 in plan["waiting"].items() if d1 != d2)


@pytest.mark.parametrize("name", ["strip_spacing_m", "fence_margin_m", "turn_s", "pad_clear_m"])
def test_a_missing_setting_is_an_error_and_never_a_guess(name):
    settings, drones = load_mission_bundle()
    del settings[name]
    with pytest.raises(KeyError, match=name):
        make_plan(REF_BOUNDARY_XY, ORIGIN, settings, drones)


def test_make_plan_reference_arena_gates_and_orientation():
    settings, drones = load_mission_bundle()
    plan = make_plan(REF_BOUNDARY_XY, ORIGIN, settings, drones)

    fence = plan["fence"]
    assert is_inside([[0.0, 0.0]], fence)
    assert Polygon(fence).area == pytest.approx(394.0 * 244.0, rel=1e-3)
    assert Polygon(plan["sectors"]["1"]).area == pytest.approx(50000.0, rel=0.01)
    assert Polygon(plan["sectors"]["2"]).area == pytest.approx(50000.0, rel=0.01)
    assert plan["estimate"]["angle_deg"] == pytest.approx(90.0, abs=0.5)

    strips = plan["strips"]
    assert len(strips) == 22
    strip_by_num = {s["number"]: s for s in strips}
    for s in strips:
        assert is_inside([s["start"], s["end"]], fence)
        assert min(s["start"][1], s["end"][1]) == pytest.approx(-1.0, abs=0.1)
        assert max(s["start"][1], s["end"][1]) == pytest.approx(239.0, abs=0.1)

    for wp in plan["waiting"].values():
        assert is_inside([[0.0, 0.0], wp], fence)
        assert distance([0.0, 0.0], wp) >= 15.0

    assert plan["missions"]["3"] == []
    for sid, own_sec in (("1", 1), ("2", 2)):
        m = plan["missions"][sid]
        assert m[0]["role"] == "home" and m[0]["frame"] == MAV_FRAME_GLOBAL
        assert m[1]["command"] == MAV_CMD_NAV_TAKEOFF and m[1]["frame"] == MAV_FRAME_GLOBAL_RELATIVE_ALT
        assert m[2]["command"] == MAV_CMD_DO_CHANGE_SPEED and m[2]["frame"] == MAV_FRAME_GLOBAL
        # Indefinite NAV_LOITER_UNLIM gates after own strips and at final helper strip; NO RTL
        gates = [it for it in m if it["command"] == MAV_CMD_NAV_LOITER_UNLIM]
        assert [g["role"] for g in gates] == ["hover_gate", "end_gate"]
        assert all(it["command"] != 20 for it in m)

        # Helper strips preserve canonical plan["strips"] orientation (lat/lon match strip["start"])
        for it in m:
            if it.get("role") == "strip_start":
                st = strip_by_num[it["strip_number"]]
                assert [it["x"], it["y"]] == pytest.approx(st["start"], abs=1e-6)
                exp_lat, exp_lon = to_gps(st["start"][0], st["start"][1], ORIGIN)
                assert it["lat"] == pytest.approx(exp_lat, abs=1e-9)
                assert it["lon"] == pytest.approx(exp_lon, abs=1e-9)

        hover_idx = next(i for i, it in enumerate(m) if it["role"] == "hover_gate")
        own_nums = {it["strip_number"] for it in m[:hover_idx] if it["role"] == "strip_start"}
        help_nums = {it["strip_number"] for it in m[hover_idx + 1 :] if it["role"] == "strip_start"}
        assert own_nums == {s["number"] for s in strips if s["sector"] == own_sec}
        assert help_nums == {s["number"] for s in strips if s["sector"] != own_sec}


def test_angle_optimization_rotated_arena():
    settings, drones = load_mission_bundle()
    rotated = _rotate_ring(REF_BOUNDARY_XY, 37.0)
    plan = make_plan(rotated, ORIGIN, settings, drones)
    diff = min(abs(plan["estimate"]["angle_deg"] - 127.0), 180.0 - abs(plan["estimate"]["angle_deg"] - 127.0))
    assert diff < 5.0
    assert plan["estimate"]["unseen_area_m2"] == pytest.approx(0.0, abs=0.1)
    assert plan["estimate"]["complete_coverage"] is True


def test_centered_rectangle_and_trapezoid_swept_coverage():
    settings, drones = load_mission_bundle()

    # Centered 400 x 250 m rectangle at 0 deg and rotated 37 deg -> 100% covered (0 m^2 unseen)
    centered = [[-200.0, -125.0], [200.0, -125.0], [200.0, 125.0], [-200.0, 125.0], [-200.0, -125.0]]
    for poly in (centered, _rotate_ring(centered, 37.0)):
        plan = make_plan(poly, ORIGIN, settings, drones)
        assert plan["estimate"]["unseen_area_m2"] == pytest.approx(0.0, abs=0.1)
        assert plan["estimate"]["complete_coverage"] is True

    # Slanted trapezoid 10 ha -> picks angle minimizing residual and reports exact residual honestly
    trapezoid = [[-230.0, -6.0], [230.0, -6.0], [170.0, 244.0], [-170.0, 244.0], [-230.0, -6.0]]
    trap_plan = make_plan(trapezoid, ORIGIN, settings, drones)
    assert trap_plan["estimate"]["angle_deg"] == pytest.approx(0.0, abs=0.5)
    assert trap_plan["estimate"]["unseen_area_m2"] < 5.0
    assert trap_plan["estimate"]["coverage_pct"] > 99.99
    if trap_plan["estimate"]["unseen_area_m2"] > 0.1:
        assert trap_plan["estimate"]["complete_coverage"] is False


def test_coverage_uses_minimum_scout_height():
    settings, drones = load_mission_bundle()
    # Lowering 7-inch to 20 m on trapezoid increases residual vs 25 m (smaller ahead/back footprint)
    trapezoid = [[-230.0, -6.0], [230.0, -6.0], [170.0, 244.0], [-170.0, 244.0], [-230.0, -6.0]]
    plan_25 = make_plan(trapezoid, ORIGIN, settings, drones)
    d_20 = {k: dict(v) for k, v in drones.items()}
    d_20["2"]["height_m"] = 20
    plan_20 = make_plan(trapezoid, ORIGIN, settings, d_20)
    assert plan_20["estimate"]["unseen_area_m2"] > plan_25["estimate"]["unseen_area_m2"]

    # Lowering either scout to 18 m with 19 m spacing leaves strip gaps -> never falsely claims complete coverage
    for scout_id in ("2", "1"):
        d_low = {k: dict(v) for k, v in drones.items()}
        d_low[scout_id]["height_m"] = 18
        plan_low = make_plan(REF_BOUNDARY_XY, ORIGIN, settings, d_low)
        assert plan_low["estimate"]["unseen_area_m2"] > 1000.0
        assert plan_low["estimate"]["complete_coverage"] is False


def test_concave_u_arena_clips_strips_routes_transits_and_reports_dynamic():
    settings, drones = load_mission_bundle()
    u_shifted = [
        [x, y - 20.0]
        for x, y in (
            [-200.0, 0.0], [200.0, 0.0], [200.0, 320.0], [80.0, 320.0],
            [80.0, 120.0], [-80.0, 120.0], [-80.0, 320.0], [-200.0, 320.0], [-200.0, 0.0],
        )
    ]
    plan = make_plan(u_shifted, ORIGIN, settings, drones)
    fence = plan["fence"]
    for s in plan["strips"]:
        assert is_inside([s["start"], s["end"]], fence)
    nav_cmds = {MAV_CMD_NAV_WAYPOINT, MAV_CMD_NAV_TAKEOFF, MAV_CMD_NAV_LOITER_UNLIM}
    for sid in ("1", "2"):
        pts = [[it["x"], it["y"]] for it in plan["missions"][sid] if it["command"] in nav_cmds]
        assert is_inside(pts, fence)
        for a, b in zip(pts, pts[1:]):
            assert is_inside([a, b], fence)
    assert len(plan["unsafe_direct_jumps"]) > 0
    route = safe_route([-140.0, 250.0], [140.0, 250.0], fence)
    assert len(route) > 2 and is_inside(route, fence)


def test_unsafe_and_open_inputs_rejected():
    settings, drones = load_mission_bundle()
    # Check_boundary validation also runs inside make_plan for direct input
    with pytest.raises(ValueError, match="closed"):
        make_plan(REF_BOUNDARY_XY[:-1], ORIGIN, settings, drones)
    with pytest.raises(ValueError, match="15"):  # no room for three drones to wait 15 m from the pad
        tiny = [[-12.0, -12.0], [12.0, -12.0], [12.0, 12.0], [-12.0, 12.0], [-12.0, -12.0]]
        make_plan(tiny, ORIGIN, settings, drones)

    narrow = [
        [-100, -10], [-10, -10], [-10, -2], [10, -2], [10, -10], [100, -10],
        [100, 100], [10, 100], [10, 2], [-10, 2], [-10, 100], [-100, 100], [-100, -10],
    ]
    with pytest.raises(ValueError):
        make_geofence(narrow, margin_m=3.0)
    with pytest.raises(ValueError, match="Pad is not inside the boundary"):
        make_plan([[10, 10], [100, 10], [100, 100], [10, 100], [10, 10]], ORIGIN, settings, drones)
    # Waiting points must never shrink below 15 m (max radius inside [-10, 10] square is ~14.1 m)
    small_fence = [[-10, -10], [10, -10], [10, 10], [-10, 10], [-10, -10]]
    with pytest.raises(ValueError, match="15"):
        make_waiting_points(small_fence, pad=(0, 0), radius_m=20.0, min_radius_m=15.0, drone_ids="123")
