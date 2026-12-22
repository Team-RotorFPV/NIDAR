"""The limit test: the timetable of broken links, and the score against the truth."""

from __future__ import annotations

import yaml

from shared.geo import distance, to_gps
from sim.arducopter import HOME, settings
from sim.referee import FAULTS, faults_at, score
from sim.world.hard import CROPS, HOUSES, SURVIVORS

ORIGIN = [float(v) for v in HOME.split(",")[:2]]


def test_links_break_and_come_back():
    calm = yaml.safe_load(FAULTS.read_text(encoding="utf-8"))
    assert faults_at(0, calm) == calm
    assert faults_at(100, calm)["wifi"]["works"] == [True, False, True]
    assert faults_at(140, calm)["wifi"]["works"] == [True, True, True]
    both = faults_at(350, calm)
    assert both["wifi"]["works"][0] is both["lora"]["works"][0] is False
    assert faults_at(550, calm)["wifi"]["loss_pct"] == [40, 40, 40]
    assert calm["wifi"]["works"] == [True, True, True]


def reported(x, y, **more):
    lat, lon = to_gps(x, y, ORIGIN)
    return {"lat": lat, "lon": lon, "status": "Confirmed", "kit": False, **more}


def test_score_pairs_each_person_once():
    truth = {"survivors": [{"x": 0, "y": 50, "case": "a"}, {"x": 6, "y": 50, "case": "b"}, {"x": 90, "y": 90, "case": "c"}],
             "decoys": [{"kind": "goat", "x": 30, "y": 30}]}
    # One position between a and b belongs to the nearer person only
    report = {"survivors": [reported(2, 50, kit=True), reported(31, 30, kit=True), reported(-80, 10)]}
    result = score(report, truth, ORIGIN)
    assert [(p["case"], p["off_m"], p["kit"]) for p in result["found"]] == [("a", 2.0, True)]
    assert result["missed"] == ["b", "c"]
    assert [(p["what"], p["kit"]) for p in result["false"]] == [("goat", True), ("nothing known", False)]


def test_gps_of_every_drone_is_wrong_by_metres_only_in_the_hard_world():
    assert "SIM_GPS_GLITCH_X" not in settings(1)
    lines = dict(line.split() for line in settings(1, hard=True).splitlines())
    wrong = to_gps(1.2, -0.8, ORIGIN)
    assert abs(float(lines["SIM_GPS_GLITCH_X"]) - (wrong[0] - ORIGIN[0])) < 1e-9
    assert abs(float(lines["SIM_GPS_GLITCH_Y"]) - (wrong[1] - ORIGIN[1])) < 1e-9


def test_survivors_can_be_found_and_reached():
    assert len(SURVIVORS) == 10
    for x, y, *_ in SURVIVORS:
        assert -197 <= x <= 197 and -3 <= y <= 241
        assert all(distance((x, y), house[:2]) > 5 for house in HOUSES)
    assert any(x0 < SURVIVORS[4][0] < x1 and y0 < SURVIVORS[4][1] < y1 for x0, x1, y0, y1 in CROPS)
