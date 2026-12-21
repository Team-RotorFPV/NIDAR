"""Independent regression cases for the agreed GCS boundaries."""

import itertools
import json
import math
from pathlib import Path

import pytest
from shapely.geometry import LineString, Polygon
from shapely.ops import unary_union

from gcs.geotag import report_position
from gcs.kml_loader import boundary_to_metres, load_kml
from gcs.mission_control import READY_ITEMS, MissionControl
from gcs.mission_state import MissionState
from gcs.planner import make_plan, recompute_checksum, setup_data
from shared.camera_math import pixel_to_metres
from shared.settings import load_mission_bundle

ORIGIN = [-35.363261, 149.165230]


@pytest.fixture(scope="module")
def reference():
    gps = load_kml(Path(__file__).parent / "data" / "reference.kml")
    return make_plan(boundary_to_metres(gps, ORIGIN), ORIGIN, *load_mission_bundle())


def test_setup_verifiable_from_received_json_alone(reference):
    received = json.loads(json.dumps(setup_data(reference)))
    expected = received.pop("checksum")
    assert recompute_checksum(received) == expected == reference["checksum"]
    received["strips"][0]["end"][0] += 2
    assert recompute_checksum(received) != expected


def test_auto_cannot_fall_through_to_unassigned_work_or_land(reference):
    for scout in ("1", "2"):
        items = reference["missions"][scout]
        gates = [i for i, command in enumerate(items) if command["command"] == 17]
        assert gates == [25, 48]  # home, takeoff, speed, 11 strips, hold, 11 strips, hold
        assert not {20, 21}.intersection(i["command"] for i in items)
        index = reference["strip_wp_index"][scout]
        for strip in reference["strips"]:
            seq = index[str(strip["number"])]
            assert (seq < gates[0]) == (strip["sector"] == int(scout))
            for offset, end in enumerate(("start", "end")):
                item = items[seq + offset]
                assert [item["x"], item["y"]] == pytest.approx(strip[end])
    assert reference["missions"]["3"] == []


def _footprint(strip):
    # Sweep a 1280 x 720 downward-looking Brio at 25 m along the strip.
    # Independent of the planner. Extending the line before a flat-cap buffer
    # models the shorter fore/aft field of view at the corners.
    (x, y), (u, v) = strip["start"], strip["end"]
    k = (25 * 360 / 1324) / math.hypot(u - x, v - y)
    dx, dy = k * (u - x), k * (v - y)
    return LineString([(x - dx, y - dy), (u + dx, v + dy)]).buffer(
        25 * 640 / 1324, cap_style="flat"
    )


def test_seven_inch_can_see_both_sectors_even_at_strip_ends(reference):
    for field in (reference["boundary"], [[-200, -125], [200, -125], [200, 125],
                                          [-200, 125], [-200, -125]]):
        plan = reference if field is reference["boundary"] else make_plan(
            field, ORIGIN, *load_mission_bundle()
        )
        visible = unary_union([_footprint(s) for s in plan["strips"]])
        assert Polygon(field).difference(visible).area < 0.1


def test_no_launch_after_recall_in_the_same_tick(tmp_path):
    state = MissionState(tmp_path)
    assert state.order("1", "launch", now=0)
    assert state.order("1", "return_all", now=0)
    commands = state.release()
    assert [order["type"] for order in commands if order["id"]] == ["return_all"]
    restored = MissionState(tmp_path)
    assert restored.load()
    assert restored.order_status("1", "return_all") == "requested"
    assert restored.drone("1")["armed"] is None


def test_failed_save_cannot_release_an_order(tmp_path, monkeypatch):
    state = MissionState(tmp_path)
    assert state.order("1", "launch", now=100)

    def fail():
        raise OSError("disk full")

    monkeypatch.setattr(state, "save", fail)
    with pytest.raises(OSError, match="disk full"):
        state.release()


def test_mission_duration_is_fixed_after_disarm(tmp_path):
    state = MissionState(tmp_path)
    state.update({"started_at": 1000, "ended_at": 2000, "stage": "Done"})
    assert state.elapsed(2500) == 1000


CAMERA = load_mission_bundle()[1]["2"]["camera"]


@pytest.mark.parametrize("x,y", [(-1, 25), (1280, 200), (400, 720), (640, math.nan)])
def test_impossible_pixels_never_become_targets(x, y):
    with pytest.raises(ValueError):
        pixel_to_metres(x, y, 25, (0, 0), CAMERA)


def test_report_rotation_and_tilt():
    report = dict(px=640, py=360, height=25, roll=5, pitch=0, heading=90, x=52, y=33)
    # Facing east and rolled right, the nadir camera sees north of the drone.
    assert report_position(report, CAMERA) == pytest.approx([52, 33 + 25 * math.tan(math.radians(5))])
    report.update(roll=0, pitch=0, px=800, py=280)
    assert report_position(report, CAMERA) == pytest.approx([52 + 80*25/1324, 33 - 160*25/1324])


def test_dispatcher_agrees_with_exhaustive_five_kit_route(tmp_path, reference):
    control = MissionControl(tmp_path)
    control.state.update({"plan": reference})
    points = [(3*i-105, 31+(i*47)%173) for i in range(10)]
    targets = [dict(id=str(i), x=x, y=y) for i, (x, y) in enumerate(points)]
    start = (21, 55)
    waiting = reference["waiting"]["3"]
    expected = min(
        math.dist(start, p[0]) + sum(map(math.dist, p, p[1:])) + math.dist(p[-1], waiting)
        for p in itertools.permutations(points, 5)
    )
    distance, route = control.dispatcher.best_route(start, targets, 5)
    control.log.close()
    assert len({s["id"] for s in route}) == 5
    assert distance == pytest.approx(expected)


def test_real_plan_to_recall_and_disarmed_report(tmp_path, reference):
    control = MissionControl(tmp_path)
    now = 1700000000
    orders = []

    def send(kind, drone=None, **fields):
        nonlocal now
        now += 0.01
        event = dict(type=kind, **fields)
        if drone:
            event["drone"] = drone
        for command in control.handle(event, now):
            if command["id"]:
                orders.append((command["drone"], command["type"]))

    def status(drone, **fields):
        send("status", drone, link="wifi", two_way=True, **fields)

    send("plan", plan=reference)
    for d in "123":
        send("verified", d, checksum=reference["checksum"], fence=True, mission=True, setup=True)
        send("checks", d, items=dict.fromkeys(READY_ITEMS, True))
        send("video", d)
        for link in ("wifi", "lora"):
            send("status", d, link=link, two_way=True, x=0, y=0, height=0, armed=False,
                 mode="STABILIZE", state="Ready", battery=100, plan_number=0, list_number=0,
                 kits=5 if d == "3" else None, pilot=False)
    assert control.stage == "Ready"
    send("start")
    status("1", plan_number=1)
    status("2", plan_number=1)
    assert orders[-1] == ("1", "launch")
    for d, x, height, strip in [("1", 9, 30, 1), ("2", -9, 25, 12)]:
        assert orders[-1] == (d, "launch")
        status(d, state="Searching", mode="AUTO", armed=True, x=x, y=24, height=height, strip=strip)
        now += 2.1
        status(d)
    send("person", "1", id="1-01", time=now, confidence=0.87, x=60, y=150,
         height=30, heading=0, roll=0, pitch=0, px=640, py=360)
    assert ("3", "launch") not in orders
    now += 3.1
    status("3")
    # Missing picture never auto-confirms.
    assert control.state["survivors"]["1-01"]["status"] == "Doubtful"
    assert ("3", "launch") not in orders
    send("picture", report="1-01", path="1-01.jpg", time=now - 3.1)
    send("picture_result", report="1-01", person=True, time=now - 3.1)
    # A confirmed target cannot override expired preflight data at the pad.
    assert ("3", "launch") not in orders
    send("checks", "3", items=dict.fromkeys(READY_ITEMS, True))
    send("video", "3")
    send("status", "3", link="lora", two_way=True, battery=9)
    assert ("3", "launch") not in orders
    status("3", battery=100)
    assert ("3", "launch") in orders
    status("3", state="Flying", mode="GUIDED", height=20, x=8, y=26, kits=5, armed=True)
    now += 2.1
    status("3", target="1-01", list_number=1)
    status("3", state="Delivering")
    send("delivery", "3", survivor="1-01", result="delivered", x=60, y=150, kits_left=4)
    send("return_all")
    assert control.stage == "Finishing"
    for d in "312":
        x, y = reference["waiting"][d]
        status(d, state="WaitingToLand", strip=None, target=None,
               x=x, y=y, mode="GUIDED", battery={"1": 74, "2": 60, "3": 77}[d])
    for rank, d in enumerate("321", 1):
        assert orders[-1] == (d, "land")
        assert sum(op == "land" for _, op in orders) == rank
        status(d, state="Landing", mode="RTL")
        status(d, state="Landed", armed=False, height=0, x=0, y=0)
        now += 2.1
        status(d, state="Landed", armed=False, height=0, x=0, y=0)
    control.log.close()
    assert control.stage == "Done" and control.pad.status == "Free"
    assert control.survivors.delivered() == 1
    assert json.loads((tmp_path / "report.json").read_text(encoding="utf-8"))
