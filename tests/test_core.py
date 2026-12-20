"""Rules of the mission core, one at a time, with injected times and no simulated flying."""

import itertools
import json
import math

import pytest

from gcs.mission_control import READY_ITEMS, MissionControl
from gcs.mission_state import MissionState, new_launch
from gcs.survivors import check_image
from shared.camera_math import pixel_to_metres
from shared.geo import distance, is_inside
from shared.logger import Logger
from shared.settings import load_mission_bundle

T0 = 1_800_000_000.0  # starts a minute that belongs to the X8
SQUARE = [[-200, -6], [200, -6], [200, 244], [-200, 244], [-200, -6]]
FENCE = [[-197, -3], [197, -3], [197, 241], [-197, 241], [-197, -3]]


def make_plan(fence=FENCE, boundary=SQUARE):
    settings, drones = load_mission_bundle()
    strips = []
    for sector, side in ((1, 1), (2, -1)):
        for i in range(4):
            x, ends = side * (10 + 19 * i), (0, 200) if i % 2 == 0 else (200, 0)
            strips.append({"number": len(strips) + 1, "sector": sector, "start": [x, ends[0]], "end": [x, ends[1]]})
    return {
        "origin": [-35.363261, 149.165230], "boundary": boundary, "fence": fence, "sectors": {}, "strips": strips,
        "waiting": {"1": [20, 0], "2": [-20, 0], "3": [0, 20]}, "missions": {"1": [], "2": [], "3": []},
        "settings": settings, "drones": drones, "version": 1, "checksum": "abc",
    }


class Rig:
    """MissionControl with short ways to say what a drone reports. Nothing is confirmed by itself."""

    def __init__(self, folder, plan=None):
        self.c, self.now, self.sent = MissionControl(folder), T0, []
        self.send("plan", plan=plan or make_plan())

    @property
    def state(self):
        return self.c.state

    def keep(self, commands):
        self.sent += commands
        return commands

    def send(self, kind, **fields):
        return self.keep(self.c.handle({"type": kind, **fields}, self.now))

    def status(self, d, link="wifi", two_way=True, **fields):
        base = {"pilot": False, "error": None, "battery": 100, "health": {}}
        return self.send("status", drone=d, link=link, two_way=two_way, **{**base, **fields})

    def ready(self, d, **fields):
        """Everything the ready check needs from one drone."""
        kits = {"kits": 5} if d == "3" else {}
        for link in ("lora", "wifi"):
            self.status(d, link, **{"state": "Ready", "armed": False, "x": 0, "y": 0, "height": 0, **kits, **fields})
        self.send("video", drone=d)
        self.send("checks", drone=d, items={name: True for name in READY_ITEMS})
        self.send("verified", drone=d, checksum="abc", fence=True, mission=True, setup=True)

    def wait(self, seconds, *drones, step=0.5):
        """Let time pass. The given drones keep repeating their last status."""
        for _ in range(int(seconds / step)):
            self.now += step
            for d, fields in drones:
                if fields["state"] == "Ready":
                    self.ready(d, **fields)
                else:
                    self.status(d, **fields)
            self.keep(self.c.tick(self.now))

    def confirm(self, d, kind):
        order = self.last(kind, d)
        self.send("confirmed", drone=d, id=order["id"])
        return order

    def last(self, kind, d=None):
        return next((c for c in reversed(self.sent) if c["type"] == kind and d in (None, c["drone"])), None)

    def started(self, *drones):
        for d in drones or ("1", "2", "3"):
            self.ready(d)
        self.send("start")
        assert self.c.stage == "Running"
        return self

    def in_air(self, d, **fields):
        """Skip the launch: this drone is clear of the pad and said so."""
        cfg = self.state.config(d)
        launch = {**new_launch(), "state": "Clear", "since": self.now, "sent_at": self.now, "armed_seen": True}
        self.state.set_drone(d, launch=launch, armed=True, armed_at=self.now - 10)
        self.status(d, **{"state": "Searching" if d != "3" else "Hovering", "armed": True, "x": 50, "y": 50,
                          "height": cfg["height_m"], "mode": "GUIDED", **fields})

    def survivor(self, sid, at, status="Confirmed", **fields):
        self.c.survivors._create(sid, list(at), self.now - 60, status, "1")
        self.state.update({"survivors": {sid: fields}})

    def job(self, sid):
        return self.state["survivors"][sid]["job"]


@pytest.fixture
def rig(tmp_path):
    return Rig(tmp_path)


def air(state, d="3", **fields):
    heights = {"1": 30, "2": 25, "3": 20}
    return d, {"state": state, "armed": True, "x": 50, "y": 50, "height": heights[d], "mode": "GUIDED", **fields}


# Camera and log

CAMERA = load_mission_bundle()[1]["2"]["camera"]


@pytest.mark.parametrize("roll,pitch,right,ahead", [(0, 0, 0, 0), (5, 0, -2.187, 0), (0, 5, 0, 2.187)])
def test_five_degrees_of_tilt_is_two_metres(roll, pitch, right, ahead):
    assert pixel_to_metres(640, 360, 25, (roll, pitch), CAMERA) == pytest.approx((right, ahead), abs=1e-3)


def test_metres_per_pixel_at_25_m():
    right, ahead = pixel_to_metres(741, 259, 25, (0, 0), CAMERA)
    assert (right, ahead) == pytest.approx((101 * 25 / CAMERA["focal_px"], 101 * 25 / CAMERA["focal_px"]))


def test_logger_appends_lines(tmp_path):
    for text in ("a", "b"):
        log = Logger(tmp_path)
        log.write(1.0, "event", {"text": text})
        log.close()
    lines = [json.loads(line) for line in (tmp_path / "log.jsonl").read_text().splitlines()]
    assert [line["data"]["text"] for line in lines] == ["a", "b"]


# State and orders


def test_state_survives_a_restart_unchanged(rig, tmp_path):
    rig.started()
    rig.survivor("1-01", [30, 60])
    rig.state.save()
    again = MissionControl(tmp_path)
    assert again.restored and again.state.data == json.loads(json.dumps(rig.state.data))


def test_crash_while_saving_keeps_the_old_file(tmp_path, monkeypatch):
    state = MissionState(tmp_path)
    state.save()
    state.update({"stage": "Running"})
    monkeypatch.setattr("os.replace", lambda *a: (_ for _ in ()).throw(OSError("power cut")))
    with pytest.raises(OSError):
        state.save()
    other = MissionState(tmp_path)
    assert other.load() and other["stage"] == "Setup"


def test_requested_confirmed_and_observed_are_separate(rig):
    rig.started("1")
    rig.confirm("1", "strip_list")
    assert rig.state.order_status("1", "strip_list") == "confirmed"
    assert not rig.c.strips.settled("1")  # only its status settles it
    assert rig.last("launch") is None
    rig.status("1", state="Ready", armed=False, plan_number=1)
    assert rig.c.strips.settled("1")
    assert rig.state.order_status("1", "launch") == "requested"
    rig.confirm("1", "launch")
    assert rig.state.drone("1")["armed"] is None and rig.state.drone("1")["launch"]["state"] == "Sent"


def test_refused_order_is_not_repeated_at_once(tmp_path):
    state = MissionState(tmp_path)
    state.order("1", "go_wait", 100)
    number = state.release()[0]["id"]
    assert state.answer("1", number, "refused", 101) == "go_wait"
    assert not state.order("1", "go_wait", 105)
    assert state.order("1", "go_wait", 112)


def test_broken_events_change_nothing_and_do_not_stop_the_mission(rig):
    rig.started("1")
    before = json.dumps(rig.state["drones"])
    rig.send("status", drone="1", link="wifi", two_way=True, x=math.nan)
    rig.send("status", drone="9", link="wifi", two_way=True)
    rig.send("no_such_event")
    assert json.dumps(rig.state["drones"]) == before
    assert rig.c.stage == "Running" and "ignored" in rig.state["messages"][-1]["text"]


# Ready check and stages


def test_stages_before_start(rig):
    assert rig.c.stage == "Planned"
    rig.status("1", state="Ready", armed=False)
    assert rig.c.stage == "Planned"
    rig.ready("1")
    assert rig.c.stage == "Ready"
    rig.wait(6)  # everything it said is old now
    assert rig.c.stage == "Uploaded"
    rig.send("start")
    assert rig.c.stage == "Uploaded" and not rig.state["strips"]
    rig.send("plan", plan=make_plan())
    assert rig.c.stage == "Planned"


def test_one_unverified_drone_holds_back_uploaded(rig):
    rig.status("2", state="Ready", armed=False)
    rig.ready("1")
    assert rig.c.stage == "Planned"
    rig.ready("2")
    assert rig.c.stage == "Ready"


@pytest.mark.parametrize("name", READY_ITEMS)
def test_check_that_was_not_reported_is_not_ready(rig, name):
    rig.ready("1")
    rig.send("checks", drone="1", items={n: True for n in READY_ITEMS if n != name})
    assert rig.c.ready_check("1", rig.now) == [f"check failed: {name}"]


def test_drone_that_does_not_hear_us_is_not_ready(rig):
    for link in ("lora", "wifi"):
        rig.status("1", link, two_way=False, state="Ready", armed=False)
    problems = rig.c.ready_check("1", rig.now)
    assert "no contact" in problems and "no answer over lora" in problems


def test_x8_needs_all_kits(rig):
    rig.ready("3", kits=4)
    assert "4 kits loaded" in rig.c.ready_check("3", rig.now)


# Launch


def launched(rig, d="1"):
    rig.started(d)
    rig.status(d, state="Ready", armed=False, plan_number=1)
    assert rig.state.drone(d)["launch"]["state"] == "Sent"
    return rig


def test_second_scout_waits_until_the_first_is_clear(rig):
    first, second = "1", "2"
    rig.started("1", "2")
    rig.status("2", state="Ready", armed=False, plan_number=1)
    assert rig.last("launch") is None  # it does not overtake the 9-inch scout
    rig.status("1", state="Ready", armed=False, plan_number=1)
    assert rig.last("launch")["drone"] == "1"
    ready = (second, {"state": "Ready", "armed": False, "plan_number": 1})
    rig.wait(12, air("TakingOff", first, x=0, y=0, height=12), ready)
    assert rig.last("launch", second) is None and rig.c.pad.status == "Launching"
    rig.wait(1, air("Searching", first, x=0, y=14), ready)
    assert rig.last("launch", second) is None
    rig.wait(1, air("Searching", first, x=0, y=16), ready)
    assert rig.last("launch", second)


def test_ready_check_counts_at_the_moment_of_every_launch(rig):
    rig.started("1", "2")
    rig.state.set_launch("1", state="NotLaunched")  # it is the turn of 2 now, but it got worse since Start
    bad = {"state": "Ready", "armed": False, "plan_number": 1, "battery": 9}
    for _ in range(8):
        rig.now += 1
        rig.status("2", "lora", **bad)
        rig.send("checks", drone="2", items={name: False for name in READY_ITEMS})
    assert rig.last("launch", "2") is None
    rig.now += 3
    rig.status("2", "lora", **bad)
    assert rig.state.drone("2")["launch"]["state"] == "NotLaunched"
    assert "battery not full" in rig.state.drone("2")["launch"]["reason"]


@pytest.mark.parametrize("link", ["lora", "wifi"])
def test_losing_one_link_changes_nothing_in_the_air(rig, link):
    flying_pair(rig)
    rig.sent.clear()
    for _ in range(60):
        rig.now += 1
        rig.status("1", link, state="Searching", strip=1, plan_number=1, armed=True, x=10, y=50)
        rig.status("2", link, state="Searching", strip=5, plan_number=1, armed=True, x=-10, y=50)
    assert rig.sent == [] and rig.c.stage == "Running"


def test_silent_launch_blocks_the_pad_for_60_s_and_never_counts_as_disarmed(rig):
    launched(rig)
    rig.wait(10)
    assert rig.state.drone("1")["launch"]["state"] == "Unknown" and rig.c.pad.status == "Blocked"
    assert rig.c.launch_result("1") == "Unknown" and not rig.c.pad.safe_to_approach("1", rig.now)
    rig.wait(59)
    assert rig.c.pad.status == "Blocked"
    rig.wait(1.5)
    assert rig.state.drone("1")["launch"]["state"] == "AssumedFlying" and rig.c.pad.status == "Free"
    rig.status(*air("Searching", "1")[:1], **air("Searching", "1")[1])
    rig.wait(3, air("Searching", "1"))
    assert rig.c.launch_result("1") == "Clear"


def test_scout_that_cannot_arm_is_locked_and_its_strips_are_free(rig):
    launched(rig)
    rig.status("1", state="Locked", armed=False, error="compass")
    launch = rig.state.drone("1")["launch"]
    assert (launch["state"], launch["reason"]) == ("NotLaunched", "compass")
    assert rig.state.drone("1")["list"] == [] and rig.c.pad.status == "Free"


def test_scout_stuck_above_the_pad_is_told_to_land(rig):
    launched(rig)
    hanging = air("TakingOff", "1", x=0, y=0, height=4)
    rig.wait(39, hanging)
    assert rig.last("land") is None
    rig.wait(4, hanging)
    assert rig.last("land")["drone"] == "1" and rig.c.pad.status == "Launching"
    rig.wait(4, ("1", {"state": "Landed", "armed": False, "height": 0}))
    assert rig.c.launch_result("1") == "NotLaunched" and rig.c.pad.status == "Free"


def test_drone_not_ready_at_start_is_locked(rig):
    rig.started("1", "3")
    assert rig.state.drone("2")["launch"]["state"] == "NotLaunched"
    rig.send("launch", drone="2")
    assert rig.last("strip_list", "2") is None


def test_return_all_cancels_a_launch_that_was_not_confirmed(rig):
    launched(rig)
    number = rig.last("launch")["id"]
    rig.send("return_all")
    assert number in rig.last("return_all", "1")["cancels"]


def test_stale_disarmed_telemetry_does_not_end_a_flight(rig):
    launched(rig)
    rig.wait(5, air("TakingOff", "1", x=0, y=0, height=10))
    rig.send("telemetry", drone="1", armed=False)
    rig.status("1", **air("TakingOff", "1", x=0, y=0, height=12)[1])
    assert rig.state.drone("1")["launch"]["state"] == "Climbing"


# Strips


def flying_pair(rig):
    rig.started("1", "2")
    for d in ("1", "2"):
        rig.in_air(d, plan_number=1)
    return rig


def test_first_lists_are_the_own_sectors_from_near_to_far(rig):
    rig.started("1", "2")
    assert rig.last("strip_list", "1")["strips"] == [1, 2, 3, 4]
    assert rig.last("strip_list", "2")["strips"] == [5, 6, 7, 8]
    assert all(s["status"] == "Waiting" for s in rig.state["strips"].values())  # nobody flies yet


def on_last_strip(rig):
    """Scout 1 has only strip 4 left, scout 2 is on strip 5."""
    flying_pair(rig)
    rig.status("2", state="Searching", strip=5, plan_number=1, armed=True)
    for n in (1, 2, 3):
        rig.send("strip_result", drone="1", strip=n, covered=True, percent=100)
    rig.status("1", state="Searching", strip=4, plan_number=1, armed=True)
    return rig


def test_strip_moves_only_when_the_first_scout_shows_the_new_plan(rig):
    on_last_strip(rig)
    assert rig.last("strip_list", "2")["strips"] == [6, 7]  # the farthest one is taken
    assert rig.state["strips"]["8"]["status"] == "Removing"
    rig.confirm("2", "strip_list")
    rig.wait(5, ("2", {"state": "Searching", "strip": 5, "plan_number": 1, "armed": True}))
    assert rig.state["strips"]["8"]["status"] == "Removing" and rig.last("strip_list", "1")["strips"] == [1, 2, 3, 4]
    rig.status("2", state="Searching", strip=5, plan_number=2, armed=True)
    assert rig.last("strip_list", "1")["strips"] == [8]
    rig.status("1", state="Searching", strip=4, plan_number=2, armed=True)
    assert rig.state["strips"]["8"]["owner"] == "1"


def test_scout_keeps_a_strip_it_had_already_started(rig):
    on_last_strip(rig)
    rig.status("2", state="Searching", strip=8, plan_number=2, armed=True)
    strip = rig.state["strips"]["8"]
    assert (strip["status"], strip["owner"]) == ("Flying", "2")


def test_refused_list_leaves_the_strip_where_it_was(rig):
    on_last_strip(rig)
    rig.send("refused", drone="2", id=rig.last("strip_list", "2")["id"], reason="busy")
    assert rig.state["strips"]["8"]["status"] == "Assigned" and rig.state.drone("2")["list"] == [6, 7, 8]


def test_not_covered_twice_is_given_up(rig):
    flying_pair(rig)
    for failed, status in ((1, "Waiting"), (2, "NotCovered")):
        rig.c.strips.mark_strip(1, "Flying", "1")
        rig.send("strip_result", drone="1", strip=1, covered=False, percent=50)
        rig.send("strip_result", drone="1", strip=1, covered=False, percent=50)  # the same answer again
        assert (rig.state["strips"]["1"]["failed"], rig.state["strips"]["1"]["status"]) == (failed, status)


def test_helper_needs_battery_for_the_strip_the_way_home_and_the_wait(rig):
    flying_pair(rig)
    rig.status("1", state="NoStrips", battery=60, plan_number=1, armed=True)
    assert rig.c.strips.enough_battery("1", 8, rig.now)
    rig.status("1", state="NoStrips", battery=30, plan_number=1, armed=True)
    assert not rig.c.strips.enough_battery("1", 8, rig.now)


def test_no_strip_is_given_across_a_dent_in_the_fence(tmp_path):
    # A notch from the north between the sectors, down to y = 20
    notched = [[-197, -3], [197, -3], [197, 241], [2, 241], [2, 20], [-2, 20], [-2, 241], [-197, 241], [-197, -3]]
    plan = make_plan(fence=notched)
    rig = Rig(tmp_path, plan).started("1", "2")
    rig.c.strips.free_strips("2")
    rig.status("1", state="NoStrips", armed=True, x=67, y=200, plan_number=1)
    starts = [rig.c.strips.strip(n)["start"] for n in rig.c.strips._pick("1", [5, 6, 7, 8], rig.now)]
    assert all(is_inside([[67, 0], s], notched) for s in starts)
    assert not any(s[1] == 200 for s in starts)


def test_lost_scout_loses_its_strips_and_a_late_list(rig):
    flying_pair(rig)
    rig.state.order("1", "strip_list", rig.now, plan_number=9, strips=[1])
    rig.wait(31, ("2", {"state": "Searching", "strip": 5, "plan_number": 1, "armed": True}))
    assert rig.state.drone("1")["lost"] and rig.c.strips.owned("1", "Assigned", "Flying") == []
    assert rig.state.order_status("1", "strip_list") == "dropped"


def test_two_scouts_never_take_the_same_strip_back_and_forth(rig):
    on_last_strip(rig)
    rig.status("2", state="Searching", strip=5, plan_number=2, armed=True)
    rig.status("1", state="Searching", strip=4, plan_number=2, armed=True)
    rig.status("2", state="Searching", strip=7, plan_number=2, armed=True)
    for n in (5, 6):
        rig.send("strip_result", drone="2", strip=n, covered=True, percent=100)
    count = len(rig.sent)
    rig.wait(5, ("1", {"state": "Searching", "strip": 4, "plan_number": 2, "armed": True}),
             ("2", {"state": "Searching", "strip": 7, "plan_number": 2, "armed": True}))
    assert rig.sent[count:] == []


# Survivors


def person(rid="1-01", at=T0, px=640, py=360, x=50, y=50, **fields):
    return {"drone": rid[0], "id": rid, "time": at, "confidence": 0.7, "x": x, "y": y, "height": 25,
            "heading": 0, "roll": 0, "pitch": 0, "px": px, "py": py, **fields}


def found(rig, *args, **fields):
    rig.send("person", **person(*args, **fields))
    return list(rig.state["survivors"].values())


def test_no_picture_confirms_after_3_s_and_a_late_one_can_doubt_it(rig):
    rig.started("1")
    assert found(rig)[0]["status"] == "New"
    rig.wait(3)
    assert rig.state["survivors"]["1-01"]["status"] == "Confirmed"
    rig.send("picture", report="1-01", path="a.jpg", time=T0)
    rig.send("picture_result", report="1-01", person=False, time=T0)
    assert rig.state["survivors"]["1-01"]["status"] == "Doubtful"
    found(rig, "2-01", T0 + 20, x=51)
    assert rig.state["survivors"]["1-01"]["status"] == "Doubtful"  # seen again, but the laptop did not agree
    rig.send("picture_result", report="2-01", person=True, time=T0 + 20)
    assert rig.state["survivors"]["1-01"]["status"] == "Confirmed"


def test_late_doubt_does_not_call_the_x8_back(rig):
    rig.started("1")
    found(rig)
    rig.wait(3)
    rig.c.survivors.set_job("1-01", "Active")
    rig.c.survivors.add_result("1-01", False, T0, rig.now)
    assert rig.state["survivors"]["1-01"]["status"] == "Confirmed"


def test_picture_before_its_report(rig):
    rig.started("1")
    rig.send("picture", report="1-01", path="a.jpg", time=T0)
    rig.send("picture_result", report="1-01", person=True, time=T0)
    assert found(rig)[0]["status"] == "Confirmed"


def test_merging(rig):
    rig.started("1")
    found(rig)
    assert len(found(rig, "2-01", T0 + 9, x=54)) == 1
    assert 50 < rig.state["survivors"]["1-01"]["x"] < 54
    assert len(found(rig, "2-02", T0 + 30, x=60)) == 2


def test_two_people_in_one_image_stay_separate(rig):
    rig.started("1")
    found(rig, "1-01", px=600)
    assert len(found(rig, "1-02", px=700)) == 2  # about 2 m apart


def test_worse_sighting_of_the_same_report_changes_nothing(rig):
    rig.started("1")
    found(rig)
    found(rig, at=T0 + 1, px=1200, x=48)
    assert rig.state["survivors"]["1-01"]["x"] == pytest.approx(50)


@pytest.mark.parametrize("x,y", [(230, 50), (2, 2)])
def test_outside_the_area_or_at_the_pad_is_thrown_away(rig, x, y):
    rig.started("1")
    assert found(rig, x=x, y=y) == []


def test_not_found_opens_again_only_for_a_newer_picture(rig):
    rig.started("1")
    found(rig)
    rig.now += 60
    rig.c.survivors.set_job("1-01", "NotFound", not_found_at=rig.now)
    rig.send("picture_result", report="1-01", person=True, time=T0)
    assert rig.job("1-01") == "NotFound"
    found(rig, "2-01", rig.now + 5)
    assert rig.job("1-01") == "NotFound"
    rig.send("picture_result", report="2-01", person=True, time=rig.now + 5)
    assert rig.job("1-01") == "Open"


def test_survivor_near_the_boundary_gets_a_drop_point_inside_the_fence(rig):
    rig.started("1")
    rig.survivor("1-01", [199, 100])
    point = rig.c.survivors.drop_point(rig.state["survivors"]["1-01"])
    assert is_inside([point], FENCE) and distance(point, [199, 100]) < 3


def test_check_image_uses_the_model_and_never_calls_a_broken_picture_empty(tmp_path):
    class Model:
        def __init__(self, conf):
            self.conf = conf

        def predict(self, image, **options):
            return [type("R", (), {"boxes": type("B", (), {"conf": self.conf})})]

    assert check_image(object(), Model([0.4, 0.9]), 0.25) == {"person": True, "confidence": 0.9}
    assert check_image(object(), Model([]), 0.25) == {"person": False, "confidence": 0.0}
    with pytest.raises(ValueError):
        check_image(str(tmp_path / "missing.jpg"), Model([0.9]), 0.25)


# X8


def x8_up(rig, **fields):
    """X8 hovering with 5 kits, a scout still searching."""
    rig.started("1", "3")
    rig.in_air("1", plan_number=1, strip=1)
    rig.in_air("3", kits=5, **fields)
    return rig


SEARCHING = ("1", {"state": "Searching", "strip": 1, "plan_number": 1, "armed": True, "x": 10, "y": 50, "height": 30})


def test_best_route_is_the_shortest_of_all(rig):
    rig.started("1")
    places = [[-150, 30], [120, 200], [40, 90], [-60, 180], [170, 20], [-20, 60]]
    for i, at in enumerate(places):
        rig.survivor(f"1-0{i}", at)
    people = list(rig.state["survivors"].values())
    home = rig.state.waiting_point("3")

    def length(order):
        stops = [[0, 0], *[[s["x"], s["y"]] for s in order], home]
        return sum(distance(a, b) for a, b in zip(stops, stops[1:]))

    got, route = rig.c.dispatcher.best_route([0, 0], people, 4)
    assert got == pytest.approx(length(route)) == pytest.approx(min(map(length, itertools.permutations(people, 4))))


def test_first_survivor_launches_the_x8_and_then_sends_targets(rig):
    rig.started("1", "3")
    rig.in_air("1", plan_number=1, strip=1)
    assert rig.last("launch", "3") is None
    rig.survivor("1-01", [60, 60])
    rig.send("video", drone="1")
    assert rig.last("launch", "3")
    rig.keep(rig.c.tick(rig.now))
    assert [t["id"] for t in rig.last("targets")["targets"]] == ["1-01"]
    assert rig.sent.index(rig.last("launch", "3")) < rig.sent.index(rig.last("targets"))


def test_only_three_targets_are_sent_and_dropped_ones_open_again(rig):
    x8_up(rig)
    for i in range(5):
        rig.survivor(f"1-0{i}", [60 + 20 * i, 60])
    rig.wait(0.5, air("Hovering", kits=5))
    sent = [t["id"] for t in rig.last("targets")["targets"]]
    assert len(sent) == 3
    assert [s for s in rig.state["survivors"] if rig.job(s) == "Queued"] == sorted(sent)
    rig.c.survivors.set_status(sent[0], "Doubtful")
    rig.wait(0.5, air("Hovering", kits=5))
    assert rig.job(sent[0]) == "Open" and sent[0] not in [t["id"] for t in rig.last("targets")["targets"]]


def test_target_is_kept_unless_the_saving_is_large(rig):
    x8_up(rig)
    rig.survivor("1-01", [50, 150])
    rig.wait(0.5, air("Hovering", kits=5))
    flying = air("Flying", kits=5, target="1-01", list_number=1)
    rig.wait(0.5, flying)
    assert rig.job("1-01") == "Active"
    rig.survivor("1-02", [50, 40])
    rig.wait(0.5, flying)
    ids = [t["id"] for t in rig.last("targets")["targets"]]
    best, route = rig.c.dispatcher.best_route([50, 50], list(rig.state["survivors"].values()), 5)
    kept, _ = rig.c.dispatcher.best_route([50, 50], list(rig.state["survivors"].values()), 5,
                                          first=rig.state["survivors"]["1-01"])
    assert ids[0] == ("1-01" if kept - best <= 30 else route[0]["id"])
    assert set(ids) == {"1-01", "1-02"}


def test_new_list_is_not_undone_while_the_x8_still_turns(rig):
    x8_up(rig)
    rig.survivor("1-01", [50, 150])
    rig.wait(0.5, air("Flying", kits=5, target="1-01", list_number=1), SEARCHING)
    rig.survivor("1-02", [150, 50])
    rig.survivor("1-03", [52, 48])
    rig.state.settings["switch_saving_m"] = -1
    rig.wait(0.5, air("Flying", kits=5, target="1-01", list_number=1), SEARCHING)
    rig.state.settings["switch_saving_m"] = 1000
    sent = rig.last("targets")
    assert sent["targets"][0]["id"] == "1-03"
    rig.wait(2, air("Flying", kits=5, target="1-01", list_number=sent["list_number"]), SEARCHING)  # the old target
    assert rig.last("targets") == sent


def test_delivery_next_to_the_pad_keeps_everyone_else_away(rig):
    x8_up(rig)
    rig.status("3", **air("Delivering", kits=5, x=8, y=8, target="1-01", list_number=1)[1])
    assert rig.c.pad.status == "Blocked"


def test_nothing_changes_while_the_x8_is_delivering(rig):
    x8_up(rig)
    rig.survivor("1-01", [50, 60])
    rig.wait(0.5, air("Hovering", kits=5))
    count = len(rig.sent)
    rig.survivor("1-02", [55, 70])
    rig.wait(20, air("Delivering", kits=5, target="1-01", list_number=1), SEARCHING)
    assert not [c for c in rig.sent[count:] if c["drone"] == "3"]


def test_battery_alone_can_call_the_x8_back(rig):
    x8_up(rig)
    rig.survivor("1-01", [-180, 230])
    flying = {"kits": 5, "target": "1-01", "list_number": 1, "x": 0, "y": 60}
    rig.wait(1, air("Flying", **flying, battery=90), SEARCHING)
    assert rig.last("targets") and rig.last("go_wait", "3") is None
    rig.wait(1, air("Flying", **flying, battery=30), SEARCHING)
    assert rig.last("go_wait", "3")


def test_time_alone_can_put_a_target_out_of_reach(rig):
    x8_up(rig)
    rig.survivor("1-01", [-180, 230])
    target = rig.state["survivors"]["1-01"]
    assert rig.c.dispatcher.can_reach_and_return(target, rig.state["started_at"] + 1300)
    assert not rig.c.dispatcher.can_reach_and_return(target, rig.state["started_at"] + 1500)


def test_hover_with_3_kits_return_with_2(rig):
    x8_up(rig)
    rig.wait(59, air("Hovering", kits=3), SEARCHING)
    assert rig.last("go_wait", "3") is None
    rig.wait(3, air("Hovering", kits=3), SEARCHING)
    assert rig.last("go_wait", "3")


def test_return_at_once_with_2_kits(rig):
    x8_up(rig)
    rig.wait(0.5, air("Hovering", kits=2), SEARCHING)
    assert rig.last("go_wait", "3")


def test_doubtful_survivors_wait_until_the_search_is_over(rig):
    x8_up(rig)
    rig.survivor("1-01", [60, 60], "Doubtful")
    rig.wait(1, air("Hovering", kits=5), SEARCHING)
    assert rig.last("targets") is None
    for n in range(1, 9):
        rig.c.strips.mark_strip(n, "Done")
    rig.state.set_drone("1", list=[], list_held=[])
    rig.wait(1, air("Hovering", kits=5), ("1", {"state": "WaitingToLand", "strip": None, "armed": True}))
    assert rig.last("targets")["targets"][0]["id"] == "1-01"


def delivery(sid, result="delivered", **fields):
    place = {"x": 61, "y": 61, "kits_left": 4} if result == "delivered" else {}
    return {"drone": "3", "survivor": sid, "result": result, **place, **fields}


def test_result_twice_takes_one_kit(rig):
    x8_up(rig)
    rig.survivor("1-01", [60, 60])
    for _ in range(2):
        rig.send("delivery", **delivery("1-01"))
    s = rig.state["survivors"]["1-01"]
    assert (s["job"], s["kit"], s["x"], s["exact"]) == ("Delivered", True, 61, True)
    assert rig.state["x8"]["kits"] == 4 and rig.c.survivors.delivered() == 1


def test_two_failed_tries_go_to_the_end_of_the_list(rig):
    x8_up(rig)
    rig.survivor("1-01", [55, 55])
    rig.survivor("1-02", [150, 200])
    for _ in range(2):
        rig.send("delivery", **delivery("1-01", "release_failed"))
    rig.wait(0.5, air("Hovering", kits=5), SEARCHING)
    assert [t["id"] for t in rig.state["x8"]["sent"]] == ["1-02"]


def test_kits_use_the_lower_count(rig):
    x8_up(rig)
    rig.state.update({"x8": {"kits": 4}})
    rig.status("3", **air("Hovering", kits=2)[1])
    assert rig.c.dispatcher.kits() == 2
    rig.status("3", **air("Hovering", kits=5)[1])
    assert rig.c.dispatcher.kits() == 4


@pytest.mark.parametrize("in_progress,job", [("1-01", "Delivered"), (None, "Open")])
def test_x8_restart_around_the_drop(rig, in_progress, job):
    x8_up(rig)
    rig.survivor("1-01", [60, 60])
    rig.wait(0.5, air("Hovering", kits=5))
    rig.wait(0.5, air("Delivering", kits=5, target="1-01", list_number=1))
    rig.status("3", **air("Starting", kits=5, target=None, list_number=1)[1])
    rig.send("restarted", drone="3")
    assert rig.job("1-01") == "Unknown" and rig.last("full_state", "3")
    rig.c._on_full_state({"drone": "3", "list_number": 1, "kits": 5, "served": [], "drop_in_progress": in_progress}, rig.now)
    assert rig.job("1-01") == job


def test_extra_person_next_to_the_one_just_served(rig):
    x8_up(rig)
    rig.survivor("1-01", [60, 60])
    rig.send("delivery", **delivery("1-01"))
    rig.send("extra_person", drone="3", number=1, x=61.5, y=61)  # the same person
    assert list(rig.state["survivors"]) == ["1-01"]
    rig.send("extra_person", drone="3", number=2, x=64.5, y=61)
    assert rig.state["survivors"]["3-02"]["status"] == "Confirmed"


# Pad


def test_x8_lands_first_then_the_lowest_battery(rig):
    rig.started()
    for d, battery in (("1", 60), ("2", 40), ("3", 70)):
        rig.in_air(d, battery=battery, state="WaitingToLand")
        rig.state.set_drone(d, x=rig.state.waiting_point(d)[0], y=rig.state.waiting_point(d)[1], list=[])
    assert rig.c.pad.next_to_land(rig.now) == "3"
    rig.state.set_drone("3", state="Delivering")
    assert rig.c.pad.next_to_land(rig.now) == "2"


def test_x8_must_have_said_it_is_disarmed_just_now(rig):
    rig.started()
    assert rig.c.pad.safe_to_load(rig.now)
    assert not rig.c.pad.safe_to_load(rig.now + 4)  # silent for 4 s
    rig.status("3", state="Ready", armed=False, kits=5)
    for launch in ("Sent", "Unknown", "Waiting"):
        rig.state.set_launch("3", state=launch)
        assert not rig.c.pad.safe_to_load(rig.now)


def loading(rig):
    rig.started()
    rig.in_air("1", plan_number=1, strip=1)
    rig.state.update({"x8": {"cleared": False, "kits": 0, "flown": True}})
    rig.state.set_launch("2", state="NotLaunched")
    rig.wait(1, ("3", {"state": "Landed", "armed": False, "kits": 0, "battery": 80}), SEARCHING)
    assert rig.c.pad.status == "Loading"
    return rig


LANDED = ("3", {"state": "Landed", "armed": False, "kits": 0, "battery": 80})


def test_loaded_launch_needs_the_x8_to_confirm_5_kits_and_counts_down(rig):
    loading(rig)
    rig.survivor("1-01", [60, 60])
    rig.send("loaded")
    assert rig.last("kits")["count"] == 5
    rig.wait(5, LANDED, SEARCHING)
    assert rig.state.drone("3")["launch"]["state"] is None  # pressed, but the X8 still says 0
    ready = ("3", {"state": "Ready", "armed": False, "kits": 5, "battery": 80})
    rig.wait(9.5, ready, SEARCHING)
    assert rig.c.pad.status == "Launching" and rig.last("launch", "3") is None
    rig.wait(2, ready, SEARCHING)
    assert rig.last("launch", "3")


def test_loaded_without_safe_to_load_does_nothing(rig):
    rig.started()
    rig.send("loaded")
    assert rig.last("kits") is None


def test_scout_coming_back_by_itself_sounds_the_alarm(rig):
    loading(rig)
    back = ("1", {**SEARCHING[1], "state": "Returning", "mode": "RTL"})
    rig.wait(1, LANDED, back)
    assert rig.c.pad.status == "Blocked" and rig.c.pad.alarm and not rig.c.pad.safe_to_load(rig.now)
    rig.wait(150, LANDED, back)
    assert rig.c.pad.user["why"] == "Loading"  # nobody else gets the pad as long as it is blocked
    rig.wait(4, LANDED, ("1", {"state": "Landed", "armed": False}))
    assert rig.c.pad.status == "Loading" and not rig.c.pad.alarm


def test_scout_waits_two_minutes_for_the_person_to_leave(rig):
    loading(rig)
    waiting = ("1", {**SEARCHING[1], "state": "WaitingToLand", "strip": None, "x": 20, "y": 0, "battery": 25})
    rig.wait(115, LANDED, waiting)
    assert rig.c.pad.alarm and rig.last("land") is None
    rig.wait(10, LANDED, waiting)
    assert rig.last("land")["drone"] == "1"


def lost(rig, *drones):
    for d in drones:
        rig.state.set_drone(d, lost=True, contact_at=rig.now - 40)


def test_minute_of_a_lost_drone_and_the_one_before_are_kept_free(rig):
    rig.started()
    rig.in_air("3", kits=5)
    lost(rig, "3")
    minutes = [rig.c.pad.lost_minute("3", T0 + 60 * m + 1) for m in range(6)]
    assert minutes == [True, False, True, True, False, True]


def test_two_lost_drones_leave_the_third_its_own_minute(rig):
    rig.started()
    for d in ("1", "2", "3"):
        rig.in_air(d, state="WaitingToLand", kits=5)
    at = rig.state.waiting_point("3")
    rig.state.set_drone("3", x=at[0], y=at[1])
    lost(rig, "1", "2")
    for second in (70, 130, 195):
        rig.state.set_drone("3", heard_at=T0 + second)
        rig.c.pad.run(T0 + second, may_order=True)
        assert rig.c.pad.user is None
    rig.state.set_drone("3", heard_at=T0 + 182)
    rig.c.pad.run(T0 + 182, may_order=True)
    assert rig.c.pad.user["drone"] == "3"


def test_landing_drone_above_10_m_is_held_when_another_returns_by_itself(rig):
    rig.started()
    rig.c.strips.free_strips("1")
    back = ("1", {"state": "WaitingToLand", "mode": "GUIDED", "armed": True, "x": 20, "y": 0, "height": 30,
                  "battery": 25})
    rig.in_air("1", **back[1])
    assert rig.last("land")["drone"] == "1"
    rig.in_air("2", state="Returning", mode="RTL")
    assert rig.last("hold")["drone"] == "1"
    other = ("2", {"state": "Returning", "mode": "RTL", "armed": True})
    rig.wait(1, other, back)
    assert rig.c.pad.user  # it may have started down just before it got the hold
    rig.confirm("1", "hold")
    rig.wait(1, other, back)
    assert rig.c.pad.user is None and rig.c.pad.status == "Blocked"


def test_landing_drone_below_10_m_goes_on(rig):
    rig.started()
    rig.in_air("1", state="Landing", mode="RTL", height=8, x=0, y=0)
    rig.c.pad.take("1", "Landing", rig.now)
    rig.in_air("2", state="Returning", mode="RTL")
    assert rig.last("hold") is None


def test_pilot_blocks_the_pad_only_near_it_and_gets_no_orders(rig):
    flying_pair(rig)
    rig.status("1", state="Searching", armed=True, pilot=True, x=100, y=100, mode="LOITER", plan_number=1)
    assert rig.c.pad.status == "Free" and not rig.c.strips.owned("1", "Assigned", "Flying")
    rig.status("1", state="Searching", armed=True, pilot=True, x=20, y=20, mode="LOITER", plan_number=1)
    assert rig.c.pad.status == "Blocked"
    before = len(rig.sent)
    rig.send("return_all")
    assert "1" not in [c["drone"] for c in rig.sent[before:]]


# Emergency and restart


def test_land_all_works_before_start_and_after_return_all(rig):
    rig.status("1", state="Ready", armed=True)
    assert rig.send("land_all")[0]["drone"] == "1"


def test_land_all_replaces_return_all(rig):
    flying_pair(rig)
    rig.send("return_all")
    commands = rig.send("land_all")
    assert {c["drone"] for c in commands if c["type"] == "land_all"} == {"1", "2"} and all(c["urgent"] for c in commands)
    assert rig.c.stage == "Emergency"
    rig.send("return_all")
    assert rig.c.stage == "Emergency"


def restart(rig, folder):
    rig.c.log.close()
    rig.c, rig.sent = MissionControl(folder), []
    rig.c.recover(rig.now)
    rig.keep(rig.c.tick(rig.now))


def test_recovering_gives_no_work_but_still_returns_all(rig, tmp_path):
    flying_pair(rig)
    restart(rig, tmp_path)
    assert rig.c.stage == "Recovering"
    rig.wait(5, ("1", {"state": "NoStrips", "strip": None, "plan_number": 1, "armed": True}))
    assert {c["type"] for c in rig.sent} == {"full_state"}
    rig.send("return_all")
    assert rig.last("return_all", "1") and rig.c.stage == "Finishing"


def test_restart_after_return_all_does_not_start_searching_again(rig, tmp_path):
    flying_pair(rig)
    rig.send("return_all")
    restart(rig, tmp_path)
    assert {c["drone"] for c in rig.sent if c["type"] == "return_all"} == {"1", "2"}
    rig.wait(16, SEARCHING)
    assert rig.c.stage == "Finishing" and rig.last("strip_list") is None


def test_restart_in_an_emergency_lands_at_once(rig, tmp_path):
    flying_pair(rig)
    rig.send("land_all")
    restart(rig, tmp_path)
    assert rig.c.stage == "Emergency" and rig.last("land_all", "1")


def test_recovery_ends_when_all_answered(rig, tmp_path):
    flying_pair(rig)
    restart(rig, tmp_path)
    for d, done in (("1", [1]), ("2", [])):
        assert rig.c.stage == "Recovering"
        rig.send("full_state", drone=d, plan_number=1, strips_done=done)
    assert rig.c.stage == "Running" and rig.state["strips"]["1"]["status"] == "Done"


def test_ten_kits_end_the_mission(rig):
    x8_up(rig)
    for i in range(10):
        rig.survivor(f"2-{i:02d}", [60 + 10 * i, 100], job="Delivered", kit=True, delivered_at=rig.now)
    rig.wait(0.5, air("Hovering", kits=0), SEARCHING)
    assert rig.c.stage == "Finishing" and rig.last("go_wait", "1")
