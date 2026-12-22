"""Tests for FIX 1: Doubtful survivors are visited last and promoted on delivery."""

from pathlib import Path

import pytest

from gcs.kml_loader import boundary_to_metres, load_kml
from gcs.mission_control import READY_ITEMS
from gcs.mission_state import new_launch
from gcs.planner import make_plan as make_real_plan
from shared.settings import load_mission_bundle
from tests.test_core import SEARCHING, T0, Rig, air, delivery, found, x8_up
from tests.test_core_mission import ORIGIN, World, spread


@pytest.fixture
def rig(tmp_path):
    return Rig(tmp_path)


def finish_search(rig):
    for n in range(1, 9):
        rig.c.strips.mark_strip(n, "Done")
    rig.state.set_drone("1", list=[], list_held=[])


def waiting_scout(d="1"):
    return (d, {"state": "WaitingToLand", "strip": None, "armed": True, "x": 20, "y": 0, "height": 30})


def test_no_model_photos_lost_launches_visits_and_delivers_after_search(rig):
    rig.started("1", "3")
    rig.in_air("1", plan_number=1, strip=1)
    found(rig, "1-01", T0, x=60, y=60)
    rig.wait(4.0, ("3", {"state": "Ready", "armed": False, "x": 0, "y": 0, "height": 0, "kits": 5}), SEARCHING)
    assert rig.state["survivors"]["1-01"]["status"] == "Doubtful"
    assert rig.state.drone("3")["launch"]["state"] is None
    assert rig.last("launch", "3") is None

    finish_search(rig)
    rig.wait(1, ("3", {"state": "Ready", "armed": False, "x": 0, "y": 0, "height": 0, "kits": 5}), waiting_scout())
    assert rig.state.drone("3")["launch"]["state"] == "Waiting"
    rig.in_air("3", kits=5)
    rig.wait(0.5, air("Hovering", kits=5), waiting_scout())
    assert [t["id"] for t in rig.last("targets")["targets"]] == ["1-01"]

    rig.send("delivery", **delivery("1-01", "delivered", x=60, y=60, kits_left=4))
    s = rig.state["survivors"]["1-01"]
    assert s["status"] == "Confirmed" and s["node"] == 1 and s["kit"] is True
    assert rig.c.survivors.delivered() == 1 and rig.state["x8"]["kits"] == 4
    row = rig.c.report()["survivors"][0]
    assert (row["status"], row["node"], row["kit"], row["laptop_detected"]) == ("Confirmed", 1, True, None)


def test_confirmed_before_doubtful_and_never_mixed_even_when_confirmed_tried(rig):
    x8_up(rig)
    finish_search(rig)
    rig.survivor("1-01", [150, 150], "Confirmed", tries=2)
    rig.survivor("1-02", [55, 55], "Doubtful", tries=0)
    rig.wait(0.5, air("Hovering", kits=5), waiting_scout())
    assert [t["id"] for t in rig.last("targets")["targets"]] == ["1-01"]

    rig.send("delivery", **delivery("1-01", "delivered", x=150, y=150, kits_left=4))
    rig.wait(0.5, air("Hovering", kits=4), waiting_scout())
    assert [t["id"] for t in rig.last("targets")["targets"]] == ["1-02"]


def test_unreachable_confirmed_does_not_block_reachable_doubtful(rig):
    x8_up(rig)
    finish_search(rig)
    rig.survivor("1-01", [-190, 235], "Confirmed")
    rig.survivor("1-02", [20, 25], "Doubtful")
    # Near the time limit, the distant Confirmed cannot fit while the close Doubtful still does.
    rig.now = rig.state["started_at"] + rig.state.settings["all_back_by_s"] - 80
    rig.state.set_drone("3", x=20, y=20, battery=100)
    assert not rig.c.dispatcher.can_reach_and_return(rig.state["survivors"]["1-01"], rig.now)
    assert rig.c.dispatcher.can_reach_and_return(rig.state["survivors"]["1-02"], rig.now)
    rig.wait(0.5, air("Hovering", kits=5, x=20, y=20, battery=100), waiting_scout())
    assert [t["id"] for t in rig.last("targets")["targets"]] == ["1-02"]


def test_x8_hovers_with_its_last_kit_when_the_base_is_empty(rig):
    x8_up(rig)
    rig.state.settings["kit_stock"] = 1
    rig.state.update({"x8": {"kits": 1}})
    rig.survivor("1-01", [-190, 235], "Confirmed")  # out of reach with this battery

    def hover(seconds, battery):
        rig.wait(seconds, air("Hovering", kits=1, x=60, y=60, battery=battery), SEARCHING)
        return rig.state["x8"]["going_home"]

    assert not hover(rig.state.settings["hover_limit_s"] + 5, 37)
    assert not rig.c.dispatcher.can_reach_and_return(rig.state["survivors"]["1-01"], rig.now)
    assert rig.last("targets") is None
    assert hover(1, 33)  # just enough left to land with the reserve


def test_x8_comes_home_when_its_target_gets_out_of_reach(rig):
    x8_up(rig)
    rig.state.settings["kit_stock"] = 1
    rig.state.update({"x8": {"kits": 1}})
    rig.survivor("1-01", [-190, 235], "Confirmed")
    rig.wait(1, air("Hovering", kits=1, x=60, y=60, battery=60), SEARCHING)
    assert [t["id"] for t in rig.last("targets")["targets"]] == ["1-01"]
    rig.wait(1, air("Flying", kits=1, x=60, y=60, battery=37), SEARCHING)
    assert rig.state["x8"]["going_home"]


def test_rejected_places_are_visited_after_unchecked_ones(rig):
    x8_up(rig)
    finish_search(rig)
    rig.survivor("1-01", [50, 50], "Doubtful", rejected=True)
    rig.survivor("1-02", [150, 150], "Doubtful")
    rig.wait(0.5, air("Hovering", kits=5), waiting_scout())
    assert [t["id"] for t in rig.last("targets")["targets"]] == ["1-02"]


def test_x8_fetches_kits_when_the_base_has_some(rig):
    x8_up(rig)
    rig.state.settings["kit_stock"] = 2
    rig.state.update({"x8": {"kits": 1}})
    rig.wait(1, air("Hovering", kits=1, x=60, y=60, battery=60), SEARCHING)
    assert rig.state["x8"]["going_home"]


def test_doubtful_ignored_while_searching_or_new_report_pending(rig):
    x8_up(rig)
    rig.survivor("1-01", [60, 60], "Doubtful")
    rig.wait(5, air("Hovering", kits=5), SEARCHING)
    assert rig.last("targets") is None
    assert rig.state["x8"]["hover_since"] is not None
    # Finish strips, but add a New survivor still awaiting laptop verification.
    finish_search(rig)
    found(rig, "1-02", rig.now, x=80, y=60)
    assert rig.state["survivors"]["1-02"]["status"] == "New"
    rig.wait(0.5, air("Hovering", kits=5), waiting_scout())
    assert rig.last("targets") is None

    # Also ensure needs_loading stays False for Doubtful while New is pending.
    rig.state.update({"x8": {"cleared": False, "kits": 0}})
    rig.state.set_drone("3", launch=new_launch(), armed=False, kits=0, battery=100)
    assert not rig.c.dispatcher.needs_loading(rig.now)


def test_new_confirmed_diverts_from_doubtful_transit_even_if_farther(rig):
    x8_up(rig)
    finish_search(rig)
    rig.survivor("1-01", [60, 60], "Doubtful")
    rig.wait(0.5, air("Hovering", kits=5), waiting_scout())
    first_list = rig.last("targets")
    assert [t["id"] for t in first_list["targets"]] == ["1-01"]
    flying = air("Flying", kits=5, target="1-01", list_number=first_list["list_number"])
    rig.wait(0.5, flying, waiting_scout())
    assert rig.job("1-01") == "Active"

    # Large switch saving keeps Doubtful if the keep-current logic ever compared the two.
    rig.state.settings["switch_saving_m"] = 10_000
    rig.survivor("1-02", [180, 220], "Confirmed")
    rig.wait(0.5, flying, waiting_scout())
    second_list = rig.last("targets")
    assert second_list["list_number"] > first_list["list_number"]
    assert [t["id"] for t in second_list["targets"]] == ["1-02"]
    rig.wait(0.5, air("Flying", kits=5, target="1-02", list_number=second_list["list_number"]), waiting_scout())
    assert rig.job("1-02") == "Active" and rig.job("1-01") == "Open"


def test_delivering_doubtful_is_not_interrupted_by_new_confirmed(rig):
    x8_up(rig)
    finish_search(rig)
    rig.survivor("1-01", [60, 60], "Doubtful")
    rig.wait(0.5, air("Hovering", kits=5), waiting_scout())
    first_list = rig.last("targets")
    count = len(rig.sent)
    rig.survivor("1-02", [150, 150], "Confirmed")
    rig.wait(5, air("Delivering", kits=5, target="1-01", list_number=first_list["list_number"]), waiting_scout())
    assert not [c for c in rig.sent[count:] if c["drone"] == "3"]


def test_nobody_found_on_doubtful_ends_mission(rig):
    x8_up(rig)
    finish_search(rig)
    rig.survivor("1-01", [60, 60], "Doubtful")
    rig.wait(0.5, air("Hovering", kits=5), waiting_scout())
    assert [t["id"] for t in rig.last("targets")["targets"]] == ["1-01"]

    rig.send("delivery", **delivery("1-01", "nobody_found"))
    s = rig.state["survivors"]["1-01"]
    assert s["job"] == "NotFound" and s["status"] == "Doubtful" and not s.get("node")
    rig.wait(0.5, air("Hovering", kits=5), waiting_scout())
    assert rig.c.stage == "Finishing"
    rig.wait(3, ("1", {"state": "Landed", "armed": False, "height": 0}),
             ("3", {"state": "Landed", "armed": False, "height": 0}))
    assert rig.c.stage == "Done"


def test_already_delivered_on_doubtful_does_not_double_count(rig):
    x8_up(rig)
    finish_search(rig)
    rig.survivor("1-01", [60, 60], "Confirmed")
    rig.survivor("2-01", [61, 61], "Doubtful")
    rig.survivor("1-02", [120, 120], "Doubtful")
    rig.send("delivery", **delivery("1-01", "delivered", x=60, y=60, kits_left=4))
    assert rig.c.survivors.delivered() == 1 and rig.state["x8"]["kits"] == 4

    # Same physical person within merge_m: marked Delivered, never promoted or counted twice.
    rig.send("delivery", **delivery("2-01", "already_delivered"))
    dup = rig.state["survivors"]["2-01"]
    assert dup["job"] == "Delivered" and dup["kit"] is False and dup["status"] == "Doubtful"
    assert rig.c.survivors.delivered() == 1 and rig.state["x8"]["kits"] == 4

    # Distinct person whose first delivered message was lost: promoted once and counted once.
    for _ in range(2):
        rig.send("delivery", **delivery("1-02", "already_delivered"))
    seen = rig.state["survivors"]["1-02"]
    assert seen["job"] == "Delivered" and seen["kit"] is True and seen["status"] == "Confirmed" and seen["node"] == 1
    assert rig.c.survivors.delivered() == 2 and rig.state["x8"]["kits"] == 3


@pytest.mark.parametrize("case", [
    "not_launched", "never_heard", "no_battery", "out_of_battery_landed",
    "no_kits_no_stock", "cleared_zero_kits", "time_limit",
])
def test_finished_does_not_hang_when_x8_cannot_serve_doubtful(rig, case):
    rig.started("1")
    finish_search(rig)
    rig.in_air("1", state="WaitingToLand", strip=None, armed=True, x=20, y=0)
    rig.survivor("1-01", [60, 60], "Doubtful")
    now = rig.now
    if case == "not_launched":
        rig.state.set_drone("3", launch={**new_launch(), "state": "NotLaunched"}, armed=False, heard_at=now, battery=100)
    elif case == "never_heard":
        rig.state.set_drone("3", launch=new_launch(), armed=None, heard_at=None, battery=None)
    elif case == "no_battery":
        rig.state.set_drone("3", launch=new_launch(), armed=False, heard_at=now, battery=None)
    elif case == "out_of_battery_landed":
        rig.state.set_drone("3", launch=new_launch(), armed=False, heard_at=now, battery=5, kits=5)
    elif case == "no_kits_no_stock":
        rig.state.settings["kit_stock"] = 1
        rig.survivor("1-02", [80, 80], "Confirmed", job="Delivered", kit=True, delivered_at=now)
        rig.state.set_drone("3", launch=new_launch(), armed=False, heard_at=now, battery=100, kits=0)
        rig.state.update({"x8": {"kits": 0, "cleared": False}})
    elif case == "cleared_zero_kits":
        rig.state.set_drone("3", launch=new_launch(), armed=False, heard_at=now, battery=100, kits=0)
        rig.state.update({"x8": {"kits": 0, "cleared": True}})
    elif case == "time_limit":
        rig.state.set_drone("3", launch=new_launch(), armed=False, heard_at=now, battery=100, kits=5)
        now = rig.state["started_at"] + rig.state.settings["all_back_by_s"] + 1
    assert rig.c.dispatcher.finished(now) is True


def test_finished_waits_for_reload_ack_and_scout_finishing_search(rig):
    rig.started("1", "3")
    rig.in_air("1", plan_number=1, strip=1)
    finish_search(rig)
    rig.survivor("1-01", [60, 60], "Doubtful")
    # Scout still in Searching after last strip was marked Done: do not finish early.
    assert rig.c.strips.searching(rig.now) is True
    assert rig.c.dispatcher.finished(rig.now) is False

    # Reload sent but X8 has not confirmed the new kit count yet.
    rig.status("1", state="WaitingToLand", strip=None, armed=True)
    rig.state.set_drone("3", launch=new_launch(), armed=False, kits=0, battery=100)
    rig.state.update({"x8": {"kits": 5, "cleared": True}})
    assert rig.c.dispatcher.finished(rig.now) is False


def test_reload_not_offered_for_unreachable_doubtful(rig):
    rig.started("1", "3")
    finish_search(rig)
    rig.status("1", state="WaitingToLand", strip=None, armed=True)
    rig.state.set_drone("3", launch=new_launch(), armed=False, kits=0, battery=100)
    rig.state.update({"x8": {"kits": 0, "cleared": False}})
    # Unreachable because the fence blocks the leg from PAD to the drop point.
    rig.state["plan"]["fence"] = [[-50, -5], [50, -5], [50, 50], [10, 50], [10, 10], [-10, 10], [-10, 50], [-50, 50], [-50, -5]]
    rig.survivor("1-01", [30, 40], "Doubtful")
    assert rig.c.dispatcher.needs_loading(rig.now) is False
    assert rig.c.dispatcher.finished(rig.now) is True

    # Normal fence, but battery too low to reach the Doubtful target.
    rig.state["plan"]["fence"] = [[-197, -3], [197, -3], [197, 241], [-197, 241], [-197, -3]]
    rig.state.set_drone("3", battery=5)
    assert rig.c.dispatcher.needs_loading(rig.now) is False
    assert rig.c.dispatcher.finished(rig.now) is True

    # With full battery and a safe Doubtful target, reload IS offered.
    rig.state.set_drone("3", battery=100)
    assert rig.c.dispatcher.needs_loading(rig.now) is True
    assert rig.c.dispatcher.finished(rig.now) is False


def test_restart_of_the_x8_includes_doubtful_not_found_nodes(rig):
    rig.started("1", "3")
    finish_search(rig)
    rig.state.update({"stage": "Done", "ended_at": rig.now, "finish_reason": "all work done"})
    rig.send("checks", drone="3", items=dict.fromkeys(READY_ITEMS, True))
    rig.send("video", drone="3")
    for link in ("wifi", "lora"):
        rig.status("3", link=link, state="Ready", armed=False, battery=80, kits=1)

    assert "nobody is waiting for a kit" in rig.c.restart_problems("3", rig.now)

    rig.survivor("1-01", [60, 60], "Doubtful", job="NotFound", not_found_at=rig.now)
    assert rig.c.restart_problems("3", rig.now) == []
    rig.send("restart", drone="3")
    assert rig.job("1-01") == "Open" and rig.c.stage == "Running"


def test_full_mission_with_no_picture_model_delivers_to_doubtful_last(tmp_path):
    gps = load_kml(Path(__file__).parent / "data" / "reference.kml")
    plan = make_real_plan(boundary_to_metres(gps, ORIGIN), ORIGIN, *load_mission_bundle())
    w = World(plan, tmp_path, spread(3, 1))
    real_look = w.look
    real_take = w.take

    def look_without_model(scout, heading):
        before = len(w.reports)
        real_look(scout, heading)
        # Drop laptop picture verdicts so every report becomes Doubtful.
        w.reports[before:] = [m for m in w.reports[before:] if m["type"] != "picture_result"]

    def take_checking_order(c):
        if c["type"] == "targets":
            assert not w.gcs.strips.searching(w.now)
            assert all(s["status"] != "New" for s in w.gcs.survivors.all.values())
            assert all(w.gcs.survivors.all[t["id"]]["status"] == "Doubtful" for t in c["targets"])
        real_take(c)

    w.look = look_without_model
    w.take = take_checking_order
    w.start()
    report = w.finish()
    assert report["finish_reason"] == "all work done"
    assert report["kits_delivered"] == 3 and all(p["kits"] == 1 for p in w.people)
    assert all(
        s["status"] == "Confirmed" and s["node"] and s["laptop_detected"] is None
        for s in report["survivors"]
    )


def test_rejected_and_unchecked_ones_have_their_own_count(rig):
    rig.started("1")
    found(rig, "1-04", T0, x=60, y=60)
    found(rig, "1-07", T0, x=60, y=100)
    found(rig, "1-09", T0, x=60, y=140)
    rig.send("picture", report="1-04", path="a.jpg", time=T0)
    rig.send("picture_result", report="1-04", person=False, time=T0)
    rig.wait(4)
    rig.send("picture_result", report="1-09", person=True, time=T0)
    s = rig.state["survivors"]
    assert (s["1-04"]["number"], s["1-04"]["rejected"]) == (1, True)
    assert (s["1-07"]["number"], s["1-07"].get("rejected", False)) == (2, False)
    assert s["1-09"]["node"] == 1 and not s["1-09"].get("rejected")
    rig.send("picture_result", report="1-07", person=False, time=T0)  # a late answer
    assert (s["1-07"]["number"], s["1-07"]["rejected"]) == (2, True)
    rig.send("picture_result", report="1-04", person=True, time=T0 + 1)
    assert s["1-04"]["node"] == 2 and s["1-04"]["rejected"] is False


def test_picture_of_a_report_near_the_pad_is_still_checked_when_the_same_id_is_seen_further_away(rig):
    rig.started("1")
    rig.send("picture", report="1-04", path="a.jpg", time=T0)
    found(rig, "1-04", T0, x=1, y=1)
    assert not rig.state["survivors"] and not rig.c.survivors.pending_checks()  # the team at the pad costs no check
    found(rig, "1-04", T0 + 10, x=6, y=6)
    assert [c[:2] for c in rig.c.survivors.pending_checks()] == [("1-04", "a.jpg")]
