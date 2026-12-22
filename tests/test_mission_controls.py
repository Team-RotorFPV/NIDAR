"""Pause, resume, continue and restart, with whole simulated missions. World also checks in every step that
two drones never share the pad, nobody leaves the fence and no person gets two kits."""

import json

import pytest

from gcs.planner import new_mission
from tests.test_core_mission import World, plan, spread  # noqa: F401, plan is a fixture
from shared.geo import distance


def strips_flown(w, since=0):
    return [n for t, c in w.log if c["type"] == "strip_list" and t >= since for n in c["strips"]]


def waiting(w, *drones):
    return all(w.drones[d].state == "WaitingToLand" and distance(w.drones[d].pos, w.plan["waiting"][d]) < 1 for d in drones)


def test_pause_all_hovers_and_resume_finishes_everything(plan, tmp_path):
    w = World(plan, tmp_path, spread(6, 1))
    w.start()
    w.run(until=lambda: w.gcs.survivors.delivered() >= 1)
    w.send({"type": "pause"})
    w.run(90)
    assert waiting(w, *[d for d in "123" if w.drones[d].armed]) and w.gcs.stage == "Running"
    done = {n for n, s in w.gcs.strips.all.items() if s["status"] == "Done"}
    battery = w.drones["1"].battery
    w.run(60)
    assert w.drones["1"].armed and w.drones["1"].battery < battery  # hovering is not free
    assert done == {n for n, s in w.gcs.strips.all.items() if s["status"] == "Done"}
    resumed = w.now
    w.send({"type": "resume"})
    report = w.finish()
    assert set(report["strips"].values()) == {"Done"} and report["kits_delivered"] == 6
    assert not done & {str(n) for n in strips_flown(w, resumed - 1_800_000_000)}  # finished strips stay finished


@pytest.mark.parametrize("d", "123")
def test_pause_of_one_drone_leaves_the_others_working(plan, tmp_path, d):
    w = World(plan, tmp_path, spread(5, 2))
    w.start()
    w.run(until=lambda: w.gcs.survivors.delivered() >= 1)
    w.send({"type": "pause", "drone": d})
    w.run(until=lambda: waiting(w, d))
    others = [x for x in "12" if x != d]
    w.run(20)
    assert waiting(w, d) and all(w.drones[x].state != "WaitingToLand" for x in others)
    assert w.gcs.pause_problems(d, w.now) == ["it is paused already"]
    w.send({"type": "resume", "drone": d})
    assert w.finish()["kits_delivered"] == 5


def test_paused_drones_land_before_the_battery_is_low_and_launch_again(plan, tmp_path):
    w = World(plan, tmp_path)
    w.start()
    w.run(until=lambda: w.gcs.has_left_pad("2"))
    for d in "12":
        w.drones[d].battery = 45.0
    w.send({"type": "pause"})
    w.run(until=lambda: not any(x.armed for x in w.drones.values()))
    assert all(w.drones[d].battery > 20 for d in "12") and w.gcs.stage == "Running"
    w.run(30)
    assert not any(x.armed for x in w.drones.values())  # paused on the ground stays on the ground
    for d in "12":
        w.drones[d].battery, w.drones[d].state = 100.0, "Ready"
    w.run(3)
    pressed = w.now
    w.send({"type": "resume"})
    w.run(until=lambda: w.drones["1"].armed)
    assert w.now - pressed >= 10  # people may be there, so a countdown
    assert set(w.finish()["strips"].values()) == {"Done"}


def test_bring_one_drone_home_and_restart_its_part(plan, tmp_path):
    w = World(plan, tmp_path)
    w.start()
    w.run(until=lambda: any(s["status"] == "Done" and s["sector"] == 1 for s in w.gcs.strips.all.values()))
    assert w.gcs.restart_problems("1", w.now) == ["it has to land first"]
    w.send({"type": "pause", "drone": "1", "land": True})
    w.run(until=lambda: not w.drones["1"].armed)
    w.run(1)
    w.drones["1"].state = "Ready"
    w.run(3)
    assert w.gcs.restart_problems("1", w.now) == []
    w.send({"type": "restart", "drone": "1"})
    mine = [s["number"] for s in w.gcs.strips.all.values() if s["sector"] == 1 and s["owner"] != "2"]
    assert w.state.drone("1")["list"] and set(w.state.drone("1")["list"]) <= set(mine)
    assert min(mine) not in w.state.drone("1")["list"]  # it is finished, the drone goes on where it stopped
    assert set(w.finish()["strips"].values()) == {"Done"}


def test_continue_after_return_all_flies_only_what_is_left(plan, tmp_path):
    w = World(plan, tmp_path, spread(6, 3))
    w.start()
    w.run(until=lambda: sum(s["status"] == "Done" for s in w.gcs.strips.all.values()) >= 3)
    w.send({"type": "return_all"})
    w.finish()
    done = {n for n, s in w.gcs.strips.all.items() if s["status"] == "Done"}
    kits = w.gcs.survivors.delivered()
    assert 0 < len(done) < len(w.gcs.strips.all)
    for x in w.drones.values():
        x.state = "Ready"
    w.run(3)
    assert w.gcs.continue_problems(w.now) == []
    at = w.now
    w.send({"type": "continue"})
    assert w.gcs.stage == "Running"
    report = w.finish()
    assert set(report["strips"].values()) == {"Done"} and report["kits_delivered"] == 6 >= kits
    assert not done & {str(n) for n in strips_flown(w, at - 1_800_000_000)}
    for x in w.drones.values():
        x.state = "Ready"
    w.run(3)
    assert w.gcs.continue_problems(w.now) == ["nothing is left to do"]


def test_continue_launches_the_scouts_before_the_x8_is_loaded(plan, tmp_path):
    w = World(plan, tmp_path, spread(6, 3))
    w.start()
    w.run(until=lambda: w.gcs.survivors.delivered() >= 1)
    w.send({"type": "return_all"})
    w.finish()
    for d, x in w.drones.items():
        x.state = "NotReady" if d == "3" else "Ready"  # so it does not continue, but it could be loaded
    w.load_s = 1e9  # nobody presses "Loaded"
    w.run(3)
    w.send({"type": "continue"})
    w.run(120)
    assert any(w.drones[d].armed for d in "12")


def test_new_mission_starts_from_nothing_with_the_same_plan(plan, tmp_path):
    w = World(plan, tmp_path, spread(4, 4))
    w.start()
    w.run(60)
    assert w.gcs.new_mission_problems(w.now) == ["bring all drones home first, with Return all"]
    first = w.finish()
    number = w.state["next_id"]
    w.plan = new_mission(plan)
    assert w.plan["checksum"] != plan["checksum"]
    w.send({"type": "new_mission", "plan": w.plan})
    assert w.gcs.stage == "Planned" and not w.state["survivors"] and w.state["started_at"] is None
    assert json.loads((tmp_path / "report-1.json").read_text())["kits_delivered"] == first["kits_delivered"] == 4
    for x in w.drones.values():  # the upload makes the drones forget too, and people put in batteries and kits
        x.state, x.battery, x.done, x.served, x.targets, x.list, x.strip = "Ready", 100.0, [], [], [], [], None
    w.drones["3"].kits = 5
    for p in w.people:
        p.update(kits=0, seen={})
    w.start()
    report = w.finish()
    assert report["kits_delivered"] == 4 and set(report["strips"].values()) == {"Done"}
    assert min(s["node"] for s in report["survivors"]) == 1 and w.state["next_id"] > number


def test_new_mission_while_a_drone_is_still_lost(plan, tmp_path):
    w = World(plan, tmp_path, spread(3, 1))
    w.start()
    w.run(until=lambda: w.gcs.survivors.delivered() >= 1)
    w.links_up["2"] = False
    w.run(until=lambda: w.state.drone("2")["lost"])
    w.send({"type": "return_all"})
    assert w.gcs.new_mission_problems(w.now) == ["wait until all drones are landed and disarmed"]
    w.run(until=lambda: not any(x.armed for x in w.drones.values()))
    assert w.gcs.stage == "Finishing" and w.gcs.new_mission_problems(w.now) == []
    w.send({"type": "new_mission", "plan": new_mission(w.gcs.state["plan"])})
    assert w.gcs.stage == "Planned" and not w.state.flying("2", w.now)
    assert "not known to be disarmed" in w.gcs.ready_check("2", w.now)


def test_return_all_ends_a_pause(plan, tmp_path):
    w = World(plan, tmp_path)
    w.start()
    w.run(60)
    w.send({"type": "pause"})
    w.run(30)
    w.send({"type": "return_all"})
    w.finish()
    assert all(w.state.drone(d)["paused"] is None for d in "123")


def test_lost_link_during_a_pause_lands_the_drone_in_its_own_minute(plan, tmp_path):
    w = World(plan, tmp_path)
    w.start()
    w.run(until=lambda: w.gcs.has_left_pad("2"))
    w.send({"type": "pause"})
    w.run(40)
    w.links_up["1"] = False
    w.run(until=lambda: not w.drones["1"].armed)
    assert w.drones["2"].armed


def test_gcs_restart_during_a_pause_keeps_the_pause(plan, tmp_path):
    w = World(plan, tmp_path)
    w.start()
    w.run(60)
    w.send({"type": "pause"})
    w.run(40)
    w.gcs.recover(w.now)
    w.run(30)
    assert w.gcs.stage == "Running" and w.state.drone("1")["paused"] == "hover" and waiting(w, "1")
    w.send({"type": "resume"})
    assert set(w.finish()["strips"].values()) == {"Done"}
