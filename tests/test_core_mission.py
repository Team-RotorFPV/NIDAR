"""Whole missions against simulated drones that follow DIAGRAMS.md 2.3 and 2.4, with injected time.

The drones only know what reaches them over the simulated links. Every step checks that nobody shares
the pad, nobody leaves the fence, and nobody gets two kits.
"""

import math
import random
from pathlib import Path

import pytest

from gcs.kml_loader import boundary_to_metres, load_kml
from gcs.mission_control import READY_ITEMS, MissionControl
from gcs.mission_state import MissionState
from gcs.planner import make_plan
from shared.geo import distance, is_inside
from shared.settings import load_mission_bundle

ORIGIN = [-35.363261, 149.165230]
T0 = 1_800_000_000.0
DT = 0.5
PAD = [0.0, 0.0]
AIRBORNE_OVER_PAD_M = 8.0


@pytest.fixture(scope="session")
def plan():
    gps = load_kml(Path(__file__).parent / "data" / "reference.kml")
    return make_plan(boundary_to_metres(gps, ORIGIN), ORIGIN, *load_mission_bundle())


class FakeDrone:
    def __init__(self, world, d):
        self.w, self.d, self.cfg = world, d, world.plan["drones"][d]
        self.pos, self.height, self.battery = list(PAD), 0.0, 100.0
        self.state, self.armed, self.mode, self.wait = "Ready", False, "AUTO", 0.0
        self.present, self.arms, self.error = True, True, None
        self.strip, self.on_strip, self.list, self.plan_number, self.done = None, False, [], None, []
        self.targets, self.list_number, self.target, self.kits = [], None, None, 5 if d == "3" else None
        self.served, self.heard, self.results = [], world.now, {}
        self.restarting = 0.0

    # Orders

    def receive(self, c):
        if c["id"] in self.results:  # already handled, only confirm again
            return self.results[c["id"]]
        self.results[c["id"]] = answer = getattr(self, "do_" + c["type"])(c) or "ok"
        return answer

    def do_launch(self, c):
        if self.state != "Ready":
            return f"not possible in {self.state}"
        self.state, self.wait = "TakingOff", 1.0

    def do_strip_list(self, c):
        self.plan_number = c["plan_number"]
        self.list = [n for n in c["strips"] if n != self.strip]
        if self.list and self.state in ("NoStrips", "WaitingToLand"):
            self.state, self.strip = "Searching", None

    def do_targets(self, c):
        self.list_number, self.targets = c["list_number"], list(c["targets"])
        if self.targets and self.state in ("Hovering", "WaitingToLand"):
            self.state = "Flying"

    def do_go_wait(self, c):
        if not self.armed:
            return "on the ground"
        if self.state == "Delivering":
            self.home_after = True
        elif self.state != "Landing":
            self.go_home()

    do_return_all = do_go_wait

    def do_land(self, c):
        if self.state != "WaitingToLand":
            return f"not possible in {self.state}"
        self.state, self.mode = "Landing", "RTL"

    def do_hold(self, c):
        if self.state != "Landing" or self.height <= 10:
            return "too low"
        self.state, self.mode = "WaitingToLand", "GUIDED"

    def do_land_all(self, c):
        self.mode = "LAND"

    def do_kits(self, c):
        if self.armed:
            return "armed"
        self.kits, self.state = c["count"], "Ready"

    def do_full_state(self, c):
        served = [{"survivor": i, "x": x, "y": y} for i, x, y in self.served]
        self.w.report(self.d, type="full_state", plan_number=self.plan_number, strips_done=self.done,
                      list_number=self.list_number, kits=self.kits, served=served)

    def go_home(self):
        self.state, self.strip, self.target, self.mode = "WaitingToLand", None, None, "GUIDED"

    # Flying

    def fly(self, to):
        gap, step = distance(self.pos, to), self.cfg["speed_mps"] * DT
        if gap <= step:
            self.pos = list(to)
            return True
        self.pos = [p + (t - p) * step / gap for p, t in zip(self.pos, to)]
        return False

    def step(self):
        if self.armed:
            self.battery -= self.w.state.percent_for(self.d, DT, self.kits or 0)
        if self.mode == "LAND":
            self.descend()
        else:
            getattr(self, "in_" + self.state, lambda: None)()
        if self.state in ("Searching", "NoStrips", "Flying", "Hovering") and self.w.now - self.heard > 30:
            self.go_home()

    def descend(self):
        self.height = max(self.height - (1.5 if self.height > 10 else 0.5) * DT, 0)
        if self.height == 0:
            self.armed, self.state, self.mode = False, "Landed", "AUTO"

    def in_TakingOff(self):
        self.wait -= DT
        if self.wait > 0:
            return
        if not self.arms:
            self.state, self.error = "Locked", "compass not healthy"
            return
        self.armed = True
        self.height = min(self.height + 2.5 * DT, self.cfg["height_m"])
        if self.height == self.cfg["height_m"]:
            self.state = "Flying" if self.d == "3" else "Searching"

    def in_Searching(self):
        if self.strip is None:
            if not self.list:
                self.state, self.wait = "NoStrips", 60.0
                return
            self.strip, self.on_strip = self.list.pop(0), False
        s = self.w.strips[self.strip]
        if not self.on_strip:
            self.on_strip = self.fly(s["start"])
            return
        arrived = self.fly(s["end"])
        self.w.look(self, math.degrees(math.atan2(s["end"][0] - s["start"][0], s["end"][1] - s["start"][1])))
        if arrived:
            covered = self.w.covers(self.d, self.strip)
            if covered:
                self.done.append(self.strip)
            self.w.report(self.d, type="strip_result", strip=self.strip, covered=covered, percent=100 if covered else 60)
            self.strip = None

    def in_NoStrips(self):
        self.wait -= DT
        if self.wait <= 0:
            self.go_home()

    def in_WaitingToLand(self):
        self.mode = "GUIDED"
        arrived = self.fly(self.w.plan["waiting"][self.d])
        minute = {"3": 0, "1": 1, "2": 2}[self.d]
        if arrived and self.w.now - self.heard > 30 and self.w.now // 60 % 3 == minute and self.w.now % 60 < 10:
            self.state, self.mode = "Landing", "RTL"

    def in_Landing(self):
        if self.fly(PAD):
            self.descend()

    in_Returning = in_Landing

    def in_Flying(self):
        self.targets = [t for t in self.targets if t["id"] not in {i for i, _, _ in self.served}]
        if not self.targets or not self.kits:
            self.target, self.state = None, "Hovering"
            return
        self.target = self.targets[0]["id"]
        if self.fly([self.targets[0]["x"], self.targets[0]["y"]]):
            self.state, self.wait, self.home_after = "Delivering", 46.0, False

    in_Hovering = lambda self: setattr(self, "state", "Flying" if self.targets else "Hovering")

    def in_Delivering(self):
        self.wait -= DT
        if self.wait > 0:
            return
        near = [p for p in self.w.people if distance(p["pos"], self.pos) < 10]
        person = min(near, key=lambda p: distance(p["pos"], self.pos), default=None)
        target = self.targets.pop(0)["id"]
        if person is None or person["kits"]:
            result = "nobody_found"
            self.w.report("3", type="delivery", survivor=target, result=result)
        else:
            person["kits"] += 1
            self.kits -= 1
            self.served.append((target, *person["pos"]))
            self.w.report("3", type="delivery", survivor=target, result="delivered",
                          x=person["pos"][0], y=person["pos"][1], kits_left=self.kits)
        self.target, self.state = None, "Flying"
        if self.home_after:
            self.go_home()


class World:
    """The links repeat every message until it got through, like links.py will."""

    def __init__(self, plan, folder, people=(), loss=0.0, seed=1):
        self.plan, self.folder, self.now, self.rng, self.loss = plan, folder, T0, random.Random(seed), loss
        self.strips = {s["number"]: s for s in plan["strips"]}
        self.people = [{"pos": list(p), "kits": 0, "seen": {}} for p in people]
        self.commands, self.reports, self.log = [], [], []
        self.links_up = {d: True for d in "123"}
        self.uncovered, self.person_at_pad, self.load_s = set(), None, 45.0
        self.gcs_up, self.counter = True, 0
        self.gcs = MissionControl(folder)
        self.gcs.state.save = lambda: None  # saving is tested in test_core.py, here it only costs time
        self.drones = {d: FakeDrone(self, d) for d in "123"}
        self.send({"type": "plan", "plan": plan})

    @property
    def state(self):
        return self.gcs.state

    def send(self, event):
        for c in self.gcs.handle(event, self.now):
            self.take(c)

    def take(self, c):
        self.log.append((self.now - T0, c))
        if c["type"] == "land" and c["drone"] != "3":  # the X8 goes first
            assert not self.gcs.pad._is_waiting("3", self.now)
        self.commands = [x for x in self.commands if x["id"] not in c["cancels"]]
        if c["id"]:
            self.commands.append(c)

    def report(self, d, **message):
        self.reports.append({"drone": d, **message})

    def covers(self, d, strip):
        if strip in self.uncovered:
            self.uncovered.remove(strip)
            return False
        return True

    def look(self, scout, heading):
        """Report each person once, at the moment they are closest to the middle of the image."""
        if scout.d in self.blind:
            return
        h = math.radians(heading)
        for person in self.people:
            dx, dy = (a - b for a, b in zip(person["pos"], scout.pos))
            right, ahead = dx * math.cos(h) - dy * math.sin(h), dx * math.sin(h) + dy * math.cos(h)
            px, py = 640 + right / scout.height * scout.cfg["camera"]["focal_px"], 360 - ahead / scout.height * scout.cfg["camera"]["focal_px"]
            if scout.d in person["seen"] or not (0 <= px < 1280 and 0 <= py < 720) or ahead > 2:
                continue
            person["seen"][scout.d] = self.now
            self.counter += 1
            rid = f"{scout.d}-{self.counter:02d}"
            self.report(scout.d, type="person", id=rid, time=self.now, confidence=0.8, x=scout.pos[0], y=scout.pos[1],
                        height=scout.height, heading=heading, roll=0.0, pitch=0.0, px=px, py=py)
            self.reports.append({"type": "picture", "report": rid, "path": f"{rid}.jpg", "time": self.now})
            self.reports.append({"type": "picture_result", "report": rid, "person": True, "time": self.now})

    blind = ()

    def got_through(self, d):
        return self.gcs_up and self.links_up[d] and self.rng.random() >= self.loss

    def step(self):
        self.now += DT
        for d, drone in self.drones.items():
            if not drone.present:
                continue
            drone.step()
            for c in [c for c in self.commands if c["drone"] == d]:
                if self.got_through(d):
                    answer = drone.receive(c)
                    drone.heard = self.now
                    if self.got_through(d):
                        self.commands.remove(c)
                        self.send({"type": "confirmed", "drone": d, "id": c["id"]} if answer == "ok" else
                                  {"type": "refused", "drone": d, "id": c["id"], "reason": answer})
            if self.got_through(d):
                drone.heard = self.now
                for link in ("lora", "wifi"):
                    self.send({"type": "status", "drone": d, "link": link, "two_way": True, "state": drone.state,
                               "mode": drone.mode, "x": drone.pos[0], "y": drone.pos[1], "height": drone.height,
                               "battery": drone.battery, "armed": drone.armed, "pilot": False, "error": drone.error,
                               "health": {}, "strip": drone.strip, "plan_number": drone.plan_number,
                               "target": drone.target, "list_number": drone.list_number, "kits": drone.kits})
                if drone.state == "Ready":
                    self.send({"type": "checks", "drone": d, "items": {name: True for name in READY_ITEMS}})
                    self.send({"type": "video", "drone": d})
                    if self.state.drone(d)["verified"] is None:
                        self.send({"type": "verified", "drone": d, "checksum": self.plan["checksum"],
                                   "fence": True, "mission": True, "setup": True})
        for message in list(self.reports):
            if self.got_through(message.get("drone", "1")):
                self.reports.remove(message)
                self.send(message)
        if self.gcs_up:
            for c in self.gcs.tick(self.now):
                self.take(c)
        self.operator()
        self.check()

    def operator(self):
        user = self.gcs.pad.user
        if self.person_at_pad is None and user and user["why"] == "Loading" and self.gcs.pad.safe_to_load(self.now):
            self.person_at_pad = self.now
        if self.person_at_pad and (self.gcs.pad.alarm or self.now - self.person_at_pad > self.load_s):
            loaded = not self.gcs.pad.alarm
            self.person_at_pad = None
            if loaded:
                self.send({"type": "loaded", "added": min(5, self.gcs.dispatcher.kits_at_base())})

    def check(self):
        low = [d for d, x in self.drones.items()
               if x.armed and distance(x.pos, PAD) < AIRBORNE_OVER_PAD_M and x.height < x.cfg["height_m"]]
        assert len(low) <= 1, f"{low} share the pad at {self.now - T0}"
        assert not (low and self.person_at_pad), f"{low} over a person at {self.now - T0}"
        assert all(is_inside([x.pos], self.plan["fence"]) for x in self.drones.values())
        assert all(p["kits"] <= 1 for p in self.people)

    def run(self, seconds=None, until=None):
        end = self.now + (seconds if seconds is not None else 2400)
        while self.now < end:
            self.step()
            if until and until():
                return
        assert until is None, f"never happened, {self.state['messages'][-8:]}"

    def start(self):
        self.run(until=lambda: self.gcs.stage == "Ready" and not any(
            self.gcs.ready_check(d, self.now) for d, x in self.drones.items() if x.present))
        self.send({"type": "start"})
        assert self.gcs.stage == "Running"

    def finish(self):
        self.run(until=lambda: self.gcs.stage == "Done")
        assert not any(x.armed for x in self.drones.values() if x.present)
        return self.gcs.report()


def spread(n, seed):
    rng = random.Random(seed)
    people = []
    while len(people) < n:
        p = [rng.uniform(-195, 195), rng.uniform(1, 239)]
        if distance(p, PAD) > 8 and all(distance(p, q) > 12 for q in people):
            people.append(p)
    return people


@pytest.mark.parametrize("seed", range(3))
def test_normal_mission_finds_and_serves_everyone(plan, tmp_path, seed):
    w = World(plan, tmp_path, spread(6, seed))
    w.start()
    report = w.finish()
    assert report["finish_reason"] == "all work done"
    assert report["kits_delivered"] == 6 and all(p["kits"] == 1 for p in w.people)
    assert set(report["strips"].values()) == {"Done"}
    assert report["mission_s"] < 20 * 60
    assert (tmp_path / "report.json").exists()
    launches = [c["drone"] for _, c in w.log if c["type"] == "launch"]
    assert launches[:2] == ["1", "2"] and "3" in launches
    assert len([c for _, c in w.log if c["type"] == "strip_list"]) < 15
    assert len([c for _, c in w.log if c["type"] == "targets"]) < 15


def test_survivor_so_close_that_the_x8_never_leaves_the_pad_circle(plan, tmp_path):
    w = World(plan, tmp_path, [[7.0, 9.0], [60.0, 120.0]])
    w.start()
    report = w.finish()
    assert report["kits_delivered"] == 2 and report["finish_reason"] == "all work done"
    assert w.drones["2"].battery < 90  # it got the pad as well


@pytest.mark.parametrize("seed", range(3))
def test_links_that_lose_most_messages(plan, tmp_path, seed):
    w = World(plan, tmp_path, spread(5, seed + 10), loss=0.6, seed=seed)
    w.start()
    report = w.finish()
    assert report["kits_delivered"] == 5
    assert set(report["strips"].values()) == {"Done"}


def test_one_scout_searches_everything_when_the_other_does_not_arm(plan, tmp_path):
    w = World(plan, tmp_path, spread(3, 4))
    w.drones["2"].arms = False
    w.start()
    report = w.finish()
    assert set(report["strips"].values()) == {"Done"}
    assert report["kits_delivered"] == 3
    taken = [c["strips"] for _, c in w.log if c["type"] == "strip_list" and c["drone"] == "1"][1:]
    assert all(len(strips) == 1 for strips in taken)  # one at a time


def test_fixed_scout_launches_late_with_the_strips_that_are_left(plan, tmp_path):
    w = World(plan, tmp_path)
    w.drones["2"].arms = False
    w.start()
    w.run(120)
    assert w.state.drone("2")["launch"]["state"] == "NotLaunched"
    w.drones["2"].arms, w.drones["2"].state, w.drones["2"].error = True, "Ready", None
    w.run(3)
    w.send({"type": "launch", "drone": "2"})
    pressed = w.now
    w.run(until=lambda: w.drones["2"].armed)
    assert w.now - pressed >= 10  # the countdown
    report = w.finish()
    assert set(report["strips"].values()) == {"Done"}


def test_strip_that_was_not_covered_is_flown_again(plan, tmp_path):
    w = World(plan, tmp_path)
    w.uncovered = {3}
    w.start()
    report = w.finish()
    assert report["strips"]["3"] == "Done"
    assert w.state["strips"]["3"]["failed"] == 1


def test_scout_lost_for_good_frees_its_strips_and_its_minute(plan, tmp_path):
    w = World(plan, tmp_path, spread(4, 7))
    w.start()
    w.run(150)
    w.links_up["2"] = False
    w.run(32)
    assert w.state.drone("2")["lost"]
    assert not w.gcs.strips.owned("2", "Assigned", "Flying")
    w.run(until=lambda: w.gcs.strips.finished())
    w.links_up["2"] = True  # it has landed in its own minute by now and can say so
    report = w.finish()
    assert report["kits_delivered"] == 4


def test_x8_goes_on_with_its_kits_after_a_scout_is_lost_for_good(plan, tmp_path):
    w = World(plan, tmp_path, spread(5, 2))
    w.start()
    w.run(until=lambda: w.gcs.survivors.delivered() >= 1)
    w.links_up["2"] = False
    w.run(until=lambda: w.state.drone("2")["lost"])
    w.run(until=lambda: w.drones["3"].state in ("Flying", "Hovering"))
    w.drones["3"].go_home()  # for whatever reason, with kits aboard
    w.run(until=lambda: not w.drones["3"].armed)
    w.drones["3"].state = "Ready"  # as the drone program says as soon as it is disarmed
    kits, delivered = w.drones["3"].kits, w.gcs.survivors.delivered()
    assert kits > 0
    w.run(until=lambda: w.gcs.survivors.delivered() > delivered)
    assert w.drones["3"].kits == kits - 1 and w.person_at_pad is None


def test_scout_back_after_40_seconds_goes_on_searching(plan, tmp_path):
    w = World(plan, tmp_path)
    w.start()
    w.run(100)
    w.links_up["1"] = False
    w.run(40)
    w.links_up["1"] = True
    w.run(until=lambda: w.drones["1"].state == "Searching")
    assert set(w.finish()["strips"].values()) == {"Done"}


def test_x8_lost_around_a_delivery_never_gives_a_second_kit(plan, tmp_path):
    w = World(plan, tmp_path, spread(5, 3))
    w.start()
    w.run(until=lambda: w.drones["3"].state == "Delivering")
    w.links_up["3"] = False
    w.run(80)
    w.links_up["3"] = True
    report = w.finish()
    assert report["kits_delivered"] == 5


@pytest.mark.parametrize("when", [4, 30, 170, 300, 420])
def test_gcs_restart_in_the_middle(plan, tmp_path, when):
    w = World(plan, tmp_path, spread(4, 5), loss=0.3)
    w.start()
    w.run(when)
    MissionState.save(w.state)
    w.gcs_up = False
    w.run(8)
    w.commands = []  # the links forgot everything too
    w.gcs.log.close()
    w.gcs = MissionControl(tmp_path)
    w.gcs.state.save = lambda: None
    assert w.gcs.restored
    w.gcs.recover(w.now)
    w.gcs_up = True
    assert w.gcs.stage == "Recovering"
    before = len(w.log)
    for c in w.gcs.tick(w.now):
        w.take(c)
    assert {c["type"] for _, c in w.log[before:]} == {"full_state"}
    report = w.finish()
    assert report["kits_delivered"] == 4
    assert set(report["strips"].values()) == {"Done"}


def test_return_all_lands_everyone_in_turn(plan, tmp_path):
    w = World(plan, tmp_path, spread(5, 2))
    w.start()
    w.run(until=lambda: w.drones["3"].armed)
    w.run(60)
    before = len(w.log)
    w.send({"type": "return_all"})
    report = w.finish()
    assert report["finish_reason"] == "return all"
    after = [c for _, c in w.log[before:]]
    assert {c["type"] for c in after} <= {"return_all", "land", "cancel", "full_state"}
    assert sorted(c["drone"] for c in after if c["type"] == "land") == ["1", "2", "3"]


def test_land_all_now_reaches_every_drone_in_the_air(plan, tmp_path):
    w = World(plan, tmp_path, spread(5, 2))
    w.start()
    w.run(until=lambda: w.drones["3"].armed)
    w.run(40)
    w.check = lambda: None  # they land where they are
    w.send({"type": "land_all"})
    w.run(until=lambda: w.gcs.stage == "Done")
    assert {c["drone"] for _, c in w.log if c["type"] == "land_all"} == {"1", "2", "3"}


def test_time_limit_brings_everyone_to_the_waiting_points_by_26_minutes(plan, tmp_path):
    w = World(plan, tmp_path, spread(8, 6))
    w.drones["1"].present = False
    w.run(5)
    w.send({"type": "start"})
    w.state.update({"started_at": w.now - 1000})  # the same mission, 1000 s later on the clock
    w.run(until=lambda: w.gcs.stage == "Finishing" or w.gcs.state.elapsed(w.now) > 1570)
    w.run(until=lambda: all(x.state not in ("Searching", "Flying", "Delivering") for x in w.drones.values()))
    flying = [d for d, x in w.drones.items() if x.armed and x.state == "WaitingToLand"]
    w.run(1560 - w.gcs.state.elapsed(w.now))
    assert all(distance(w.drones[d].pos, plan["waiting"][d]) < 25 for d in flying)
    assert w.finish()["mission_s"] < 1800


def test_pixhawk_return_holds_the_landing_drone(plan, tmp_path):
    w = World(plan, tmp_path)
    w.start()
    w.run(60)
    w.send({"type": "return_all"})
    w.run(until=lambda: any(x.state == "Landing" for x in w.drones.values()))
    landing = next(d for d, x in w.drones.items() if x.state == "Landing")
    other = "2" if landing == "1" else "1"
    x = w.drones[other]
    x.pos, x.height = [100.0, 60.0], x.cfg["height_m"]
    x.state, x.mode = "Returning", "RTL"
    w.run(until=lambda: w.drones[landing].state == "WaitingToLand")
    assert any(c["type"] == "hold" and c["drone"] == landing for _, c in w.log)
    w.finish()
