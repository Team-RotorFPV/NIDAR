"""Whole-mission timing and battery simulator for RescueSwarm.

    python sim/mission_sim.py            all scenarios
    python sim/mission_sim.py --runs 50  quicker

It tests the plan, not the flying: it uses the numbers in config/ and random
survivor positions. Every survivor in view is found, wind is calm and nothing
breaks unless the scenario says so. Results are estimates until the config
files hold flight-test values.
"""
import argparse
import math
import pathlib
import random
import statistics as st
from concurrent.futures import ProcessPoolExecutor

import yaml

CFG = pathlib.Path(__file__).resolve().parent.parent / "config"
FIELD_W, FIELD_H, PAD = 400.0, 250.0, (0.0, 6.0)   # reference arena, pad at the near edge
DT = 0.5
TURN_S = 6.0          # slow down, shift one strip, speed up
LEG_S = 3.0           # extra time per flight leg for speeding up and slowing down
CONFIRM_S = 3.0       # picture check on the laptop
SEARCH_S, SEARCH_P = 20.0, 0.15
LOAD_S = 45.0         # assumed time to swap the magazine
COUNTDOWN_S = 10.0


def load(name):
    return yaml.safe_load((CFG / name).read_text(encoding="utf-8"))


def dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


class Drone:
    def __init__(self, cfg, kits=0):
        self.c, self.kits = cfg, kits
        self.used_pct = self.air_s = 0.0
        self.pos, self.state, self.t = PAD, "pad", 0.0
        self.job = None
        self.low_return = False

    def pct(self, seconds):
        return self.c["battery_pct_per_min"] * seconds / 60.0

    @property
    def batt(self):
        return 100.0 - self.used_pct

    def fly_s(self, a, b):
        return dist(a, b) / self.c["speed_mps"] + LEG_S

    def land_s(self):
        h = self.c["height_m"]
        return 5 + 5 + max(h - 10, 0) / 1.5 + 10 / 0.5 + 3

    def home_pct(self, wait):
        return self.pct(self.fly_s(self.pos, PAD) + wait + self.land_s())


def route(start, pts, n):
    """Short open route through at most n points, then back to the pad."""
    best = None
    for first in pts:
        left, seq, here = [p for p in pts if p is not first], [first], first["pos"]
        while left and len(seq) < n:
            nxt = min(left, key=lambda p: dist(here, p["pos"]))
            left.remove(nxt)
            seq.append(nxt)
            here = nxt["pos"]
        length = dist(start, first["pos"]) + dist(here, PAD) + sum(
            dist(a["pos"], b["pos"]) for a, b in zip(seq, seq[1:]))
        if best is None or length < best[0]:
            best = (length, seq)
    return best[1]


def simulate(seed, survivors=10, missing=None, kits_in_weight=None, trace=None, **override):
    rng = random.Random(seed)
    m = {**load_cached("mission.yaml"), **override}
    nine, seven, x8c = (dict(load_cached(f"drone_{n}.yaml")) for n in ("9inch", "7inch", "x8"))
    x8c["speed_mps"] = m.get("x8_speed_mps", x8c["speed_mps"])
    scouts = [Drone(nine), Drone(seven)]
    x8 = Drone(x8c, m["kits_per_load"])

    people = [dict(pos=(rng.uniform(-FIELD_W / 2, FIELD_W / 2), rng.uniform(1, FIELD_H - 1)),
                   seen=None, done=None) for _ in range(survivors)]
    n = math.ceil(FIELD_W / 2 / m["strip_spacing_m"])
    w = FIELD_W / 2 / n
    strips = [[dict(x=side * w * (i + .5), up=i % 2 == 0, own=s) for i in range(n)]
              for s, side in enumerate((1, -1))]           # near the pad first
    pad, pad_until, low_clash = None, 0.0, 0
    trips, swaps, swapping = 0, 0, False
    hover_from = None
    t = 0.0
    if missing is not None:
        scouts[missing].state = "absent"

    def ends(s):
        lo, hi = m["strip_end_margin_m"], FIELD_H - m["strip_end_margin_m"]
        return ((s["x"], lo), (s["x"], hi)) if s["up"] else ((s["x"], hi), (s["x"], lo))

    def next_strip(i):
        if strips[i]:
            return strips[i].pop(0)
        other = strips[1 - i]
        idle = scouts[1 - i].state in ("absent", "landed", "home", "wait", "land")
        if len(other) >= (1 if idle else 2):
            return other.pop()
        return None

    def searching():
        return any(d.state in ("pad", "climb", "goto", "strip") for d in scouts)

    while t < 2400:
        t += DT
        for d in scouts + [x8]:
            if d.state not in ("pad", "absent", "landed", "loading"):
                d.used_pct += d.pct(DT)
                d.air_s += DT
        if pad and t >= pad_until:
            pad = None

        # scouts
        for i, d in enumerate(scouts):
            if d.state == "pad":
                first = all(o.state != "pad" for o in scouts[:i])
                if first and pad is None:
                    up = d.c["height_m"] / m["climb_mps"]
                    d.state, d.t = "climb", t + up
                    pad, pad_until = d, t + up + m["pad_clear_m"] / d.c["speed_mps"]
            elif d.state in ("climb", "goto", "strip"):
                if d.state == "strip":
                    a, b = d.job["a"], d.job["b"]
                    k = min(1.0, 1 - (d.t - t) / d.job["len"])
                    d.pos = (a[0], a[1] + (b[1] - a[1]) * k)
                    for p in people:
                        if p["seen"] is None and abs(p["pos"][0] - a[0]) <= w / 2 + .01 \
                                and abs(p["pos"][1] - d.pos[1]) < 8:
                            p["seen"] = t + CONFIRM_S
                if d.batt <= m["battery_low_pct"] + d.home_pct(m["wait_allowance_s"]):
                    if d.job:
                        strips[d.job["s"]["own"]].insert(0, d.job["s"])
                    d.job, d.low_return = None, True
                    d.state, d.t = "home", t + d.fly_s(d.pos, PAD)
                elif t >= d.t:
                    if d.state == "goto":
                        d.state, d.t = "strip", t + d.job["len"]
                    else:
                        s = next_strip(i)
                        if s is None:
                            d.job = None
                            d.state, d.t = "home", t + d.fly_s(d.pos, PAD)
                        else:
                            a, b = ends(s)
                            if dist(d.pos, b) < dist(d.pos, a):
                                a, b = b, a
                            go = max(TURN_S, d.fly_s(d.pos, a))
                            d.job = dict(s=s, a=a, b=b, len=dist(a, b) / d.c["speed_mps"])
                            d.state, d.t, d.pos = "goto", t + go, a
            elif d.state == "home" and t >= d.t:
                d.state, d.pos = "wait", PAD
            elif d.state == "land" and t >= d.t:
                d.state = "landed"

        # X8
        waiting = [p for p in people if p["seen"] and p["seen"] <= t and p["done"] is None]
        allow = m["x8_wait_allowance_s"]

        def feasible(p):
            s = x8.fly_s(x8.pos, p["pos"]) + m["deliver_s"] + dist(p["pos"], PAD) / x8.c["speed_mps"] \
                + LEG_S + allow + x8.land_s()
            return x8.batt - x8.pct(s) >= m["battery_low_pct"]

        found = sum(p["seen"] is not None and p["seen"] <= t for p in people)
        if x8.state == "pad" and waiting and pad is None and (
                trips or found >= m["x8_launch_found"] or not searching()):
            trips += 1
            x8.state, x8.t = "climb", t + x8.c["height_m"] / m["climb_mps"] + 4
            pad, pad_until = x8, x8.t
        elif x8.state in ("climb", "go", "free", "hover", "xhome", "wait") and (
                x8.state in ("free", "hover") or t >= x8.t or x8.state == "wait"):
            if x8.state == "go":
                x8.pos = x8.job["pos"]
                extra = SEARCH_S if rng.random() < SEARCH_P else 0
                x8.state, x8.t = "deliver", t + m["deliver_s"] + extra
            else:
                at_pad = x8.state in ("xhome", "wait")
                if at_pad:
                    x8.pos = PAD
                can = [p for p in waiting if feasible(p)] if x8.kits else []
                if can:
                    x8.job = route(x8.pos, can, x8.kits)[0]
                    x8.state, x8.t, hover_from = "go", t + x8.fly_s(x8.pos, x8.job["pos"]), None
                elif at_pad:
                    x8.state = "wait"
                else:
                    stay = searching() and x8.kits >= 3 and not waiting
                    hover_from = hover_from or t
                    if stay and t - hover_from < m["hover_limit_s"]:
                        x8.state = "hover"
                    else:
                        x8.state, x8.t = "xhome", t + x8.fly_s(x8.pos, PAD)
                        hover_from = None
        elif x8.state == "deliver" and t >= x8.t:
            x8.job["done"] = t
            x8.kits -= 1
            x8.state = "free"
        elif x8.state == "land" and t >= x8.t:
            x8.state, x8.t = "onpad", t
        elif x8.state == "onpad":
            more = waiting or searching()
            left = survivors - sum(p["done"] is not None for p in people) if searching() else len(waiting)
            need = x8.pct(min(left, m["kits_per_load"]) * (m["deliver_s"] + 18) + 60 + allow + x8.land_s())
            swap = m["swap_battery"] == "always" or (
                m["swap_battery"] == "if_needed" and x8.batt - need < m["battery_low_pct"])
            enough = swap or x8.batt - x8.pct(
                60 + allow + m["deliver_s"] + x8.land_s()) > m["battery_low_pct"]
            if not more or not enough:
                x8.state = "landed"
            else:
                due = any(d.state in ("home", "wait", "land") or
                          (d.state in ("goto", "strip") and not strips[i] and len(strips[1 - i]) < 2
                           and d.t - t + d.fly_s(d.pos, PAD) < LOAD_S + COUNTDOWN_S)
                          for i, d in enumerate(scouts))
                if pad is None and not due:
                    x8.state, x8.t = "loading", t + COUNTDOWN_S + (
                        m["swap_battery_s"] if swap else LOAD_S)
                    swapping = swap
                    pad, pad_until = "loading", x8.t
                else:
                    pass    # a scout is due, so nobody goes on the pad
        elif x8.state == "loading" and t >= x8.t:
            x8.kits = m["kits_per_load"]
            if swapping:
                swaps += 1
                x8.used_pct = 0.0
            x8.state = "pad"

        # landing permission, lowest battery first
        if pad is None:
            queue = [d for d in scouts + [x8] if d.state == "wait"]
            if queue:
                d = min(queue, key=lambda q: (q is not x8, q.batt))    # X8 first, then lowest battery
                d.state, d.t = "land", t + d.land_s()
                pad, pad_until = d, d.t
        low_clash += sum(d.state == "wait" and d.batt <= m["battery_low_pct"] for d in scouts + [x8])

        if trace is not None:
            for d in scouts + [x8]:
                if not trace or next((e[2] for e in reversed(trace) if e[1] == d.c["name"]), None) != d.state:
                    trace.append((t, d.c["name"], d.state))

        if all(d.state in ("landed", "absent") for d in scouts) and (
                x8.state == "landed" or (x8.state == "pad" and not waiting and not searching())):
            break

    done = [p["done"] for p in people if p["done"]]
    return dict(end=t / 60, found=sum(p["seen"] is not None for p in people), kits=len(done),
                last_kit=max(done, default=0) / 60,
                last_seen=max((p["seen"] for p in people if p["seen"]), default=0) / 60,
                x8_air=x8.air_s / 60, x8_batt=x8.batt, s9=scouts[0].batt, s7=scouts[1].batt,
                forced=low_clash > 0, swaps=swaps)


_cache = {}


def load_cached(name):
    return _cache.setdefault(name, load(name))


FAST = dict(deliver_s=35, x8_speed_mps=10)
SWAP = dict(swap_battery="if_needed")
SCENARIOS = {
    "1. Plan as written, 10 survivors": {},
    "2. X8 battery swapped with the kits when needed": SWAP,
    "3. Delivery in 35 s and X8 at 10 m/s": FAST,
    "4. 2 and 3 together": {**SWAP, **FAST},
    "5. Same as 3, only 6 survivors": dict(FAST, survivors=6),
    "6. Same as 3, 7-inch scout never launches": dict(FAST, missing=1),
    "7. Same as 3, 9-inch scout never launches": dict(FAST, missing=0),
    "8. Same as 4, 7-inch scout never launches": {**SWAP, **FAST, "missing": 1},
}


def run(job):
    title, runs = job
    kw = SCENARIOS[title]
    r = [simulate(s, **kw) for s in range(runs)]
    want = kw.get("survivors", 10)

    def col(k):
        return [x[k] for x in r]
    end = sorted(col("end"))
    return "\n".join([
        "", title,
        f"  kits delivered  {st.mean(col('kits')):4.1f} of {want}, all of them in {100 * st.mean(x['kits'] == want for x in r):.0f} % of runs",
        f"  mission end     {st.mean(end):4.1f} min average, {end[int(.95 * (runs - 1))]:.1f} in the slow 5 %, under 15 min in {100 * st.mean(e <= 15 for e in end):.0f} %",
        f"  search done     {st.mean(col('last_seen')):4.1f} min,  last kit {st.mean(col('last_kit')):.1f} min",
        f"  X8              {st.mean(col('x8_air')):4.1f} min in the air, lands with {st.mean(col('x8_batt')):.0f} % ({min(col('x8_batt')):.0f} % worst), battery swapped in {100 * st.mean(x > 0 for x in col('swaps')):.0f} %",
        f"  scouts land at  9-inch {st.mean(col('s9')):.0f} %, 7-inch {st.mean(col('s7')):.0f} %",
    ])


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", type=int, default=300)
    runs = ap.parse_args().runs
    with ProcessPoolExecutor(4) as pool:
        for text in pool.map(run, [(title, runs) for title in SCENARIOS]):
            print(text)
