"""Decides what the X8 does next (DIAGRAMS.md 3.3)."""

from __future__ import annotations

import math
from functools import cache
from typing import Any, Sequence

from gcs.mission_state import FLYING, PAD, REFUSED_WAIT_S, SCOUTS, X8, MissionState
from gcs.strip_manager import StripManager
from gcs.survivors import OPEN_JOBS, Survivors
from shared.geo import distance

TARGETS_SENT = 3
FULL_TRIES = 2  # after this many failed tries a survivor goes to the end of the list
MOVED_M = 1.0  # a target that moved more than this is sent again
MAX_ROUTE_CANDIDATES = 10  # at most 10 * 2**10 route states

Survivor = dict[str, Any]


class Dispatcher:
    def __init__(self, state: MissionState, strips: StripManager, survivors: Survivors):
        self.state, self.strips, self.survivors = state, strips, survivors
        self._seen: Any = None
        self._shown: Any = None
        self.shown_route: dict[str, list[str]] = {"now": [], "later": []}  # survivor IDs, for the map

    # Deciding

    def decide(self, now: float) -> None:
        """Runs in every loop, but only thinks again when something it depends on has changed."""
        r, x8, launch = self.state.drone(X8), self.state["x8"], self.state.drone(X8)["launch"]["state"]
        flying = launch in FLYING
        user = self.state["pad"]["user"]
        if r["lost"] or r["pilot"] or r.get("paused") or launch in ("NotLaunched", "Aborting", "Unknown", "AssumedFlying"):
            self._seen = None
            return
        if not flying and not x8["cleared"] and not self._goes_without_load(now):
            self._seen = None
            self._go_home(flying)  # cancels a launch without a load that is not needed any more
            return
        busy = r["state"] in ("Delivering", "Landing", "Returning")
        if flying and (busy or (user and user["drone"] == X8 and user["why"] == "Landing")):
            self._seen = None
            return

        searching = self.strips.searching(now) or any(s["status"] == "New" for s in self.survivors.all.values())
        waited_long = self.hover_or_return(0 if x8["hover_since"] is None else now - x8["hover_since"]) == "return"
        seen = [
            r["state"], launch, self.kits(), searching, waited_long, r["list_number"],
            [k for k, at in r["refused"].items() if now - at < REFUSED_WAIT_S],
            [(s["id"], s["status"], s["job"], s["tries"], s["x"], s["y"]) for s in self.survivors.all.values()],
            # Battery and time alone can also put someone out of reach
            [s["id"] for s in self.survivors.all.values() if s["job"] in OPEN_JOBS and self.can_reach_and_return(s, now)],
            self._can_serve_here(now),
        ]
        if seen != self._seen:
            self._seen = seen
            self._choose(flying, searching, waited_long, now)
        if flying and x8["going_home"] and r["state"] in ("Flying", "Hovering"):
            self.state.ensure(X8, "go_wait", now)

    def _choose(self, flying: bool, searching: bool, waited_long: bool, now: float) -> None:
        kits = self.kits()
        confirmed = self.survivors.open("Confirmed")
        if kits == 0:
            return self._go_home(flying)

        route = self._next_route(searching, kits, now)
        if route:
            return self._go(route, flying, searching, now)
        if self.kits_at_base():
            back = confirmed or self.needs_reload(kits, 0) or waited_long
        else:  # nothing to fetch, so it waits in the air for someone it can still reach
            sent_too_far = any(s["job"] != "Open" for s in confirmed)  # it is on its way to someone who got out of reach
            back = sent_too_far or not self._can_serve_here(now)
        if back or not searching:
            return self._go_home(flying)
        if self.state["x8"]["hover_since"] is None and flying:
            self.state.update({"x8": {"hover_since": now}})
        if distance(self.state.position(X8) or PAD, PAD) < self.state.settings["pad_clear_m"]:
            self._go_home(flying)  # it must not hover above the pad

    def _next_route(self, searching: bool, kits: int, now: float) -> list[Survivor]:
        confirmed = self.survivors.open("Confirmed")
        groups = [
            [s for s in confirmed if s["tries"] < FULL_TRIES],
            [s for s in confirmed if s["tries"] >= FULL_TRIES],
        ]
        if not searching:
            doubtful = self.survivors.open("Doubtful")
            groups += [
                [s for s in doubtful if not s.get("rejected")],
                [s for s in doubtful if s.get("rejected")],
            ]
        for group in groups:
            route = self._route([s for s in group if self.can_reach_and_return(s, now)], kits, now)
            if route:
                return route
        return []

    def show_route(self, now: float) -> None:
        """The way the X8 flies now or would fly next, and everyone who has to wait for a later trip. Only for the map."""
        r, x8 = self.state.drone(X8), self.state["x8"]
        searching = self.strips.searching(now) or any(s["status"] == "New" for s in self.survivors.all.values())
        kits = self.kits() or min(self.state.settings["kits_per_load"], self.kits_at_base())  # the next load
        going_home = r["launch"]["state"] in FLYING and (
            not self.kits() or x8["going_home"] or bool(r.get("paused")) or r["state"] in ("Landing", "Returning", "WaitingToLand"))
        shown = [
            going_home, kits, searching, r["launch"]["state"], [t["id"] for t in x8["sent"]],
            [(s["id"], s["status"], s["job"], s["tries"], s["x"], s["y"]) for s in self.survivors.all.values()],
            [s["id"] for s in self.survivors.all.values() if s["job"] in OPEN_JOBS and self.can_reach_and_return(s, now)],
        ]
        if shown == self._shown:
            return
        self._shown = shown
        route = [] if going_home else self._next_route(searching, kits, now)
        rest = [s for s in self.survivors.open("Confirmed") if s not in route]
        at, later = self.survivors.drop_point(route[-1]) if route else PAD, []
        while rest:  # nearest next, their real order is decided when the X8 can fly there
            later.append(min(rest, key=lambda s: distance(at, self.survivors.drop_point(s))))
            rest.remove(later[-1])
            at = self.survivors.drop_point(later[-1])
        self.shown_route = {"now": [s["id"] for s in route], "later": [s["id"] for s in later]}

    def _go(self, route: list[Survivor], flying: bool, searching: bool, now: float) -> None:
        if flying:
            self.send_targets(route[:TARGETS_SENT], now)
            return
        found = sum(s["status"] == "Confirmed" for s in self.survivors.all.values())
        if self.state.drone(X8)["launch"]["state"] is None and (
            found >= self.state.settings["x8_launch_found"] or not searching
        ):
            self.state.set_launch(X8, state="Waiting", since=now)
            if not self.state["x8"]["cleared"]:
                self.state.set_launch(X8, countdown=True, retrying=True)
                self.state.note(now, f"Drone {X8} goes on with the {self.kits()} kits it has")

    def _goes_without_load(self, now: float) -> bool:
        """The base is empty, or a scout is lost and may come back at any moment, so loading is never safe.
        Then the X8 uses the kits it still has.

        Not while someone was given the pad, and not with a release that has to be inspected.
        """
        user = self.state["pad"]["user"]
        return (
            self.state["x8"]["flown"] and self.state.drone(X8)["armed"] is False and self.kits() > 0
            and (not self.kits_at_base() or any(self.state.drone(d)["lost"] and self.state.flying(d, now) for d in SCOUTS))
            and not (user and user["why"] == "Loading")
            and not any(s["job"] == "ReleaseFault" for s in self.survivors.all.values())
            and any(self.can_reach_and_return(s, now) for s in self.survivors.open("Confirmed"))
        )

    def _go_home(self, flying: bool) -> None:
        if flying:
            self.state.update({"x8": {"going_home": True}})
            self._forget_targets()
        elif self.state.drone(X8)["launch"]["state"] == "Waiting":
            self.state.set_launch(X8, state=None, countdown_until=None)

    def forget(self) -> None:
        """Before a pause and after it: no targets, and think again."""
        self._seen = None
        self.state.update({"x8": {"going_home": False, "hover_since": None}})
        self._forget_targets()

    def _forget_targets(self) -> None:
        self.state.update({"x8": {"sent": []}})
        for s in self.survivors.all.values():
            if s["job"] == "Queued":
                self.survivors.set_job(s["id"], "Open")

    def needs_reload(self, kits: int, waiting: int) -> bool:
        return kits == 0 or (kits <= 2 and waiting == 0)

    def hover_or_return(self, waiting_time: float) -> str:
        return "hover" if waiting_time < self.state.settings["hover_limit_s"] else "return"

    def kits(self) -> int:
        """The lower of the GCS count and the X8's own count."""
        counts = [k for k in (self.state["x8"]["kits"], self.state.drone(X8)["kits"]) if k is not None]
        return min(counts, default=0)

    # Routes

    def best_route(
        self, start: Sequence[float], survivors: Sequence[Survivor], kits: int, first: Survivor | None = None
    ) -> tuple[float, list[Survivor]]:
        """Shortest way past as many survivors as there are kits, then back. Reuse the best suffix for each visited set.

        Every line must be inside the fence. Returns (inf, []) if there is no such way.
        """
        ref = self.state.nearest_inside(start)
        if len(survivors) > MAX_ROUTE_CANDIDATES:
            survivors = sorted(
                survivors,
                key=lambda s: (first is None or s["id"] != first["id"], distance(ref, self.survivors.drop_point(s))),
            )[:MAX_ROUTE_CANDIDATES]
        points = [self.survivors.drop_point(s) for s in survivors]
        home = self.state.waiting_point(X8)
        places = [ref, *points, home]
        n = len(points)
        leg = [[distance(a, b) if self.state.is_safe([a, b]) else math.inf for b in places] for a in places]

        @cache
        def visit(at: int, used: int) -> tuple[float, tuple[int, ...]]:
            # Prefer serving more people, then the shorter round trip. A fenced-off
            # return leg may become possible via another stop.
            best = (leg[at][n + 1], ())
            if used.bit_count() < kits:
                for i in range(1, n + 1):
                    bit = 1 << (i - 1)
                    if used & bit or not math.isfinite(leg[at][i]):
                        continue
                    if not used and first is not None and survivors[i - 1]["id"] != first["id"]:
                        continue
                    tail, order = visit(i, used | bit)
                    length = leg[at][i] + tail
                    if math.isfinite(length) and (len(order) + 1 > len(best[1]) or (
                        len(order) + 1 == len(best[1]) and length < best[0]
                    )):
                        best = length, (i, *order)
            return best

        length, order = visit(0, 0)
        visit.cache_clear()
        return (length, [survivors[i - 1] for i in order]) if order else (math.inf, [])

    def should_switch(self, old: float, new: float) -> bool:
        """Change the target the X8 is flying to only if the whole route gets enough shorter."""
        return old - new > self.state.settings["switch_saving_m"]

    def _route(self, survivors: list[Survivor], kits: int, now: float) -> list[Survivor]:
        """The shortest way past as many of them as the kits, the battery and the time left allow."""
        start, current = self.state.position(X8) or PAD, self._current(survivors)
        # Fewer stops are planned from the start. The first part of a longer way may lead far away for one person
        for count in range(min(kits, len(survivors)), 0, -1):
            length, route = self.best_route(start, survivors, count)
            if route and current and route[0]["id"] != current["id"]:
                kept_length, kept = self.best_route(start, survivors, count, first=current)
                if kept and len(kept) == len(route) and not self.should_switch(kept_length, length) \
                        and self._fits(start, kept, now, kits):
                    return kept
            if route and self._fits(start, route, now, kits):
                return route
        return []

    def _current(self, survivors: list[Survivor]) -> Survivor | None:
        """The first one on the newest list. The X8 may not have turned to it yet."""
        active = [s for s in survivors if s["job"] == "Active"]
        order = [t["id"] for t in self.state["x8"]["sent"]]
        queued = sorted((s for s in survivors if s["id"] in order), key=lambda s: order.index(s["id"]))
        return next(iter(queued + active), None)

    def can_reach_and_return(self, target: Survivor, now: float) -> bool:
        """Battery and time for this one target alone, and a straight way home inside the fence."""
        return self._fits(self.state.position(X8) or PAD, [target], now) and self.state.is_safe(
            [self.survivors.drop_point(target), self.state.waiting_point(X8)]
        )

    def _can_serve_here(self, now: float) -> bool:
        """Battery and time for one more person right below the X8, and the way home."""
        at = self.state.position(X8) or PAD
        return self._fits(at, [{"x": at[0], "y": at[1]}], now)

    def _fits(self, start: Sequence[float], route: list[Survivor], now: float, kits: int | None = None) -> bool:
        m, r = self.state.settings, self.state.drone(X8)
        if r["battery"] is None:
            return False
        seconds, at = 0.0, start
        if r["launch"]["state"] != "Clear":
            seconds += self.state.config(X8)["height_m"] / m["climb_mps"]
        for s in route:
            seconds += self.state.fly_s(X8, at, self.survivors.drop_point(s)) + m["deliver_s"]
            at = self.survivors.drop_point(s)
        seconds += self.state.home_s(X8, at)
        if self.state.elapsed(now) + seconds > m["all_back_by_s"]:
            return False
        seconds += m["x8_wait_allowance_s"] + self.state.land_s(X8)
        used = self.state.percent_for(X8, seconds, self.kits() if kits is None else kits)
        return r["battery"] - used >= m["battery_low_pct"]

    # Targets

    def send_targets(self, targets: Sequence[Survivor], now: float) -> None:
        """Send the next 3 targets with a list number. Nothing is sent if the X8 already has them."""
        new = []
        for s in targets:
            x, y = self.survivors.drop_point(s)
            new.append({"id": s["id"], "x": round(x, 1), "y": round(y, 1)})
        x8 = self.state["x8"]
        same = [t["id"] for t in new] == [t["id"] for t in x8["sent"]] and all(
            distance([a["x"], a["y"]], [b["x"], b["y"]]) <= MOVED_M for a, b in zip(new, x8["sent"])
        )
        if same:
            return
        number = x8["list_number"] + 1
        if not self.state.order(X8, "targets", now, list_number=number, targets=new):
            return
        self.state.update({"x8": {"list_number": number, "sent": new, "hover_since": None, "going_home": False}})
        ids = [t["id"] for t in new]
        for s in self.survivors.all.values():
            if s["id"] in ids and s["job"] == "Open":
                self.survivors.set_job(s["id"], "Queued")
            elif s["id"] not in ids and s["job"] == "Queued":
                self.survivors.set_job(s["id"], "Open")

    def targets_refused(self) -> None:
        self._forget_targets()

    def observe(self, now: float) -> None:
        """Follow which survivor the X8 says it is flying to."""
        r, survivors = self.state.drone(X8), self.survivors
        target = r["target"] if r["state"] in ("Flying", "Delivering") and not r["lost"] else None
        for s in list(survivors.all.values()):
            if s["id"] == target:
                if s["job"] in ("Open", "Queued", "Unknown"):
                    survivors.set_job(s["id"], "Active", active_list=r["list_number"])
            elif s["job"] == "Active":
                if target and r["list_number"] != s["active_list"]:  # it took a newer list and switched
                    sent = [t["id"] for t in self.state["x8"]["sent"]]
                    survivors.set_job(s["id"], "Queued" if s["id"] in sent else "Open")
                else:  # it left without a result, so ask what happened
                    survivors.set_job(s["id"], "Unknown")
        if any(s["job"] == "Unknown" for s in survivors.all.values()) and not r["lost"]:
            self.state.ensure(X8, "full_state", now)

    def lost(self) -> None:
        """Nobody knows what the X8 does now. It follows the list it has, or goes home."""
        self.state.cancel(X8, "targets")
        self._forget_targets()

    # Results

    def add_result(self, event: dict[str, Any], now: float) -> None:
        """A delivery result. The same result arriving twice changes nothing the second time."""
        s, result = self.survivors.all.get(event["survivor"]), event["result"]
        if s is None:
            self.state.note(now, f"The X8 reported {result} for an unknown survivor {event['survivor']}")
            return
        if result == "delivered":
            self._delivered(s, now)
            if event.get("x") is not None and event.get("y") is not None:
                self.survivors.set_final_position(s["id"], [event["x"], event["y"]])
        elif s["job"] == "Delivered":
            return
        elif result == "already_delivered":
            if any(o["kit"] and distance([o["x"], o["y"]], [s["x"], s["y"]]) <= self.state.settings["merge_m"]
                   for o in self.survivors.all.values()):
                self.survivors.set_job(s["id"], "Delivered", delivered_at=now)  # the same person twice on the list
            else:
                self._delivered(s, now)  # the first result never arrived
        elif s["job"] == "ReleaseFault":
            return
        elif result == "release_failed" and s["tries"] + 1 >= FULL_TRIES:
            self.survivors.set_job(s["id"], "ReleaseFault", tries=s["tries"] + 1, last_failure=result)
            self.state.note(now, f"{self.survivors.label(s)}: inspect kit release before manually retrying the X8")
        elif result in ("nobody_found", "target_lost") or (
            result in ("out_of_time", "centring_failed") and s["tries"] + 1 >= FULL_TRIES
        ):
            # The carrier has already searched locally. Do not send it back on the same evidence.
            self.survivors.set_job(
                s["id"], "NotFound", not_found_at=now, last_failure=None if result == "nobody_found" else result,
                missed_reports=list(s["sightings"]),
            )
        elif result in ("out_of_time", "release_failed", "centring_failed"):
            self.survivors.set_job(s["id"], "Open", tries=s["tries"] + 1, last_failure=result)
        else:
            raise ValueError(f"Unknown delivery result {result!r}")
        self.state.update({"x8": {"sent": [t for t in self.state["x8"]["sent"] if t["id"] != s["id"]]}})
        self.state.note(now, f"{self.survivors.label(s)}: {result.replace('_', ' ')}")

    def _delivered(self, s: Survivor, now: float) -> None:
        if s["kit"]:
            return
        if s["status"] != "Confirmed":
            self.survivors.set_status(s["id"], "Confirmed")
        self.survivors.set_job(s["id"], "Delivered", kit=True, delivered_at=s["delivered_at"] or now)
        self.state.update({"x8": {"kits": max((self.state["x8"]["kits"] or 0) - 1, 0)}})

    def restore(self, event: dict[str, Any], now: float) -> None:
        """Full state of the X8: settles every survivor whose result is unknown.

        `served` lists the places that got a kit, with the survivor's ID if the X8 still knows it.
        """
        for s in list(self.survivors.all.values()):
            served = any(p.get("survivor") == s["id"] for p in event["served"])
            if s["job"] == "Unknown":
                served = served or any(
                    not p.get("survivor") and distance([p["x"], p["y"]], [s["x"], s["y"]]) <= self.state.settings["served_m"]
                    for p in event["served"]
                )
                if not served:
                    self.survivors.set_job(s["id"], "Open")
            if served:
                self._delivered(s, now)

    # Loading

    def needs_loading(self, now: float) -> bool:
        """The X8 is on the pad after a flight, and new kits would help someone."""
        if self.state["x8"]["cleared"] or self.state.drone(X8)["launch"]["state"] is not None or not self.kits_at_base():
            return False
        if self.state.drone(X8)["armed"] is not False:
            return False
        return self._useful_with_full_load(now)

    def _useful_with_full_load(self, now: float) -> bool:
        # A reload may still be awaiting its acknowledgement. Those kits are
        # reserved on the spool but unavailable to dispatch until confirmed.
        full = self.state.settings.get("kit_stock", 10) - self.survivors.delivered()
        if full <= 0:
            return False
        waiting = self.survivors.open("Confirmed")
        if self.strips.searching(now):  # someone may still be found, as near as the pad
            waiting = waiting + [{"x": PAD[0], "y": PAD[1]}]
        elif not any(s["status"] == "New" for s in self.survivors.all.values()):
            waiting = waiting + self.survivors.open("Doubtful")
        home = self.state.waiting_point(X8)
        return any(
            self._fits(PAD, [s], now, full) and self.state.is_safe([PAD, self.survivors.drop_point(s), home])
            for s in waiting
        )

    def kits_at_base(self) -> int:
        stock = self.state.settings.get("kit_stock", 10)
        aboard = self.state["x8"]["kits"]
        if aboard is None:
            aboard = self.state.drone(X8)["kits"] or 0
        return max(0, stock - self.survivors.delivered() - aboard)

    def check_reload(self, added: int) -> None:
        aboard = self.state.drone(X8)["kits"]
        if aboard is None or aboard != self.state["x8"]["kits"]:
            raise ValueError("Wait for the X8 to confirm the kit count")
        minimum = 0 if aboard else 1
        if type(added) is not int or not minimum <= added <= self.kits_at_base():
            raise ValueError(f"Check the reload count. {self.kits_at_base()} kits remain at base")

    def kits_loaded(self, now: float, added: int) -> None:
        """Send the new absolute count, so retransmission never adds kits twice."""
        self.check_reload(added)
        count = self.state.drone(X8)["kits"] + added
        if not self.state.order(X8, "kits", now, count=count):
            raise ValueError("X8 refused the previous load. Check the spool and try again")
        self.state.update({"x8": {"kits": count, "cleared": True, "hover_since": None}})
        self.state.set_launch(X8, countdown=True, retrying=False)

    def finished(self, now: float) -> bool:
        """Nothing is left that the X8 could do, now or after another load."""
        survivors = self.survivors
        if any(s["status"] == "New" or s["job"] in ("Active", "Unknown") for s in survivors.all.values()):
            return False
        confirmed = survivors.open("Confirmed")
        doubtful = survivors.open("Doubtful")
        if not confirmed and not doubtful:
            return True
        r = self.state.drone(X8)
        launch = r["launch"]["state"]
        landed = launch is None and r["armed"] is False
        if not confirmed:
            # Keep Doubtful-only missions ending whenever the X8 cannot serve them.
            stock_left = self.state.settings.get("kit_stock", 10) - survivors.delivered()
            aboard = self.state["x8"]["kits"] if self.state["x8"]["kits"] is not None else r["kits"]
            if launch == "NotLaunched" or r["heard_at"] is None or r["battery"] is None or stock_left <= 0:
                return True
            if landed and self.state["x8"]["cleared"] and not aboard:
                return True
            if self.strips.searching(now):
                return False
        return landed and not self._useful_with_full_load(now)
