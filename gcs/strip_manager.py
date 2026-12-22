"""Who flies which strip (DIAGRAMS.md 2.5).

A scout's `list` holds the strips it has not started, in flying order. The strip it is flying is not on it.
Ownership changes only when the scout's own status shows the plan number of the list that was sent.
"""

from __future__ import annotations

from typing import Any, Sequence

from gcs.mission_state import FLYING, LINK_WEAK_S, NO_ANSWER_S, PAD, SCOUTS, MissionState
from shared.geo import distance

FINAL = ("Done", "NotCovered")
GOING_HOME = ("WaitingToLand", "Returning", "Landing", "Landed")


class StripManager:
    def __init__(self, state: MissionState):
        self.state = state

    @property
    def all(self) -> dict[str, dict[str, Any]]:
        return self.state["strips"]

    def make_table(self) -> None:
        """Fresh strip table from the plan. A strip no scout can safely fly and come back from is not covered."""
        strips = {}
        for s in self.state["plan"]["strips"]:
            safe = any(self.state.is_safe([s["start"], s["end"], self.state.waiting_point(d)]) for d in SCOUTS)
            strips[str(s["number"])] = {
                **s, "status": "Waiting" if safe else "NotCovered", "owner": None, "failed": 0, "percent": None,
            }
        self.state.update({"strips": strips})

    def mark_strip(self, number: int, status: str, owner: str | None = None) -> None:
        self.state.update({"strips": {str(number): {"status": status, "owner": owner}}})

    def strip(self, number: int) -> dict[str, Any]:
        return self.all[str(number)]

    def owned(self, d: str, *statuses: str) -> list[int]:
        return [s["number"] for s in self.all.values() if s["owner"] == d and s["status"] in statuses]

    def finished(self) -> bool:
        return all(s["status"] in FINAL for s in self.all.values())

    def work_list(self, d: str, now: float, again: bool = False) -> list[int]:
        """The strips for a new or resumed flight that fit in the battery and the time left, from near the pad outward.

        Its own strips that are left, or one of the other sector. `again` takes all its own strips, also the finished ones,
        but only when none of them is left: a scout that was lost goes on where it stopped.
        """
        again = again and all(s["status"] in FINAL for s in self.all.values() if s["sector"] == int(d))
        promised = {n for x in SCOUTS if x != d for n in self.state.drone(x)["list"]}
        left = [
            s for s in self.all.values()
            if s["number"] not in promised and s["owner"] in (None, d)
            and (again or s["status"] not in FINAL or (s["status"] == "NotCovered" and self.state["stage"] == "Done"))
        ]
        own = self._fitting(d, [s for s in left if s["sector"] == int(d)], now)
        return own if own or again else self._fitting(d, left, now)[:1]

    def _fitting(self, d: str, strips: list[dict[str, Any]], now: float) -> list[int]:
        r, m = self.state.drone(d), self.state.settings
        if r["battery"] is None:
            return []
        elapsed, seconds, at = now - self.state["started_at"], 0.0, self.state.position(d) or PAD
        if not self.state.flying(d, now):
            seconds, at = m["countdown_s"] + self.state.config(d)["height_m"] / m["climb_mps"], PAD
        route = []
        for s in sorted(strips, key=lambda s: s["number"]):
            if not self._reachable(d, at, s["number"]):
                continue
            finish = seconds + self.state.fly_s(d, at, s["start"]) + self.state.fly_s(d, s["start"], s["end"])
            back = finish + self.state.home_s(d, s["end"])
            used = self.state.percent_for(d, back + m["wait_allowance_s"] + self.state.land_s(d))
            if elapsed + back <= m["all_back_by_s"] and r["battery"] - used >= m["battery_low_pct"]:
                route.append(s["number"])
                seconds, at = finish, s["end"]
        return route

    def give_list(self, d: str, now: float, again: bool = False) -> bool:
        """Send work_list(). A finished strip on it counts as not flown."""
        route = self.work_list(d, now, again)
        if not route or not self.send_list(d, route, now):
            return False
        for n in route:
            done = self.strip(n)["status"] in FINAL
            self.strip(n).update(status="Waiting", owner=None, failed=0)
            if done:
                self.strip(n).update(percent=None, retried=True)
        return True

    # Sending lists

    def settled(self, d: str) -> bool:
        """True when the scout's status showed the newest list."""
        r = self.state.drone(d)
        return r["plan_sent"] == r["plan_held"]

    def send_list(self, d: str, numbers: Sequence[int], now: float) -> bool:
        """Send a scout its complete list with a new plan number."""
        count = self.state.drone(d)["plan_count"] + 1
        if not self.state.order(d, "strip_list", now, plan_number=count, strips=list(numbers)):
            return False
        self.state.set_drone(d, plan_count=count, plan_sent=count, list=list(numbers), list_stale=False)
        return True

    def first_list(self, d: str, now: float) -> bool:
        """The list for a scout on the pad: its own strips that are left, or one free strip of the other sector."""
        free = [n for n in self._free() if self.strip(n)["sector"] == int(d)]
        path, at = [], PAD
        for n in sorted(free):  # numbered from near the pad outward
            if self._reachable(d, at, n):
                path.append(n)
                at = self.strip(n)["end"]
        path = path or self._pick(d, self._free(), now)[:1]
        return bool(path) and self.send_list(d, path, now)

    def check_plan(self, d: str, now: float) -> None:
        """The only place where a strip changes hands: the scout itself showed the new plan number."""
        r = self.state.drone(d)
        if r["plan_number"] is None or r["plan_number"] != r["plan_sent"] or self.settled(d):
            return
        self.state.set_drone(d, plan_held=r["plan_sent"], plan_held_at=now, list_held=r["list"])
        for n in self.owned(d, "Assigned", "Removing"):
            if n not in r["list"] and n != r["strip"]:
                self.mark_strip(n, "Waiting")

    def list_refused(self, d: str) -> None:
        """The scout still holds its old list."""
        r = self.state.drone(d)
        self.state.set_drone(d, plan_sent=r["plan_held"], list=r["list_held"])
        for n in self.owned(d, "Removing"):
            self.mark_strip(n, "Assigned", d)

    def free_strips(self, d: str) -> None:
        """Free all unfinished strips of a scout that landed, is on its way home or was lost."""
        for n in self.owned(d, "Assigned", "Flying", "Removing"):
            self.mark_strip(n, "Waiting")
        r = self.state.drone(d)
        # An unconfirmed list may still reach the scout, and an old one is still stored on it
        self.state.cancel(d, "strip_list")
        self.state.set_drone(d, list=[], list_held=[], plan_sent=r["plan_held"], list_stale=True)

    # What the scouts say

    def observe(self, now: float) -> None:
        for d in SCOUTS:
            r = self.state.drone(d)
            self.check_plan(d, now)
            holds = r["list"] or self.owned(d, "Assigned", "Flying", "Removing")
            launch = r["launch"]["state"]
            if launch not in FLYING or not self.state.flying(d, now):
                if holds and launch != "Waiting":
                    self.free_strips(d)
                continue
            if r["lost"] or r["pilot"]:
                if holds:
                    self.free_strips(d)
                continue
            for n in r["list"] if self.settled(d) and r["armed"] else []:
                if self.strip(n)["status"] == "Waiting":
                    self.mark_strip(n, "Assigned", d)
            if r["state"] == "Searching" and str(r["strip"]) in self.all:
                self._started(d, r["strip"])
            # The scout says which list it holds, and has had time to act on it
            elif holds and r["state"] in GOING_HOME and self.settled(d) and now - r["plan_held_at"] > LINK_WEAK_S:
                self.free_strips(d)

    def _started(self, d: str, n: int) -> None:
        strip, r = self.strip(n), self.state.drone(d)
        if strip["owner"] not in (None, d) or strip["status"] not in ("Waiting", "Assigned", "Removing"):
            return
        self.mark_strip(n, "Flying", d)
        self.state.set_drone(
            d, list=[x for x in r["list"] if x != n], list_held=[x for x in r["list_held"] if x != n]
        )

    def add_result(self, d: str, number: int, covered: bool, percent: float | None, now: float) -> None:
        """The scout's answer for one strip. Ground that was covered counts, whoever covered it."""
        strip = self.strip(number)
        if strip.get("retried") and strip["owner"] != d:
            return  # a prior sortie cannot finish an unassigned or reassigned strip
        if strip["status"] == "Done" or not (covered or strip["owner"] == d):
            return  # already known, or a late answer for a strip that was given away
        failed = strip["failed"] + (not covered)
        status = "Done" if covered else "Waiting" if failed < 2 else "NotCovered"
        self.mark_strip(number, status)
        self.state.update({"strips": {str(number): {"failed": failed, "percent": percent}}})
        r = self.state.drone(d)
        self.state.set_drone(
            d, list=[n for n in r["list"] if n != number], list_held=[n for n in r["list_held"] if n != number]
        )
        if status == "NotCovered":
            self.state.note(now, f"Strip {number} could not be covered")

    def restore(self, d: str, done: Sequence[int], now: float) -> None:
        """Full state of a scout: a strip it has left is either done or has to be flown again."""
        for n in done:
            if str(n) in self.all:
                self.add_result(d, n, True, None, now)
        for n in self.owned(d, "Flying"):
            if n != self.state.drone(d)["strip"]:
                self.mark_strip(n, "Waiting")

    # Sharing the work

    def run(self, now: float) -> None:
        """Keep the lists right and give work to a scout on its last strip."""
        for d in SCOUTS:
            r = self.state.drone(d)
            if not self._can_work(d, now) or not self.settled(d):
                continue
            wanted = [n for n in r["list"] if self.strip(n)["owner"] == d]
            if wanted != r["list"]:
                self.send_list(d, wanted, now)  # another scout covered one of them
            elif not wanted:
                self._give_work(d, now)

    def _give_work(self, d: str, now: float) -> None:
        r = self.state.drone(d)
        helping = self.help_other_scout(d, now)
        searching = r["state"] in ("Searching", "NoStrips")
        if helping is None and r["list_stale"] and searching:
            self.send_list(d, [], now)
        elif helping is None and r["state"] == "NoStrips" and not self.owned(d, "Flying"):
            self.state.ensure(d, "go_wait", now)

    def help_other_scout(self, helper: str, now: float) -> int | None:
        """Give the farthest strip that is free, or start taking one from the other scout.

        Returns that strip, or None if there is nothing for this scout.
        """
        for n in self._pick(helper, self._free(), now)[:1]:
            return n if self.send_list(helper, [n], now) else None

        other = SCOUTS[1 - SCOUTS.index(helper)]
        removing = [s["number"] for s in self.all.values() if s["status"] == "Removing"]
        if removing:
            return removing[0]
        theirs = self.state.drone(other)["list"]
        if len(theirs) < 2 or not self.settled(other):  # counted without the one it is flying
            return None
        for n in self._pick(helper, [x for x in theirs if self.strip(x)["owner"] == other], now)[:1]:
            if self.send_list(other, [x for x in theirs if x != n], now):
                self.mark_strip(n, "Removing", other)
                return n
        return None

    def _free(self) -> list[int]:
        """Strips that nobody flies and that are on nobody's list."""
        promised = {n for d in SCOUTS for n in self.state.drone(d)["list"]}
        return [s["number"] for s in self.all.values() if s["status"] == "Waiting" and s["number"] not in promised]

    def _pick(self, d: str, numbers: Sequence[int], now: float) -> list[int]:
        """The strips this scout can fly, farthest first."""
        def from_pad(n: int) -> tuple[float, int]:
            a, b = self.strip(n)["start"], self.strip(n)["end"]
            return distance([(a[0] + b[0]) / 2, (a[1] + b[1]) / 2], PAD), n

        at = self._next_free_place(d)
        return [
            n for n in sorted(numbers, key=from_pad, reverse=True)
            if self._reachable(d, at, n) and self.enough_battery(d, n, now)
        ]

    def _reachable(self, d: str, at: Sequence[float], n: int) -> bool:
        """The scout flies straight to the strip and straight home, so both lines must be inside the fence."""
        s = self.strip(n)
        return self.state.is_safe([self.state.nearest_inside(at), s["start"], s["end"], self.state.waiting_point(d)])

    def _current(self, d: str) -> list[int]:
        """The strip the scout is on, as a list of one or none."""
        return [n for n in self.owned(d, "Flying") if n == self.state.drone(d)["strip"]]

    def _next_free_place(self, d: str) -> list[float]:
        """Where the scout will be when it has flown everything it has."""
        numbers = self._current(d) + self.state.drone(d)["list"]
        return self.strip(numbers[-1])["end"] if numbers else self.state.position(d) or PAD

    def _work_s(self, d: str, longest: bool = False) -> float:
        """Seconds until the scout has flown everything it has.

        Its status does not say if it is already on the strip or still on the way to its start.
        `longest` assumes it is on the way.
        """
        at, seconds = self.state.position(d) or PAD, 0.0
        for n in self._current(d):
            if longest:
                seconds += self.state.fly_s(d, at, self.strip(n)["start"])
                at = self.strip(n)["start"]
            seconds += self.state.fly_s(d, at, self.strip(n)["end"])
            at = self.strip(n)["end"]
        for n in self.state.drone(d)["list"]:
            seconds += self.state.fly_s(d, at, self.strip(n)["start"])
            seconds += self.state.fly_s(d, self.strip(n)["start"], self.strip(n)["end"])
            at = self.strip(n)["end"]
        return seconds

    def enough_battery(self, d: str, number: int, now: float) -> bool:
        """It can finish its work, fly this strip too, wait its turn and land, and is back by 26:00."""
        s, m, battery = self.strip(number), self.state.settings, self.state.drone(d)["battery"]
        if battery is None:
            return False
        seconds = self._work_s(d, longest=True) + self.state.fly_s(d, self._next_free_place(d), s["start"])
        seconds += self.state.fly_s(d, s["start"], s["end"]) + self.state.home_s(d, s["end"])
        if self.state.elapsed(now) + seconds > m["all_back_by_s"]:
            return False
        used = self.state.percent_for(d, seconds + m["wait_allowance_s"] + self.state.land_s(d))
        return battery - used >= m["battery_low_pct"]

    def _can_work(self, d: str, now: float) -> bool:
        """In the air and listening. A scout at its waiting point can still go back to work."""
        r, user = self.state.drone(d), self.state["pad"]["user"]
        return (
            self.state.flying(d, now) and not r["lost"] and not r["pilot"] and not r.get("paused")
            and r["launch"]["state"] in ("Climbing", "Clear")
            and r["state"] in ("TakingOff", "Searching", "NoStrips", "WaitingToLand")
            and not (user and user["drone"] == d and user["why"] == "Landing")
            and self.state.silent_s(d, now) < NO_ANSWER_S
        )

    # For the X8 and the pad

    def searching(self, now: float) -> bool:
        """True while a scout is searching or about to launch."""
        for d in SCOUTS:
            r = self.state.drone(d)
            if r["launch"]["state"] in ("Waiting", "Sent", "Arming", "Climbing", "Unknown"):
                return True
            if self.state.flying(d, now) and not r["lost"] and not r["pilot"]:
                if r["state"] == "Searching" or r["list"] or self.owned(d, "Flying", "Removing"):
                    return True
        return False

    def due_in(self, d: str, now: float) -> float:
        """Seconds until this scout may need the pad. 0 if it could come at any moment."""
        r, m = self.state.drone(d), self.state.settings
        if not self.state.flying(d, now):
            return float("inf")
        if r["lost"] or r["pilot"] or r["battery"] is None or r["state"] not in ("TakingOff", "Searching"):
            return 0.0
        finished = self._work_s(d) + self.state.home_s(d, self._next_free_place(d))
        home = self.state.home_s(d)
        kept = m["battery_low_pct"] + self.state.percent_for(d, home + m["wait_allowance_s"] + self.state.land_s(d))
        early = max(r["battery"] - kept, 0) / self.state.percent_for(d, 1) + home
        return min(finished, early)
