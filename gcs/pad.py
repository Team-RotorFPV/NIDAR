"""Who may use the pad: one drone or one person at a time (DIAGRAMS.md 2.7 and 3.5)."""

from __future__ import annotations

from typing import Any

from gcs.dispatcher import Dispatcher
from gcs.mission_state import DRONES, LAUNCHING, LINK_WEAK_S, NO_ANSWER_S, PAD, SCOUTS, X8, MissionState
from gcs.strip_manager import StripManager
from shared.geo import distance
from shared.messages import SLOT_OWNERS

SLOT_START_S = 10.0  # a landing in the own minute has to start this early
AT_WAITING_POINT_M = 10.0  # WaitingToLand starts with the flight to the waiting point
HOLD_ABOVE_M = 10.0
LANDING_MODES = ("RTL", "SMART_RTL", "LAND")


class Pad:
    def __init__(self, state: MissionState, strips: StripManager, dispatcher: Dispatcher):
        self.state, self.strips, self.dispatcher = state, strips, dispatcher

    @property
    def user(self) -> dict[str, Any] | None:
        return self.state["pad"]["user"]

    @property
    def status(self) -> str:
        """Free, Launching, Landing, Loading or Blocked."""
        return "Blocked" if self.state["pad"]["blocked"] else self.user["why"] if self.user else "Free"

    @property
    def alarm(self) -> bool:
        """LEAVE THE PAD, with a sound."""
        return self.state["pad"]["alarm_since"] is not None

    def take(self, d: str, why: str, now: float) -> None:
        self.state.update({"pad": {"user": {
            "drone": d, "why": why, "since": now, "landing_seen": False, "held": False,
        }}})

    def free(self) -> None:
        self.state.update({"pad": {"user": None, "alarm_since": None}})

    def run(self, now: float, may_order: bool) -> bool:
        """Blocking and freeing happen in every stage. New permissions only when orders are allowed.

        Returns True if nobody needs the pad, so the next drone can launch.
        """
        self.block(now, may_order)
        if self.user and self.user["why"] == "Landing":
            self._follow_landing(now, may_order)
        elif self.user and self.user["why"] == "Launching":
            if self.state.drone(self.user["drone"])["launch"]["state"] not in LAUNCHING + ("Waiting",):
                self.free()
        elif self.user:
            self._watch_loading(now)

        if not may_order or self.status != "Free":
            return False
        d = self.next_to_land(now)
        if any(self.lost_minute(lost, now) for lost in DRONES):
            # Every drone's own minute is safe, whoever else is lost. Without this, two lost drones
            # would keep the third one in the air until its battery is empty
            d = next((own for own in DRONES if self._own_minute(own, now)), None)
            if d is None:
                return False
        if d:
            if self.state.order(d, "land", now):
                self.take(d, "Landing", now)
        elif self._x8_is_close(now):
            return False
        elif self.state["stage"] == "Running" and self.dispatcher.needs_loading(now) and not self._scout_is_launching():
            if self.safe_to_load(now):
                self.take(X8, "Loading", now)
                self.state.note(now, "Safe to load")
        else:
            return True
        return False

    # Drones that nobody can stop

    def block(self, now: float, may_order: bool) -> None:
        """Keep the pad blocked for every drone that comes without permission, and hold the one that is landing."""
        blocked = {d: why for d in DRONES if (why := self._blocks(d, now))}
        for d, why in blocked.items():
            if d not in self.state["pad"]["blocked"]:
                self.state.note(now, f"Pad blocked by drone {d}: {why}")
        self.state.update({"pad": {"blocked": blocked}})

        user = self.user
        if may_order and user and user["why"] == "Landing" and set(blocked) - {user["drone"]}:
            r = self.state.drone(user["drone"])
            if r["state"] != "WaitingToLand" and r["height"] is not None and r["height"] <= HOLD_ABOVE_M:
                return
            if not user["held"]:
                self.state.update({"pad": {"user": {**user, "held": True}}})
            self.state.ensure(user["drone"], "hold", now)

    def _blocks(self, d: str, now: float) -> str | None:
        r, user = self.state.drone(d), self.user
        if not self.state.flying(d, now):
            return None
        if r["launch"]["state"] == "Unknown":
            return "no answer since its launch"
        if user and user["drone"] == d:
            if user["why"] == "Landing" and self.state.silent_s(d, now) >= NO_ANSWER_S:
                return "no answer while landing"
            if user["why"] in ("Landing", "Launching"):
                return None
        if r["launch"]["state"] in LAUNCHING:
            return None
        if r["state"] in ("Returning", "Landing") or r["mode"] in LANDING_MODES:
            return "coming back by itself"
        at = self.state.position(d)
        if r["state"] == "Delivering" and at and distance(at, PAD) < self.state.settings["pad_clear_m"]:
            return "delivering next to the pad"
        if r["pilot"] and (at is None or distance(at, PAD) <= self.state.settings["pilot_near_m"]):
            return "flown by the safety pilot"
        return None

    def lost_minute(self, d: str, now: float) -> bool:
        """True if this minute or the next one belongs to this lost drone, so the pad is kept free for it."""
        if not (self.state.drone(d)["lost"] and self.state.flying(d, now)):
            return False
        minute = int(now // self.state.settings["landing_slot_s"])
        return d in (SLOT_OWNERS[minute % 3], SLOT_OWNERS[(minute + 1) % 3])

    def _own_minute(self, d: str, now: float) -> bool:
        slot = self.state.settings["landing_slot_s"]
        return SLOT_OWNERS[int(now // slot) % 3] == d and now % slot < SLOT_START_S and self._is_waiting(d, now)

    # Landing

    def next_to_land(self, now: float) -> str | None:
        """X8 first, then the lowest battery."""
        waiting = [d for d in DRONES if self._is_waiting(d, now)]
        return min(waiting, key=lambda d: (d != X8, self.state.drone(d)["battery"] or 0), default=None)

    def _is_waiting(self, d: str, now: float) -> bool:
        at = self.state.position(d)
        return self._wants_to_land(d, now) and at is not None \
            and distance(at, self.state.waiting_point(d)) <= AT_WAITING_POINT_M

    def _wants_to_land(self, d: str, now: float) -> bool:
        r = self.state.drone(d)
        new_work = self.state["x8"]["sent"] if d == X8 else r["list"]
        return (
            self.state.flying(d, now) and r["state"] == "WaitingToLand" and not new_work
            and not r["lost"] and not r["pilot"] and self.state.silent_s(d, now) < NO_ANSWER_S
            and r.get("paused") != "hover"
        )

    def _x8_is_close(self, now: float) -> bool:
        """The X8 still lands first (with both links lost it may wait up to 170 s for its slot), so keep the pad free when it arrives within one landing."""
        return self._wants_to_land(X8, now) and self.state.home_s(X8) < self.state.settings["landing_max_s"]

    def _follow_landing(self, now: float, may_order: bool) -> None:
        user = self.user
        d, r = user["drone"], self.state.drone(user["drone"])
        order = r["orders"].get("flight")
        if not self.state.flying(d, now):
            self.free()
        elif r["state"] == "Landing" and not user["landing_seen"]:
            self.state.update({"pad": {"user": {**user, "landing_seen": True}}})
        elif r["state"] == "WaitingToLand":
            # Its status has to be newer than its answer, or it may have started to land just before the hold
            held = user["held"] and order["type"] == "hold" and (
                order["status"] in ("refused", "dropped")
                or (order["status"] == "confirmed" and r["status_at"] > order["at"])
            )
            if user["landing_seen"] or held or (order["type"] == "land" and order["status"] == "refused"):
                self.free()
            elif may_order and not user["held"]:
                self.state.ensure(d, "land", now)

    # Loading

    def safe_to_approach(self, d: str, now: float) -> bool:
        """The drone itself says it is disarmed, right now, and nothing was asked that could arm it."""
        r = self.state.drone(d)
        return (
            r["armed"] is False and r["launch"]["state"] in (None, "NotLaunched")
            and r["status_at"] is not None and now - r["status_at"] < LINK_WEAK_S
        )

    def safe_to_load(self, now: float) -> bool:
        """Safe to approach the X8, and no scout is due within 2 minutes. Checked all the time for the screen,
        also while someone is loading."""
        return self.safe_to_approach(X8, now) and not self.state["pad"]["blocked"] and all(
            self.strips.due_in(d, now) > self.state.settings["wait_allowance_s"] for d in SCOUTS
        )

    def loading_open(self, now: float) -> bool:
        """The person given the pad may press "Loaded" until loading ends, even if a scout became due
        meanwhile: the alarm tells them to leave, and the X8 still launches only when the pad is free."""
        return bool(self.user) and self.user["why"] == "Loading" and self.safe_to_approach(X8, now)

    def _scout_is_launching(self) -> bool:
        """It launches first. Loading takes as long as the person needs, and the scout would wait for that."""
        return any(self.state.drone(d)["launch"]["state"] == "Waiting" for d in SCOUTS)

    def _watch_loading(self, now: float) -> None:
        """Warn the person when a drone has to come back. It waits up to 2 minutes for them to leave."""
        coming = self.state["pad"]["blocked"] or any(
            self.state.flying(d, now) and (
                self.state["stage"] != "Running" or self.state.drone(d)["lost"]
                or self.state.drone(d)["state"] == "WaitingToLand"
            )
            for d in SCOUTS
        )
        since = self.state["pad"]["alarm_since"]
        if not coming:
            self.state.update({"pad": {"alarm_since": None}})
        elif since is None:
            self.state.update({"pad": {"alarm_since": now}})
            self.state.note(now, "LEAVE THE PAD")
        elif now - since >= self.state.settings["wait_allowance_s"] and not self.state["pad"]["blocked"]:
            self.free()
            self.state.note(now, "Loading ended, a drone has to land")
