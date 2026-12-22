"""Everything the GCS knows, saved to disk before anything acts on it.

Four things are kept apart for every drone:
- requested: `orders[slot]["status"] == "requested"`, the GCS asked for it
- acked: `orders[slot]["status"] == "confirmed"`, the drone received it
- observed: `state`, `mode`, `armed`, `plan_number`, `target`, ... come only from the drone itself
- unknown: None. Silence never turns into a value

All times are UTC seconds (Unix time), the same clock as the drones' GPS time.
All positions are [x, y] metres east and north of the plan origin.
"""

from __future__ import annotations

import copy
import json
import os
import time
from pathlib import Path
from typing import Any, Sequence

from shapely.geometry import Point, Polygon
from shapely.ops import nearest_points

from shared.geo import distance, is_inside
from shared.messages import REPLACES

SCOUTS = ("1", "2")
X8 = "3"
DRONES = ("1", "2", "3")
PAD = [0.0, 0.0]

LINK_WEAK_S = 3.0
NO_ANSWER_S = 10.0
REFUSED_WAIT_S = 10.0  # a refused order is not asked again before this
LEG_S = 3.0  # extra time per flight leg for speeding up and slowing down
FENCE_INSET_M = 0.5  # a point moved inside the fence ends up this far from it
MESSAGES_KEPT = 200

# A launch in one of these means the drone may be in the air
LAUNCHING = ("Sent", "Arming", "Climbing", "Aborting", "Unknown")
FLYING = LAUNCHING + ("Clear", "AssumedFlying")

SLOTS = {"strip_list": "strip_list", "targets": "targets", "kits": "kits", "full_state": "full_state"}
URGENT = ("hold", "return_all", "land_all")


def new_launch() -> dict[str, Any]:
    return {
        "state": None,  # DIAGRAMS.md 2.2, or None when no launch was asked for
        "since": None,
        "sent_at": None,
        "climb_since": None,
        "armed_seen": False,
        "countdown": False,  # people may be at the pad, so warn first
        "countdown_until": None,
        "unready_since": None,
        "reason": None,
    }


def new_drone() -> dict[str, Any]:
    return {
        # Observed
        "state": None, "mode": None, "armed": None, "armed_at": None, "pilot": False,
        "x": None, "y": None, "height": None, "battery": None, "battery_at": None,
        "strip": None, "plan_number": None, "target": None, "list_number": None, "kits": None,
        "error": None, "health": {}, "checks": {}, "checks_at": None, "verified": None,
        # Contact
        "links": {}, "video_at": None, "heard_at": None, "contact_at": None, "status_at": None,
        "lost": False, "answered_at": None,
        # By the operator: None, "hover" at its waiting point, or "land". Kept until Resume
        "paused": None,
        # Requested
        "orders": {}, "refused": {}, "launch": new_launch(),
        # Strip list: what was sent, and what the scout said it holds
        "plan_count": 0, "plan_sent": None, "plan_held": None, "plan_held_at": None,
        "list": [], "list_held": [], "list_stale": False,
    }


def new_state() -> dict[str, Any]:
    return {
        "stage": "Setup",
        "clock_offset": 0.0,  # seconds from the laptop clock to the drones' GPS time, fixed at Start
        "resume": None,  # stage to go back to after Recovering
        "recovering_since": None,
        "started_at": None,
        "ended_at": None,
        "finish_reason": None,
        "plan": None,
        "next_id": 1,
        "drones": {d: new_drone() for d in DRONES},
        "strips": {},
        "survivors": {},
        "images": {},
        "pad": {"user": None, "blocked": {}, "alarm_since": None},
        "x8": {
            "kits": None, "list_number": 0, "sent": [], "hover_since": None,
            "cleared": False,  # True when nobody has to load it or press Launch first
            "going_home": False,
            "flown": False,
        },
        "messages": [],
    }


class MissionState:
    def __init__(self, folder: str | Path):
        self.folder = Path(folder)
        self.folder.mkdir(parents=True, exist_ok=True)
        self.file = self.folder / "state.json"
        self.data = new_state()
        self._commands: list[dict[str, Any]] = []
        self._saved: str | None = None

    # Reading

    def __getitem__(self, name: str) -> Any:
        return self.data[name]

    def drone(self, d: str) -> dict[str, Any]:
        return self.data["drones"][d]

    @property
    def settings(self) -> dict[str, Any]:
        return self.data["plan"]["settings"]

    def config(self, d: str) -> dict[str, Any]:
        return self.data["plan"]["drones"][d]

    def position(self, d: str) -> list[float] | None:
        r = self.drone(d)
        return None if r["x"] is None or r["y"] is None else [r["x"], r["y"]]

    # Changing

    def update(self, change: dict[str, Any]) -> None:
        """Change fields. {"drones": {"1": {"lost": True}}} or {"pad": {"user": None}} or {"stage": "Ready"}."""
        for name, value in change.items():
            if name in ("drones", "strips", "survivors", "images"):
                for key, fields in value.items():
                    self.data[name].setdefault(key, {}).update(fields)
            elif name in ("pad", "x8"):
                self.data[name].update(value)
            else:
                self.data[name] = value

    def remove_survivor(self, sid: str) -> None:
        del self.data["survivors"][sid]

    def set_drone(self, d: str, **fields: Any) -> None:
        self.update({"drones": {d: fields}})

    def set_launch(self, d: str, **fields: Any) -> None:
        self.set_drone(d, launch={**self.drone(d)["launch"], **fields})

    def note(self, now: float, text: str) -> None:
        """Add a line to the message list on the screen."""
        self.data["messages"] = (self.data["messages"] + [{"time": now, "text": text}])[-MESSAGES_KEPT:]

    # Disk

    def save(self) -> None:
        """Write to a new file, then swap it in, so a crash never leaves half a file."""
        text = json.dumps(self.data)
        if text == self._saved:
            return
        write_file(self.file, text)
        self._saved = text

    def load(self) -> bool:
        """Read the last saved state. False if there is none."""
        if not self.file.exists():
            return False
        self._saved = self.file.read_text(encoding="utf-8")
        self.data = json.loads(self._saved)
        return True

    def release(self) -> list[dict[str, Any]]:
        """Save, and only then hand over the commands that depend on what was saved."""
        self.save()
        commands, self._commands = self._commands, []
        return commands

    # Orders

    def order(self, d: str, kind: str, now: float, **content: Any) -> bool:
        """Ask a drone for something. The links repeat it until it is confirmed, so this is called once.

        False if the drone refused the same kind of order a moment ago. Then nothing is sent.
        """
        r = self.drone(d)
        refused_at = r["refused"].get(kind)
        if refused_at is not None and now - refused_at < REFUSED_WAIT_S and kind not in ("return_all", "land_all"):
            return False
        cancels = self._drop(d, REPLACES[kind])
        number = self.data["next_id"]
        order = {"id": number, "type": kind, "content": copy.deepcopy(content), "status": "requested", "at": now}
        self.update({"next_id": number + 1})
        self.set_drone(d, orders={**r["orders"], SLOTS.get(kind, "flight"): order})
        self._commands.append(
            {"id": number, "drone": d, "type": kind, **order["content"], "cancels": cancels, "urgent": kind in URGENT}
        )
        return True

    def cancel(self, d: str, *kinds: str) -> None:
        """Stop repeating orders that were not confirmed yet. The drone may still have received them."""
        cancels = self._drop(d, kinds)
        if cancels:
            self._commands.append({"id": None, "drone": d, "type": "cancel", "cancels": cancels, "urgent": True})

    def _drop(self, d: str, kinds: Sequence[str]) -> list[int]:
        orders = dict(self.drone(d)["orders"])
        dropped = []
        for slot, order in orders.items():
            if order["type"] in kinds and order["status"] == "requested":
                orders[slot] = {**order, "status": "dropped"}
                dropped.append(order["id"])
        self.set_drone(d, orders=orders)
        # One that was never handed over needs no cancelling, it just must not go out any more
        unsent = {c["id"] for c in self._commands}
        self._commands = [c for c in self._commands if c["id"] is None or c["id"] not in dropped]
        return [number for number in dropped if number not in unsent]

    def ensure(self, d: str, kind: str, now: float) -> None:
        """Order something unless it is already on its way. Asks again if it was confirmed but did not happen."""
        order = self.drone(d)["orders"].get(SLOTS.get(kind, "flight"))
        if order and order["type"] == kind:
            if order["status"] == "requested" or (order["status"] == "confirmed" and now - order["at"] < NO_ANSWER_S):
                return
        self.order(d, kind, now)

    def answer(self, d: str, number: int, status: str, now: float) -> str | None:
        """Store "confirmed" or "refused" for an order. Returns its type, or None if it is no longer wanted."""
        for slot, order in self.drone(d)["orders"].items():
            if order["id"] == number and order["status"] == "requested":
                self.set_drone(d, orders={**self.drone(d)["orders"], slot: {**order, "status": status, "at": now}})
                if status == "refused":
                    self.set_drone(d, refused={**self.drone(d)["refused"], order["type"]: now})
                return order["type"]
        return None

    def order_status(self, d: str, kind: str) -> str | None:
        order = self.drone(d)["orders"].get(SLOTS.get(kind, "flight"))
        return order["status"] if order and order["type"] == kind else None

    # What is known about a drone

    def silent_s(self, d: str, now: float) -> float:
        heard = self.drone(d)["heard_at"]
        return float("inf") if heard is None else now - heard

    def flying(self, d: str, now: float) -> bool:
        """True unless the drone is known to be down, or its battery must be empty by now."""
        r = self.drone(d)
        if r["launch"]["state"] not in FLYING and r["armed"] is not True:
            return False
        return self.silent_s(d, now) < NO_ANSWER_S or now < self.empty_at(d)

    def empty_at(self, d: str) -> float:
        """Latest moment the battery can last, at the configured drain rate."""
        r = self.drone(d)
        since = r["battery_at"] or r["launch"]["sent_at"] or r["heard_at"] or 0.0
        percent = 100.0 if r["battery"] is None else r["battery"]
        return since + percent / self.config(d)["battery_pct_per_min"] * 60.0

    def percent_for(self, d: str, seconds: float, kits: int = 0) -> float:
        return self.config(d)["battery_pct_per_min"] * seconds / 60.0

    def fly_s(self, d: str, a: Sequence[float], b: Sequence[float]) -> float:
        return distance(a, b) / self.config(d)["speed_mps"] + LEG_S

    def land_s(self, d: str) -> float:
        return 5 + 5 + max(self.config(d)["height_m"] - 10, 0) / 1.5 + 10 / 0.5 + 3

    def waiting_point(self, d: str) -> list[float]:
        return self.data["plan"]["waiting"][d]

    def home_s(self, d: str, start: Sequence[float] | None = None) -> float:
        """Seconds to fly to the waiting point."""
        start = start or self.position(d)
        return 0.0 if start is None else self.fly_s(d, start, self.waiting_point(d))

    def elapsed(self, now: float) -> float:
        started, ended = self.data["started_at"], self.data["ended_at"]
        return 0.0 if started is None else (now if ended is None else ended) - started

    # Fence

    def is_safe(self, path: Sequence[Sequence[float]]) -> bool:
        return is_inside(path, self.data["plan"]["fence"])

    def nearest_inside(self, point: Sequence[float]) -> list[float]:
        """The point itself, or the nearest point inside the fence."""
        if self.is_safe([point]):
            return [float(point[0]), float(point[1])]
        inner = Polygon(self.data["plan"]["fence"]).buffer(-FENCE_INSET_M, join_style="mitre")
        near = nearest_points(inner, Point(point))[0]
        return [near.x, near.y]


def write_file(path: Path, text: str) -> None:
    new = path.with_suffix(".new")
    with new.open("w", encoding="utf-8") as f:
        f.write(text)
        f.flush()
        os.fsync(f.fileno())
    for attempt in range(5):
        try:
            os.replace(new, path)
            return
        except PermissionError:  # Windows: a virus scanner can hold the old file for a moment
            if attempt == 4:
                raise
            time.sleep(0.01)
