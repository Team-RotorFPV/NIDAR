"""One side of the two links between the GCS and one drone. Used by both, no networking in here.

The same numbered message goes over LoRa and Wi-Fi and is done once, whichever copy arrives first.
It is repeated until the other side confirms that number. The caller moves the bytes:

    number = links.queue_until_confirmed({"type": "order", "order": "land"})
    for data in links.due("wifi", now): ...send it...       # what has to go out on this link now
    data = links.beat({"type": "call"}, "wifi", now)          # a call or status, with the confirmations
    for what, message in links.receive(data, "wifi", now):
        "message"    new. Then call links.confirm(message), or links.refuse(message, reason) for an order
        "contact"    nothing new, but this link works in both directions
        "confirmed"  one of our messages arrived
        "refused"    one of our orders was refused, message["reason"] says why
        "restarted"  the program on the other side started again
"""

from __future__ import annotations

import json
import os
from collections import OrderedDict
from pathlib import Path
from typing import Any, Iterable

from shared.messages import MAX_CONFIRMED, REPLACES, TO_DRONE, UNCONFIRMED, Message, kind, pack, unpack

LINKS = ("lora", "wifi")
REPEAT_S = {"lora": 0.0, "wifi": 1.0}  # LoRa repeats at every turn
HEARD_S = 3.0  # silent for longer means the link is down
CONFIRM_TIMES = 3  # each confirmation is sent this often per link. A repeated message starts it again
REMEMBERED = 1000
BIG = 1 << 16


def next_session(file: str | Path) -> int:
    """One higher at every program start, and on disk before it is used, so old numbers never look new."""
    file = Path(file)
    last = json.loads(file.read_text(encoding="utf-8"))["session"] if file.exists() else -1
    session = (last + 1) % 256
    file.parent.mkdir(parents=True, exist_ok=True)
    new = file.with_suffix(".new")
    with new.open("w", encoding="utf-8") as f:
        json.dump({"session": session}, f)
        f.flush()
        os.fsync(f.fileno())
    os.replace(new, file)
    return session


def is_newer(a: int, b: int, size: int) -> bool:
    """True if counter value a comes after b, also when the counter wrapped in between."""
    return 0 < (a - b) % size < size // 2


class Links:
    def __init__(self, drone: str, session: int, on_gcs: bool):
        self.drone, self.session, self.on_gcs = drone, session, on_gcs
        self._number = 0
        self._pending: OrderedDict[int, dict[str, Any]] = OrderedDict()
        self.heard: dict[str, float] = {}  # last time anything arrived
        self.both_ways: dict[str, float] = {}  # last time the other side said it hears us
        self._forget_peer(None)

    def _forget_peer(self, session: int | None) -> None:
        self.peer_session = session
        self._handled: OrderedDict[int, str | None] = OrderedDict()
        self._newest: dict[str, int] = {}
        self._confirm: OrderedDict[int, dict[str, int]] = OrderedDict()

    def expect(self, session: int) -> None:
        """The other side told its session during setup, for example after its counter was lost."""
        if session != self.peer_session:
            self._forget_peer(session)

    # Sending

    def queue_until_confirmed(self, message: Message, urgent: bool = False) -> int:
        """Returns the number of the message. ValueError if it can never be sent."""
        message = self._stamp(message)
        while message["number"] in self._pending:
            message = self._stamp(message)
        self._pending[message["number"]] = {"message": message, "data": pack(message), "urgent": urgent, "sent": {}}
        return message["number"]

    def _stamp(self, message: Message) -> Message:
        self._number = (self._number + 1) % BIG
        return {**message, "drone": self.drone, "session": self.session, "number": self._number}

    def cancel(self, numbers: Iterable[int]) -> None:
        for number in numbers:
            self._pending.pop(number, None)

    def waiting(self) -> dict[int, Message]:
        """Messages that were not confirmed yet, by number."""
        return {number: p["message"] for number, p in self._pending.items()}

    def due(self, link: str, now: float, limit: int | None = None) -> list[bytes]:
        """Queued messages for this link, urgent ones first, then those that waited longest."""
        ready = [p for p in self._pending.values()
                 if link not in p["sent"] or now - p["sent"][link] >= REPEAT_S[link]]
        ready.sort(key=lambda p: (not p["urgent"], p["sent"].get(link, -1e9)))
        for p in ready[:limit]:
            p["sent"][link] = now
        return [p["data"] for p in ready[:limit]]

    def has_urgent(self, link: str) -> bool:
        """An urgent message that was never sent on this link."""
        return any(p["urgent"] and link not in p["sent"] for p in self._pending.values())

    def beat(self, message: Message, link: str, now: float) -> bytes:
        """A call or status. It carries confirmations, and which links we hear the other side on."""
        numbers = [n for n, left in self._confirm.items() if left.get(link, 0) > 0][:MAX_CONFIRMED]
        for n in numbers:
            self._confirm[n][link] -= 1
            if not any(self._confirm[n].values()):
                del self._confirm[n]
        return pack(self._stamp({
            **message, "confirmed": numbers, "confirmed_session": self.peer_session or 0,
            **{f"heard_{name}": self.is_heard(name, now) for name in LINKS},
        }))

    # Receiving

    def receive(self, data: bytes, link: str, now: float) -> list[tuple[str, Message]]:
        """ValueError for damaged bytes or another drone's message. An old or repeated message returns nothing new."""
        message = unpack(data)
        if message["drone"] != self.drone:
            raise ValueError(f"Message for drone {message['drone']} on the link of drone {self.drone}")
        if (message["type"] in TO_DRONE) == self.on_gcs:
            raise ValueError("An echo of our own side")
        out: list[tuple[str, Message]] = []
        if self.peer_session is None:
            self._forget_peer(message["session"])
        elif message["session"] != self.peer_session:
            if not is_newer(message["session"], self.peer_session, 256):
                return []
            self._forget_peer(message["session"])
            out.append(("restarted", message))
        self.heard[link] = now
        return out + (self._beat_arrived if message["type"] in UNCONFIRMED else self._arrived)(message, link, now)

    def _beat_arrived(self, message: Message, link: str, now: float) -> list[tuple[str, Message]]:
        name, number = message["type"], message["number"]
        newest = self._newest.get(name)
        if newest is not None and number != newest and not is_newer(number, newest, BIG):
            return []
        out: list[tuple[str, Message]] = []
        if message[f"heard_{link}"]:
            self.both_ways[link] = now
        if message["confirmed_session"] == self.session:
            for n in message["confirmed"]:
                if n in self._pending:
                    out.append(("confirmed", self._pending.pop(n)["message"]))
        self._newest[name] = number
        out.append(("contact" if number == newest else "message", message))
        return out

    def _arrived(self, message: Message, link: str, now: float) -> list[tuple[str, Message]]:
        number, name = message["number"], kind(message)
        if number in self._handled:
            if self._handled[number] == "confirmed":
                self._confirm_again(number)
            return []
        self._handled[number] = None
        while len(self._handled) > REMEMBERED:
            self._handled.popitem(last=False)
        if any(is_newer(newer, number, BIG) and name in REPLACES.get(other, ())
               for other, newer in self._newest.items()):
            self.confirm(message)  # overtaken by a newer order on the other link
            return []
        if name not in self._newest or is_newer(number, self._newest[name], BIG):
            self._newest[name] = number
        if name != "refused":
            return [("message", message)]
        self.confirm(message)
        mine = self._pending.pop(message["order_number"], None) if message["order_session"] == self.session else None
        return [("refused", {**mine["message"], "reason": message["reason"]})] if mine else []

    def confirm(self, message: Message) -> None:
        """Call it when the message is stored safely. From then on it is never repeated."""
        if self._handled.get(message["number"]) == "refused":
            return
        self._handled[message["number"]] = "confirmed"
        self._confirm_again(message["number"])

    def _confirm_again(self, number: int) -> None:
        self._confirm[number] = {link: CONFIRM_TIMES for link in LINKS}

    def refuse(self, message: Message, reason: str) -> None:
        self._handled[message["number"]] = "refused"
        self.queue_until_confirmed({
            "type": "refused", "order_session": message["session"], "order_number": message["number"], "reason": reason,
        })

    # Health

    def is_heard(self, link: str, now: float) -> bool:
        return now - self.heard.get(link, -1e9) < HEARD_S

    def both_lost(self, now: float, limit_s: float) -> bool:
        """True only when neither link got through both ways for the time limit."""
        return all(now - self.both_ways.get(link, -1e9) >= limit_s for link in LINKS)
