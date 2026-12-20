"""Whose turn it is on LoRa. A drone speaks on LoRa only after it was called.

A drone counts as lost only when neither link works. That needs both links, so MissionControl decides it.
"""

from __future__ import annotations

import asyncio
from typing import Callable

from shared.links import Links
from shared.lora_link import LoraLink

ANSWER_S = 0.4  # a call, the longest usual report and a status take about 0.2 s on air, plus USB
PAUSE_S = 0.005


class RadioSchedule:
    def __init__(
        self, links: dict[str, Links], lora: LoraLink, take: Callable[[bytes], str | None], now: Callable[[], float]
    ):
        """`take` handles one received packet and returns the drone whose status it was, or None."""
        self.links, self.lora, self.take, self.now = links, lora, take, now
        self._called = {d: 0.0 for d in links}

    async def poll_drones(self) -> None:
        """Calls one drone after the other, all the time."""
        while True:
            await self.poll(self._next())

    def _next(self) -> str:
        """An abort that a drone did not get yet goes first, then the drone that waited longest."""
        return min(self.links, key=lambda d: (not self.links[d].has_urgent("lora"), self._called[d]))

    async def poll(self, d: str) -> None:
        """One turn: at most one queued message, the call, then the drone's report and status."""
        now = self.now()
        self._called[d] = now
        packets = self.links[d].due("lora", now, limit=1) + [self.links[d].beat({"type": "call"}, "lora", now)]
        for data in packets:
            if not await asyncio.to_thread(self.lora.send, data):
                break
        # SF7/BW125 adds five 1.024 ms symbols per 3.5 additional bytes.
        extra_bytes = max(0, sum(map(len, packets)) - 44)
        end = asyncio.get_running_loop().time() + ANSWER_S + extra_bytes * 0.0015
        while asyncio.get_running_loop().time() < end:
            data = self.lora.receive()
            if data is None:
                await asyncio.sleep(PAUSE_S)
            elif self.take(data) == d:  # the status is the last thing a drone sends in its turn
                return
