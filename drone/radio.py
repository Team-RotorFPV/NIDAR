"""Drone-side dual-link messaging: Wi-Fi WebSocket + polled LoRa over shared.links.Links."""

from __future__ import annotations

import asyncio
import hashlib
import json
import time
from typing import Any, Callable

from shared.links import Links
from shared.lora_link import LoraLink
from shared.messages import Message, program_version

WIFI_RECONNECT_S = 1.0


def verify_setup_checksum(data: dict[str, Any]) -> bool:
    """Verify the GCS setup_data bundle checksum without importing gcs/."""
    expected = data.get("checksum")
    if not isinstance(expected, str):
        return False
    payload = {k: v for k, v in data.items() if k != "checksum"}
    canonical = json.dumps(payload, sort_keys=True, separators=(",", ":"), ensure_ascii=True)
    return hashlib.sha256(canonical.encode("utf-8")).hexdigest()[:16] == expected


class DroneRadio:
    """Connects one drone to the GCS over both LoRa (respond-only) and Wi-Fi WebSocket."""

    def __init__(
        self,
        drone_id: str,
        session: int,
        *,
        on_message: Callable[[Message], None],
        on_setup: Callable[[dict[str, Any]], str | None],
        build_status: Callable[[], dict[str, Any]],
        stored_checksum: Callable[[], str | None],
        lora: LoraLink | None = None,
    ) -> None:
        self.drone_id = str(drone_id)
        self.session = int(session)
        self.links = Links(self.drone_id, self.session, on_gcs=False)
        self._on_message = on_message
        self._on_setup = on_setup
        self._build_status = build_status
        self._stored_checksum = stored_checksum
        self.lora = lora
        self._ws: Any = None
        self._wifi_wake = asyncio.Event()

    def queue(self, message: Message, *, urgent: bool = False) -> None:
        self.links.queue_until_confirmed(message, urgent=urgent)
        self._wifi_wake.set()

    def refuse(self, message: Message, reason: str) -> None:
        self.links.refuse(message, reason)
        self._wifi_wake.set()

    def send_status(self, link: str, now: float | None = None) -> bytes:
        now = time.monotonic() if now is None else now
        return self.links.beat({"type": "status", **self._build_status()}, link, now)

    def handle_packet(self, data: bytes, link: str, now: float | None = None) -> bool:
        """Process one incoming packet. Returns True if a call arrived (triggers LoRa reply)."""
        now = time.monotonic() if now is None else now
        called = False
        for what, msg in self.links.receive(data, link, now):
            if msg["type"] == "call":
                called = True
            elif what == "message":
                try:
                    self._on_message(msg)
                except Exception as problem:
                    print(f"Drone {self.drone_id}: failed to handle {msg.get('type')}: {problem!r}", flush=True)
                    if self.links._handled.get(msg["number"]) != "refused":
                        self.refuse(msg, "other reason")
                else:
                    self.links.confirm(msg)
        if link == "lora" and called and self.lora is not None:
            for pkt in self.links.due("lora", now, limit=1):
                self.lora.send(pkt)
            self.lora.send(self.send_status("lora", now))
        return called

    def poll_lora(self) -> None:
        if self.lora is None:
            return
        while (data := self.lora.receive()) is not None:
            try:
                self.handle_packet(data, "lora")
            except ValueError:
                continue

    def _setup_ack(self) -> str:
        return json.dumps({
            "type": "setup",
            "checksum": self._stored_checksum(),
            "version": program_version(),
            "session": self.session,
        })

    async def run_wifi(self, url: str, stop: asyncio.Event | None = None) -> None:
        import websockets

        while stop is None or not stop.is_set():
            try:
                async with websockets.connect(url, open_timeout=3, ping_interval=5, ping_timeout=5) as ws:
                    self._ws = ws
                    await ws.send(self._setup_ack())
                    sender = asyncio.create_task(self._wifi_send_loop(ws))
                    try:
                        async for raw in ws:
                            if isinstance(raw, bytes):
                                try:
                                    self.handle_packet(raw, "wifi")
                                except ValueError:
                                    continue
                            else:
                                self._handle_text(raw)
                                await ws.send(self._setup_ack())
                    finally:
                        sender.cancel()
                        self._ws = None
            except Exception:
                await asyncio.sleep(WIFI_RECONNECT_S)

    async def _wifi_send_loop(self, ws: Any) -> None:
        last_status = 0.0
        while True:
            self._wifi_wake.clear()
            now = time.monotonic()
            for pkt in self.links.due("wifi", now):
                await ws.send(pkt)
            if now - last_status >= 0.33:
                last_status = now
                try:
                    status = self.send_status("wifi", now)
                except ValueError:
                    status = None  # one status that cannot be built must not stop Wi-Fi for good
                if status is not None:
                    await ws.send(status)
            try:
                await asyncio.wait_for(self._wifi_wake.wait(), timeout=0.15)
            except TimeoutError:
                pass

    def _handle_text(self, text: str) -> None:
        msg = json.loads(text)
        if not isinstance(msg, dict) or msg.get("type") != "setup" or not isinstance(msg.get("data"), dict):
            return
        data = msg["data"]
        if not verify_setup_checksum(data):
            return
        self._on_setup(data)
