"""The Heltec boards on virtual USB ports, and the air between them.

Each board does what lora/lora_bridge.ino does: 4 packets wait at most, it cannot send and receive at the same time,
and it makes no decisions. Two boards that send at the same time destroy each other's packet.
Every board runs in the window of its own hardware. The air runs on the laptop, and the boards connect to it.
"""

import asyncio
import math
import os
import random
import tty
from pathlib import Path

from shared.lora_link import decode, encode

WAITING = 4
SYMBOL_S = 0.001024  # spreading factor 7, 125 kHz


def airtime(size: int) -> float:
    """Seconds one packet is in the air: SF7, coding rate 4/5, 8 symbols of preamble, checksum."""
    return (12.25 + 8 + max(0, math.ceil((8 * size + 16) / 28)) * 5) * SYMBOL_S


class Board:
    """Board 0 is the laptop's, 1 to 3 are the drones'."""

    def __init__(self, number: int, folder: Path, tcp_port: int | None = None, host: str = "127.0.0.1"):
        self.number, self._folder, self._rest = number, folder, b""
        self._tcp_port, self._host = tcp_port, host
        self._tcp_clients: set[asyncio.StreamWriter] = set()
        self.waiting: asyncio.Queue[bytes] = asyncio.Queue(WAITING)
        folder.mkdir(parents=True, exist_ok=True)
        self.usb, self._far_end = os.openpty()
        tty.setraw(self._far_end)
        os.set_blocking(self.usb, False)
        port = folder / f"lora{number}"
        port.unlink(missing_ok=True)
        port.symlink_to(os.ttyname(self._far_end))
        asyncio.get_running_loop().add_reader(self.usb, self._from_usb)

    async def run(self) -> None:
        server = None
        if self._tcp_port is not None:
            server = await asyncio.start_server(self._tcp_client, self._host, self._tcp_port)
        try:
            while True:
                try:
                    reader, writer = await asyncio.open_unix_connection(str(self._folder / "air"))
                except OSError:  # the air is not there yet, or the laptop is off
                    await asyncio.sleep(0.5)
                    continue
                writer.write(bytes([self.number]))
                sending = asyncio.create_task(self._send(writer))
                try:
                    while size := await reader.read(1):
                        self._to_usb(await reader.readexactly(size[0]))
                except (OSError, asyncio.IncompleteReadError):
                    pass
                sending.cancel()
                writer.close()
        finally:
            if server is not None:
                server.close()

    async def _send(self, writer: asyncio.StreamWriter) -> None:
        while True:
            packet = await self.waiting.get()
            writer.write(bytes([len(packet)]) + packet)
            await asyncio.sleep(airtime(len(packet)))

    def _queue_frames(self, data: bytes, rest: bytes) -> bytes:
        *frames, rest = (rest + data).split(b"\0")
        for frame in frames:
            try:
                packet = decode(frame)
                if 0 < len(packet) < 256:
                    self.waiting.put_nowait(packet)
            except (ValueError, asyncio.QueueFull):
                pass  # the real board drops it without a word too
        return rest

    def _from_usb(self) -> None:
        self._rest = self._queue_frames(os.read(self.usb, 4096), self._rest)

    async def _tcp_client(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        self._tcp_clients.add(writer)
        rest = b""
        try:
            while chunk := await reader.read(4096):
                rest = self._queue_frames(chunk, rest)
        except OSError:
            pass
        finally:
            self._tcp_clients.discard(writer)
            writer.close()

    def _to_usb(self, packet: bytes) -> None:
        frame = encode(packet)
        try:
            os.write(self.usb, frame)
        except BlockingIOError:
            pass  # no program reads this port
        for writer in list(self._tcp_clients):
            try:
                writer.write(frame)
            except OSError:
                self._tcp_clients.discard(writer)


class Air:
    def __init__(self, folder: Path, faults):
        self._folder, self.faults = folder, faults
        self._boards: dict[int, asyncio.StreamWriter] = {}
        self._sending: dict[int, bool] = {}  # board: is its packet still whole

    async def run(self) -> None:
        self._folder.mkdir(parents=True, exist_ok=True)
        (self._folder / "air").unlink(missing_ok=True)
        async with await asyncio.start_unix_server(self._board, str(self._folder / "air")) as server:
            await server.serve_forever()

    async def _board(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        number = None
        try:
            number = (await reader.readexactly(1))[0]
            self._boards[number] = writer
            while True:
                await self._send(number, await reader.readexactly((await reader.readexactly(1))[0]))
        except (OSError, asyncio.IncompleteReadError):
            pass  # switched off
        finally:
            if self._boards.get(number) is writer:
                del self._boards[number]
            writer.close()

    async def _send(self, number: int, packet: bytes) -> None:
        busy = {number, *self._sending}  # these cannot hear this packet
        for other in self._sending:
            self._sending[other] = False
        self._sending[number] = len(busy) == 1
        await asyncio.sleep(airtime(len(packet)))
        if self._sending.pop(number):
            for other, writer in self._boards.items():
                if other not in busy and not self._is_lost(number, other):
                    writer.write(bytes([len(packet)]) + packet)

    def _is_lost(self, a: int, b: int) -> bool:
        return any(not self.faults.get("lora", "works", d) or random.random() * 100 < self.faults.get("lora", "loss_pct", d)
                   for d in (a, b) if d)
