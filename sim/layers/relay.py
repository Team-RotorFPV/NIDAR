"""Passes network data on, the way a cable or Wi-Fi does. Nothing is read or changed."""

import asyncio
import contextlib
import random
from typing import Callable

CHECK_S = 0.05  # how often a broken link is tried again


async def tcp(
    listen: int,
    target: int,
    works: Callable[[], bool],
    delay_s: Callable[[], float] = lambda: 0.0,
    *,
    host: str = "127.0.0.1",
    target_host: str = "127.0.0.1",
) -> asyncio.Server:
    """While the link is down nothing gets through and nobody is told, so both ends have to notice the silence."""

    async def until_it_works() -> None:
        while not works():
            await asyncio.sleep(CHECK_S)

    async def pump(reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        loop, on_the_way = asyncio.get_running_loop(), asyncio.Queue(maxsize=100)

        async def arrive() -> None:
            while (item := await on_the_way.get()) is not None:
                await asyncio.sleep(max(0.0, item[0] - loop.time()))
                await until_it_works()
                writer.write(item[1])
                await writer.drain()

        async def depart() -> None:
            while data := await reader.read(65536):
                await on_the_way.put((loop.time() + delay_s(), data))
            await on_the_way.put(None)

        async with asyncio.TaskGroup() as tasks:
            tasks.create_task(arrive())
            tasks.create_task(depart())

    async def serve(reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        far = None
        try:
            await until_it_works()
            far_reader, far = await asyncio.open_connection(target_host, target)
            pumps = [asyncio.create_task(pump(reader, far)), asyncio.create_task(pump(far_reader, writer))]
            _, rest = await asyncio.wait(pumps, return_when=asyncio.FIRST_COMPLETED)
            for task in rest:
                task.cancel()
            await asyncio.gather(*pumps, return_exceptions=True)
        except OSError:
            pass  # the other end is not there yet, the program tries again
        finally:
            for end in filter(None, (writer, far)):
                end.close()
                with contextlib.suppress(OSError):
                    await end.wait_closed()

    return await asyncio.start_server(serve, host, listen)


class Udp(asyncio.DatagramProtocol):
    """One direction. `back` is the relay of the other direction, which answers to whoever sent here last."""

    def __init__(self, works, delay_s, loss):
        self.works, self.delay_s, self.loss = works, delay_s, loss
        self.sender, self.back, self.target = None, None, None

    def connection_made(self, transport):
        self.transport = transport

    def error_received(self, problem):
        pass  # the program behind it is not running yet

    def datagram_received(self, data, sender):
        self.sender = sender
        to = self.back.target or self.back.sender
        if to and self.works() and random.random() >= self.loss():
            asyncio.get_running_loop().call_later(self.delay_s(), self.back.transport.sendto, data, to)


async def udp(listen: int, target: tuple[str, int], works, delay_s, loss, *, host: str = "127.0.0.1") -> None:
    """Datagrams to `listen` go to `target`, and answers go back."""
    loop = asyncio.get_running_loop()
    near, far = Udp(works, delay_s, loss), Udp(works, delay_s, loss)
    near.back, far.back, far.target = far, near, target
    await loop.create_datagram_endpoint(lambda: near, local_addr=(host, listen))
    await loop.create_datagram_endpoint(lambda: far, local_addr=("0.0.0.0", 0))
