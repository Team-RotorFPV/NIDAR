"""A Pi that connects again while its old Wi-Fi connection is dead."""

import asyncio
from types import SimpleNamespace

from starlette.websockets import WebSocket

from gcs.main import Runtime


def test_dead_old_socket_does_not_block_the_new_one():
    async def run():
        async def receive():
            return {"type": "websocket.connect"}

        async def send(message):
            if message["type"] != "websocket.accept":
                raise OSError("the network is gone")

        old = WebSocket({"type": "websocket"}, receive, send)
        await old.accept()

        class New:
            messages = [{"type": "websocket.receive", "text": "hello"}, {"type": "websocket.disconnect"}]

            async def receive(self):
                return self.messages.pop(0)

        async def send_wifi(ws, d):
            await asyncio.sleep(10)

        said = []
        runtime = SimpleNamespace(_sockets={"1": old}, _send_wifi=send_wifi, _packet=None,
                                  _pi_said=lambda d, text: said.append(text), _guard=lambda call, *args: call(*args))
        await Runtime._serve_pi(runtime, New(), "1")
        assert said == ["hello"]
        assert runtime._sockets == {}

    asyncio.run(run())
