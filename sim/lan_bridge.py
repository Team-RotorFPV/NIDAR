"""Forward laptop LAN ports (Wi-Fi) into WSL2 translation layers so a real Pi connects without SSH tunnels."""

from __future__ import annotations

import argparse
import asyncio
import contextlib

TCP_PORTS = (15761, 15762, 15763, 9001, 9002, 9003, 8001, 8002, 8003, 19101, 19102, 19103)
UDP_PORTS = (24561, 24562, 24563, 24551, 24552, 24553)


async def _pump(reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
    try:
        while data := await reader.read(65536):
            writer.write(data)
            await writer.drain()
    except OSError:
        pass
    finally:
        with contextlib.suppress(OSError):
            writer.close()


async def _forward_tcp(port: int, target_host: str) -> asyncio.Server:
    async def handle(reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        far = None
        try:
            far_reader, far = await asyncio.open_connection(target_host, port)
            await asyncio.gather(_pump(reader, far), _pump(far_reader, writer))
        except OSError:
            pass
        finally:
            for w in filter(None, (writer, far)):
                with contextlib.suppress(OSError):
                    w.close()
                    await w.wait_closed()

    return await asyncio.start_server(handle, "0.0.0.0", port)


class _UdpBridge(asyncio.DatagramProtocol):
    def __init__(self, target: tuple[str, int] | None = None):
        self.target = target
        self.transport: asyncio.DatagramTransport | None = None
        self.peer: tuple[str, int] | None = None
        self.back: _UdpBridge | None = None

    def connection_made(self, transport) -> None:
        self.transport = transport

    def error_received(self, exc) -> None:
        pass

    def datagram_received(self, data: bytes, addr: tuple[str, int]) -> None:
        self.peer = addr
        dest = self.back.target or self.back.peer if self.back else None
        if dest and self.back and self.back.transport:
            self.back.transport.sendto(data, dest)


async def _forward_udp(port: int, wsl_ip: str) -> None:
    loop = asyncio.get_running_loop()
    near, far = _UdpBridge(), _UdpBridge((wsl_ip, port))
    near.back, far.back = far, near
    await loop.create_datagram_endpoint(lambda: near, local_addr=("0.0.0.0", port))
    await loop.create_datagram_endpoint(lambda: far, local_addr=("0.0.0.0", 0))


async def main() -> None:
    parser = argparse.ArgumentParser(description="Bridge Windows LAN ports to WSL translation layers")
    parser.add_argument("--wsl-ip", required=True, help="WSL2 IP for UDP forwarding")
    args = parser.parse_args()
    servers = [await _forward_tcp(port, "127.0.0.1") for port in TCP_PORTS]
    for port in UDP_PORTS:
        await _forward_udp(port, args.wsl_ip)
    print(f"LAN bridge ready: TCP {TCP_PORTS} -> 127.0.0.1, UDP {UDP_PORTS} -> {args.wsl_ip}", flush=True)
    try:
        await asyncio.Event().wait()
    finally:
        for server in servers:
            server.close()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
