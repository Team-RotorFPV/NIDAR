"""The layers under our real programs. In WSL, from the NIDAR folder: ~/nidar-sim/env/bin/python -m pytest sim -q"""

import asyncio
import os
import socket
import time

import numpy as np
import pytest
import websockets
from gz.msgs10.image_pb2 import RGB_INT8, Image
from gz.transport13 import Node

from drone.camera import Camera
from shared.lora_link import LoraLink
from sim.layers import relay
from sim.layers.faults import Faults
from sim.layers.lora import Air, Board, airtime
from sim.layers.webcam import Webcam


def test_x8_flow_belongs_to_sitl_without_a_rangefinder():
    from sim.arducopter import settings

    params = dict(line.split() for line in settings(3).splitlines())
    assert params["SIM_FLOW_ENABLE"] == "1" and params["FLOW_TYPE"] == "10"
    assert params["RNGFND1_TYPE"] == "0"


class Links:
    """faults.yaml without the file."""

    def __init__(self, **values):
        self.values = {"works": [True] * 3, "loss_pct": [0] * 3, **values}

    def get(self, layer, name, drone):
        return self.values[name][drone - 1]


def free_port(kind=socket.SOCK_STREAM):
    with socket.socket(type=kind) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


async def until(check, seconds=3.0):
    end = time.monotonic() + seconds
    while not (value := check()):
        assert time.monotonic() < end, "never happened"
        await asyncio.sleep(0.005)
    return value


def with_boards(tmp_path, links, test):
    async def run():
        air = Air(tmp_path, links)
        jobs = [asyncio.create_task(x.run()) for x in (air, *(Board(n, tmp_path) for n in range(4)))]
        ports = [LoraLink(str(tmp_path / f"lora{n}")) for n in range(4)]
        try:
            await until(lambda: all(p.is_open for p in ports) and len(air._boards) == 4)
            await test(ports)
        finally:
            for p in ports:
                await asyncio.to_thread(p.close)
            for job in jobs:
                job.cancel()

    asyncio.run(run())


def test_lora_airtime():
    assert airtime(11) == pytest.approx(0.0412, abs=0.0005) and airtime(33) == pytest.approx(0.0719, abs=0.0005)


def test_lora_reaches_every_other_board_and_takes_its_time(tmp_path):
    async def test(ports):
        packet, start = bytes(range(33)), time.monotonic()
        ports[0].send(packet)
        for p in ports[1:]:
            assert await until(p.receive) == packet
        assert time.monotonic() - start >= airtime(33)
        assert ports[0].receive() is None

    with_boards(tmp_path, Links(), test)


def test_lora_collision_lost_packets_and_a_dead_board(tmp_path):
    links = Links(works=[True, False, True], loss_pct=[0, 0, 100])

    async def test(ports):
        ports[0].send(b"hello")
        assert await until(ports[1].receive) == b"hello"
        await asyncio.sleep(0.1)
        assert ports[2].receive() is None and ports[3].receive() is None
        ports[0].send(b"A" * 20)
        ports[1].send(b"B" * 20)
        await asyncio.sleep(0.25)
        assert ports[0].receive() is None and ports[1].receive() is None

    with_boards(tmp_path, links, test)


def test_lora_board_keeps_four_packets_at_most(tmp_path):
    async def test(ports):
        for n in range(12):
            ports[0].send(bytes([n + 1]) * 30)
        await asyncio.sleep(1.2)
        got = 0
        while ports[1].receive() is not None:
            got += 1
        assert 4 <= got <= 5  # one in the air and four waiting

    with_boards(tmp_path, Links(), test)


def test_wifi_goes_silent_and_comes_back():
    async def run():
        works, near, far = [True], free_port(), free_port()

        async def echo(ws):
            async for data in ws:
                await ws.send(data)

        async with websockets.serve(echo, "127.0.0.1", far):
            server = await relay.tcp(near, far, lambda: works[0], lambda: 0.05)
            async with websockets.connect(f"ws://127.0.0.1:{near}") as ws:
                start = time.monotonic()
                await ws.send(b"x" * 300_000)  # a large picture
                assert await ws.recv() == b"x" * 300_000 and time.monotonic() - start >= 0.1
                works[0] = False
                await ws.send(b"during the gap")
                with pytest.raises(TimeoutError):
                    await asyncio.wait_for(ws.recv(), 0.4)
                with pytest.raises(TimeoutError):
                    await websockets.connect(f"ws://127.0.0.1:{near}", open_timeout=0.4)
                works[0] = True
                assert await asyncio.wait_for(ws.recv(), 1) == b"during the gap"
            server.close()

    asyncio.run(run())


def test_flight_data_goes_both_ways_and_can_be_lost():
    async def run():
        works, loss, near, gcs = [True], [0.0], free_port(socket.SOCK_DGRAM), free_port(socket.SOCK_DGRAM)
        await relay.udp(near, ("127.0.0.1", gcs), lambda: works[0], lambda: 0.0, lambda: loss[0])
        with socket.socket(type=socket.SOCK_DGRAM) as laptop, socket.socket(type=socket.SOCK_DGRAM) as rotor:
            for s in (laptop, rotor):
                s.setblocking(False)
            laptop.bind(("127.0.0.1", gcs))
            loop = asyncio.get_running_loop()
            rotor.sendto(b"heartbeat", ("127.0.0.1", near))
            data, layer = await asyncio.wait_for(loop.sock_recvfrom(laptop, 100), 1)
            assert data == b"heartbeat"
            laptop.sendto(b"upload", layer)
            assert await asyncio.wait_for(loop.sock_recv(rotor, 100), 1) == b"upload"
            for works[0], loss[0] in ((False, 0.0), (True, 1.0)):
                rotor.sendto(b"gone", ("127.0.0.1", near))
                with pytest.raises(TimeoutError):
                    await asyncio.wait_for(loop.sock_recv(laptop, 100), 0.2)

    asyncio.run(run())


def test_webcam_under_the_real_camera_code():
    topic, port = f"/test{os.getpid()}/camera", free_port()
    Webcam(topic, port, (1280, 720))
    publisher = Node().advertise(topic, Image)
    camera = Camera(f"http://127.0.0.1:{port}", 1280, 720)
    camera.start()
    image = Image(width=640, height=360, pixel_format_type=RGB_INT8, step=1920)
    delays, count, seen = [], 0, 0
    try:
        end = time.monotonic() + 6
        while time.monotonic() < end and len(delays) < 40:
            count = count % 200 + 5  # the brightness is the number of the image
            image.data = np.full((360, 640, 3), (count, 0, 0), np.uint8).tobytes()
            sent = time.time()
            publisher.publish(image)
            while time.time() - sent < 0.066:
                newest = camera.newest_image()
                if newest and abs(int(newest[1][360, 640, 2]) - count) <= 1 and count != seen:
                    delays.append(time.time() - sent)
                    seen = count
                    assert newest[1].shape == (720, 1280, 3) and newest[1][360, 640, 0] < 10  # red stays red
                time.sleep(0.002)
        assert len(delays) == 40, f"only {len(delays)} images arrived in time"
        print(f"\ncamera delay: usual {np.median(delays) * 1000:.0f} ms, worst {max(delays) * 1000:.0f} ms")
    finally:
        camera.close()


def test_faults_can_change_while_it_runs(tmp_path):
    file = tmp_path / "faults.yaml"
    file.write_text("wifi: {works: [yes, yes, no]}")
    faults = Faults(file)
    assert faults.get("wifi", "works", 1) is True and faults.get("wifi", "works", 3) is False
    for text, works in (("wifi: {works: [no, yes, no]}", False), ("wifi: [broken", False), ("wifi: {works: [yes, yes, no]}", True)):
        file.write_text(text)
        os.utime(file, (time.time() + len(text), time.time() + len(text)))
        assert faults.get("wifi", "works", 1) is works
