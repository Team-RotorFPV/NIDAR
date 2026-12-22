"""The whole GCS program against simulated drones that are reached only over the real protocols.

Real here: the web server, HTTP actions, both WebSockets, MAVLink 2 over UDP, the USB framing of the LoRa board,
packed messages, JPEG pictures and the process of the picture model. Nothing writes into the state directly.
"""

import asyncio
import contextlib
import json
import math
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

import cv2
import httpx
import numpy as np
import pytest
import uvicorn
import websockets
from pymavlink.dialects.v20 import ardupilotmega as mav
from test_links import Board
from test_mavlink import FakeArduPilotPeer, _params_for_drone

from gcs.main import PictureModel, Runtime, checked_settings
from gcs.planner import recompute_checksum
from gcs.screen.server import create_app
from shared.geo import distance, to_gps, to_metres
from shared.links import Links
from shared.lora_link import LoraLink, decode, encode
from shared.messages import HEALTH, program_version
from shared.settings import load_mission_bundle

ORIGIN = [-35.363261, 149.165230]
KML = (Path(__file__).parent / "data" / "reference.kml").read_text(encoding="utf-8")
SETTINGS, DRONES = load_mission_bundle()
CORNERS = {"1": [-1.5, 0], "2": [1.5, 0], "3": [0, 0]}
MODES = {"AUTO": 3, "GUIDED": 4, "RTL": 6, "LAND": 9}


class SeesBrightPictures:
    """A model that really looks at the picture: bright means a person at image centre."""

    def predict(self, image, **options):
        h, w = image.shape[:2]
        hit = image.mean() > 100
        # Compact box around image centre (below MAX_FULL_FRAME_BOX_FRAC = 0.25).
        boxes = type("Boxes", (), {
            "conf": [0.9] if hit else [],
            "xyxy": [[w * 0.4, h * 0.4, w * 0.6, h * 0.6]] if hit else [],
        })
        return [type("Result", (), {"boxes": boxes})]


def load_bright(file):
    return SeesBrightPictures()


def jpeg(brightness, size=(72, 128)):
    return cv2.imencode(".jpg", np.full((*size, 3), brightness, np.uint8))[1].tobytes()


def free_udp_port():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class Drone:
    """What is true about one simulated drone. Its Pixhawk and its Pi both look here."""

    def __init__(self, d):
        self.d, self.cfg = d, DRONES[d]
        self.xy, self.height, self.battery = list(CORNERS[d]), 0.0, 100
        self.state, self.armed, self.mode = "Ready", False, "AUTO"
        self.gps_ok, self.booted = True, time.time()


class Pixhawk(threading.Thread):
    """ArduPilot's side of MAVLink over UDP, built on the peer of test_mavlink.py."""

    def __init__(self, drone, port):
        super().__init__(daemon=True)
        params = _params_for_drone(drone.cfg, SETTINGS)
        params["MAV_GCS_SYSID"] = 200 + int(drone.d)
        self.drone, self.peer = drone, FakeArduPilotPeer(int(drone.d), params=params)
        self.peer.home_gps = to_gps(*CORNERS[drone.d], ORIGIN)
        self.port, self.stopping = port, False

    def run(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.settimeout(0.01)
        sock.bind(("127.0.0.1", 0))
        sent = 0.0
        while not self.stopping:
            with contextlib.suppress(TimeoutError, ConnectionError):
                while True:
                    self.peer.gcs_to_peer.append(sock.recv(4096))
            if time.time() - sent > 0.25:
                sent = time.time()
                self.telemetry()
            self.peer._pump()
            while self.peer.peer_to_gcs:
                sock.sendto(self.peer.peer_to_gcs.popleft(), ("127.0.0.1", self.port))
        sock.close()

    def telemetry(self):
        x, out = self.drone, self.peer.peer_mav
        self.peer.armed = x.armed
        lat, lon = (round(v * 1e7) for v in to_gps(*x.xy, ORIGIN))
        home = [round(v * 1e7) for v in self.peer.home_gps]
        flags = mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (mav.MAV_MODE_FLAG_SAFETY_ARMED if x.armed else 0)
        out.heartbeat_send(mav.MAV_TYPE_QUADROTOR, mav.MAV_AUTOPILOT_ARDUPILOTMEGA, flags, MODES[x.mode], 0)
        out.gps_raw_int_send(0, 3 if x.gps_ok else 1, lat, lon, 584000, 100, 100, 0, 0, 12)
        out.global_position_int_send(0, lat, lon, 584000, round(x.height * 1000), 0, 0, 0, 0)
        prearm = mav.MAV_SYS_STATUS_PREARM_CHECK
        out.sys_status_send(prearm, prearm, prearm, 0, 24000, 0, x.battery, 0, 0, 0, 0, 0, 0)
        out.home_position_send(*home, 584000, 0, 0, 0, [1, 0, 0, 0], 0, 0, 0)
        out.system_time_send(round(time.time() * 1e6), round((time.time() - x.booted) * 1000))


class Pi:
    """The drone program, as far as the GCS can see it. Every movement takes a moment instead of a minute."""

    def __init__(self, drone, field):
        self.x, self.field, self.d = drone, field, drone.d
        self.links = Links(drone.d, 3, on_gcs=False)
        self.setup, self.version, self.wifi = None, program_version(), True
        self.plan_number, self.strips, self.strip, self.done = None, [], None, []
        self.list_number, self.targets, self.target, self.served = None, [], None, []
        self.kits = 5 if drone.d == "3" else None
        self.orders, self.socket = [], None

    def status(self):
        x = self.x
        here = to_metres(*to_gps(*x.xy, ORIGIN), self.setup["origin"]) if self.setup else None
        work = {"target": self.target, "list_number": self.list_number, "kits": self.kits} if self.d == "3" else \
            {"strip": self.strip, "plan_number": self.plan_number}
        return {"type": "status", "x": here and here[0], "y": here and here[1], "height": x.height, "battery": x.battery,
                "mode": x.mode, "state": x.state, "armed": x.armed, "pilot": False, "error": None,
                "health": dict.fromkeys(HEALTH, True), **work}

    def take(self, data, link):
        for what, m in self.links.receive(data, link, time.monotonic()):
            if what == "message" and m["type"] != "call":
                name = m.get("order", m["type"])
                self.orders.append(name)
                getattr(self, f"do_{name}")(m)

    def ok(self, m):
        self.links.confirm(m)

    def later(self, seconds, change):
        self.field.loop.call_later(seconds, change)

    def do_launch(self, m):
        if self.x.state != "Ready":
            return self.links.refuse(m, "not ready")
        self.ok(m)
        self.x.state, self.x.armed = "TakingOff", True
        self.later(0.5, self.fly)

    def fly(self):
        self.x.xy, self.x.height = [30.0 if self.d != "2" else -30.0, 30.0], self.x.cfg["height_m"]
        self.x.state = "Flying" if self.d == "3" else "Searching"
        self.strip = self.strips.pop(0) if self.strips else None
        self.x.mode = "GUIDED" if self.d == "3" else "AUTO"
        self.deliver_next()

    def do_strip_list(self, m):
        self.ok(m)
        self.plan_number, self.strips = m["plan_number"], m["strips"]
        if self.strips and self.x.state == "WaitingToLand":
            self.x.state, self.x.mode, self.strip = "Searching", "AUTO", self.strips.pop(0)

    def do_targets(self, m):
        self.ok(m)
        self.list_number, self.targets = m["list_number"], m["targets"]
        if self.x.state in ("Hovering", "WaitingToLand"):
            self.x.state = "Flying"
        self.deliver_next()

    def deliver_next(self):
        if self.x.state == "Flying" and self.targets:
            self.x.state, self.target = "Delivering", self.targets[0]["id"]
            self.later(0.8, self.drop)

    def drop(self):
        t = self.targets.pop(0)
        self.kits -= 1
        self.served.append({"survivor": t["id"], "x": t["x"], "y": t["y"]})
        self.links.queue_until_confirmed({"type": "delivery", "survivor": t["id"], "result": "delivered",
                                          "x": t["x"] + 0.4, "y": t["y"], "kits_left": self.kits})
        self.x.state, self.target = "Hovering", None
        self.field.photos.append((self.d, "proof", t["id"], jpeg(120), time.time()))

    def do_go_wait(self, m):
        self.ok(m)
        self.x.state, self.x.mode, self.strip, self.target = "WaitingToLand", "GUIDED", None, None
        self.x.xy = to_metres(*to_gps(*self.setup["waiting"][self.d], self.setup["origin"]), ORIGIN)

    do_return_all = do_go_wait

    def do_land(self, m):
        self.ok(m)
        self.x.state, self.x.mode = "Landing", "RTL"
        self.later(0.5, self.down)

    def down(self):
        self.x.xy, self.x.height, self.x.armed = list(CORNERS[self.d]), 0.0, False
        self.x.state, self.x.mode = "Landed", "AUTO"

    def do_kits(self, m):
        self.ok(m)
        self.kits, self.x.state = m["count"], "Ready"

    def do_full_state(self, m):
        self.ok(m)
        self.links.queue_until_confirmed({
            "type": "full_state", "plan_number": self.plan_number, "strips_done": self.done,
            "list_number": self.list_number, "kits": self.kits, "served": self.served})

    def person(self, sid, at, brightness=200):
        """Someone exactly below the drone, seen by the scout, with the picture timestamped to the report."""
        now = time.time()
        self.links.queue_until_confirmed({
            "type": "person", "id": sid, "time": now, "confidence": 0.8, "x": at[0], "y": at[1], "height": 25.0,
            "heading": 90.0, "roll": 0.0, "pitch": 0.0, "px": 640, "py": 360})
        if brightness is not None:
            self.field.photos.append((self.d, "detection", sid, jpeg(brightness, size=(720, 1280)), now))

    async def talk(self, url):
        """The control socket. It connects again when it is closed."""
        while True:
            if not self.wifi:
                await asyncio.sleep(0.05)
                continue
            with contextlib.suppress(OSError, websockets.WebSocketException):
                async with websockets.connect(f"{url}/ws/control/{self.d}") as self.socket:
                    await self.tell_setup()
                    sender = asyncio.create_task(self.send())
                    try:
                        async for data in self.socket:
                            if isinstance(data, bytes):
                                self.take(data, "wifi")
                            else:
                                self.setup = json.loads(data)["data"]
                                await self.tell_setup()
                    finally:
                        sender.cancel()
            await asyncio.sleep(0.05)

    async def tell_setup(self):
        checksum = self.setup and recompute_checksum({k: v for k, v in self.setup.items() if k != "checksum"})
        await self.socket.send(json.dumps(
            {"type": "setup", "checksum": checksum, "version": self.version, "session": self.links.session}))

    async def send(self):
        while True:
            now = time.monotonic()
            for data in self.links.due("wifi", now) + [self.links.beat(self.status(), "wifi", now)]:
                await self.socket.send(data)
            await asyncio.sleep(0.2)

    def say_on_lora(self):
        now = time.monotonic()
        return self.links.due("lora", now, limit=1) + [self.links.beat(self.status(), "lora", now)]


class RadioBoard(Board):
    """The laptop's LoRa board, with all drones in range. They answer only when they are called."""

    def __init__(self, field):
        super().__init__()
        self.field, self.works, self.rest = field, True, b""

    def write(self, data):
        *frames, self.rest = (self.rest + data).split(b"\0")
        if self.works:
            for frame in frames:
                self.field.loop.call_soon_threadsafe(self.on_air, decode(frame))

    def on_air(self, data):
        for pi in self.field.pis.values():
            with contextlib.suppress(ValueError):
                pi.take(data, "lora")
                if data[2] == 1:  # a call
                    for answer in pi.say_on_lora():
                        self.to_laptop += encode(answer)


class Field:
    """The GCS program and three drones. `drones` says which ones are switched on."""

    def __init__(self, folder, drones="123", model=True):
        self.folder, self.model, self.photos = folder, model, []
        self.drones = {d: Drone(d) for d in drones}
        self.pis = {d: Pi(x, self) for d, x in self.drones.items()}
        self.ports = {d: free_udp_port() for d in "123"}
        self.pixhawks = {d: Pixhawk(x, self.ports[d]) for d, x in self.drones.items()}
        self.board = RadioBoard(self)

    async def __aenter__(self):
        self.loop = asyncio.get_running_loop()
        for pixhawk in self.pixhawks.values():
            pixhawk.start()
        with socket.socket() as s:
            s.bind(("127.0.0.1", 0))
            self.port = s.getsockname()[1]
        self.url = f"ws://127.0.0.1:{self.port}"
        self.http = httpx.AsyncClient(base_url=f"http://127.0.0.1:{self.port}", timeout=10)
        await self.start_gcs()
        self.tasks = [asyncio.create_task(pi.talk(self.url)) for pi in self.pis.values()]
        self.tasks += [asyncio.create_task(self.media(d)) for d in self.pis]
        return self

    async def __aexit__(self, *problem):
        for task in self.tasks:
            task.cancel()
        await asyncio.gather(*self.tasks, return_exceptions=True)
        await self.stop_gcs()
        await self.http.aclose()
        for pixhawk in self.pixhawks.values():
            pixhawk.stopping = True
            pixhawk.join(2)

    async def start_gcs(self):
        self.runtime = Runtime(
            self.folder, lora=LoraLink("COM5", open_port=lambda *a, **k: self.board),
            model=PictureModel("model.pt", 0.25, load_bright) if self.model else None,
            mavlink={d: f"udpin:127.0.0.1:{port}" for d, port in self.ports.items()},
        )
        self.server = uvicorn.Server(uvicorn.Config(create_app(self.runtime), port=self.port, log_level="error",
                                                    timeout_graceful_shutdown=1))
        await self.runtime.start()
        self.serving = asyncio.create_task(self.server.serve())
        while not self.server.started:
            await asyncio.sleep(0.01)

    async def stop_gcs(self):
        self.server.should_exit = True
        await self.serving
        await self.runtime.close()
        if self.runtime.failed.done():
            self.runtime.failed.result()

    async def media(self, d):
        """The Pi's Wi-Fi sender: video all the time, pictures when there are some."""
        while True:
            with contextlib.suppress(OSError, websockets.WebSocketException):
                async with websockets.connect(f"{self.url}/ws/media/{d}") as ws:
                    while True:
                        await ws.send(jpeg(60))
                        for photo in [p for p in self.photos if p[0] == d]:
                            await ws.send(json.dumps(
                                {"type": "picture", "kind": photo[1], "id": photo[2], "image_time": photo[4]}))
                            await ws.send(photo[3])
                            answer = json.loads(await ws.recv())
                            assert answer["ok"], answer
                            self.photos.remove(photo)
                        await asyncio.sleep(0.2)
            await asyncio.sleep(0.05)

    async def see(self):
        return (await self.http.get("/api/state")).json()

    async def press(self, action, **data):
        answer = await self.http.post("/api/action", json={"action": action, **data})
        return answer.json()

    async def until(self, condition, seconds=20):
        end = time.monotonic() + seconds
        while True:
            snap = await self.see()
            if condition(snap):
                return snap
            assert time.monotonic() < end, (
                snap["stage"], snap["ready"], snap["setup"]["error"], snap["pad"], snap["messages"][-6:])
            await asyncio.sleep(0.05)

    async def prepare(self):
        """KML, plan and upload, the way the operator does it."""
        assert (await self.press("load_kml", kml=KML))["ok"]
        await self.until(lambda s: s["setup"]["boundary"])
        planned = await self.press("plan", settings={"hover_limit_s": 50}, drones={"3": {"speed_mps": 9}})
        assert planned == {"ok": True}
        assert (await self.press("upload"))["ok"]
        return await self.until(lambda s: not s["setup"]["busy"])

    async def launch(self):
        await self.prepare()
        await self.until(lambda s: all(s["ready"][d] == [] for d in self.drones))
        assert (await self.press("start")) == {"ok": True}
        scouts = [d for d in self.drones if d != "3"]
        await self.until(lambda s: all(s["drones"][d]["launch"]["state"] == "Clear" for d in scouts))


def play(test):
    asyncio.run(test)


def test_whole_mission(tmp_path):
    async def mission():
        async with Field(tmp_path / "run") as f:
            snap = await f.prepare()
            assert snap["setup"]["error"] == "" and distance(to_metres(*snap["setup"]["origin"], ORIGIN), [0, 0]) < 1.83  # on the pad
            assert snap["plan"]["settings"]["hover_limit_s"] == 50 and snap["plan"]["drones"]["3"]["speed_mps"] == 9
            assert f.pis["2"].setup["strips"] == snap["plan"]["strips"]
            for d in "123":
                assert len(f.pixhawks[d].peer.missions[mav.MAV_MISSION_TYPE_FENCE]) == 4
            assert len(f.pixhawks["1"].peer.missions[mav.MAV_MISSION_TYPE_MISSION]) == len(snap["plan"]["missions"]["1"])
            await f.launch()
            assert f.pis["1"].orders[:2] == ["strip_list", "launch"]
            assert (await f.press("plan"))["ok"] is False and (await f.press("load_kml", kml=KML))["ok"] is False

            # One scout loses Wi-Fi. Its report comes over LoRa without a picture (never auto-confirmed).
            f.pis["1"].wifi = False
            await f.pis["1"].socket.close()
            f.pis["1"].person("1-01", [60, 100], brightness=None)
            f.pis["2"].person("2-01", [-60, 120], brightness=200)
            f.pis["2"].person("2-02", [-100, 60], brightness=10)
            snap = await f.until(lambda s: len(s["survivors"]) == 3 and s["survivors"]["2-02"]["status"] == "Doubtful"
                                 and s["survivors"]["1-01"]["status"] == "Doubtful"
                                 and s["survivors"]["2-01"]["status"] == "Confirmed")
            assert snap["survivors"]["1-01"]["x"] == pytest.approx(60, abs=0.1)
            picture = snap["images"]["2-01"]["paths"][0]
            assert (await f.http.get(f"/api/pictures/{picture}")).headers["content-type"] == "image/jpeg"

            snap = await f.until(lambda s: s["survivors"]["2-01"]["job"] == "Delivered"
                                 and s["survivors"]["2-01"]["proofs"])
            assert snap["survivors"]["2-01"]["exact"] and snap["survivors"]["2-01"]["x"] == pytest.approx(-59.6, abs=0.1)
            assert f.pis["3"].kits == snap["x8"]["kits"] == 4
            assert snap["survivors"]["1-01"]["job"] == snap["survivors"]["2-02"]["job"] == "Open"
            assert not snap["drones"]["1"]["lost"] and snap["stage"] == "Running"
            assert snap["drones"]["1"]["links"]["lora"] > snap["now"] - 3

            assert snap["blocked"]["restart"]["2"] == ["it has to land first"]
            assert (await f.press("pause", drone="2"))["ok"]
            await f.until(lambda s: s["drones"]["2"]["state"] == "WaitingToLand")
            assert "go_wait" in f.pis["2"].orders and (await f.press("resume", drone="2"))["ok"]
            await f.until(lambda s: s["drones"]["2"]["state"] == "Searching")
            assert (await f.press("new_mission"))["error"] == "bring all drones home first, with Return all"

            assert (await f.press("return_all")) == {"ok": True}
            snap = await f.until(lambda s: s["stage"] == "Done", 40)
            assert snap["safe_to_approach"] == ["1", "2", "3"]
            assert [f.pis[d].orders[-2:] for d in "123"] == [["return_all", "land"]] * 3
            report = (await f.http.get("/api/report")).json()
            assert report["kits_delivered"] == 1 and report["finish_reason"] == "return all"
            assert report == json.loads((f.folder / "report.json").read_text(encoding="utf-8"))
            row = next(s for s in report["survivors"] if s["id"] == "2-01")
            for path in row["pictures"] + row["proofs"]:
                assert (f.folder / path).is_file()

            old = snap["plan"]["checksum"]
            f.pis["1"].wifi = True
            for d in "123":
                f.drones[d].state = "Ready"  # as the drone program says as soon as it is disarmed
            await f.until(lambda s: s["up"]["1"]["wifi"])
            assert (await f.press("new_mission")) == {"ok": True}
            snap = await f.until(lambda s: s["stage"] in ("Uploaded", "Ready") and not s["setup"]["busy"])
            assert snap["plan"]["checksum"] != old and not snap["survivors"] and snap["setup"]["error"] == ""
            assert all(f.pis[d].setup["checksum"] == snap["plan"]["checksum"] for d in "123")
            assert json.loads((f.folder / "report-1.json").read_text(encoding="utf-8"))["kits_delivered"] == 1

    play(mission())


def test_gcs_restart_in_flight(tmp_path):
    async def mission():
        async with Field(tmp_path / "run") as f:
            await f.launch()
            f.pis["1"].person("1-01", [60, 100], brightness=200)
            await f.until(lambda s: s["survivors"].get("1-01", {}).get("job") == "Delivered")
            before = len(f.pis["1"].orders)
            await f.stop_gcs()
            f.pis["2"].person("2-01", [-60, 120], brightness=200)  # found while the GCS was down
            await f.start_gcs()
            assert (await f.see())["stage"] == "Recovering"
            snap = await f.until(lambda s: s["survivors"].get("2-01", {}).get("job") == "Delivered")
            assert snap["stage"] == "Running" and snap["x8"]["kits"] == 3
            assert f.pis["1"].orders[before:] == ["full_state"]  # no second launch
            assert f.runtime.links["1"].session == 1
            assert (await f.press("land_all")) == {"ok": True}
            await f.until(lambda s: all("land_all" in pi.orders for pi in f.pis.values()))

    Pi.do_land_all = Pi.do_land
    play(mission())


def test_fixed_scout_is_uploaded_again_and_launches_late(tmp_path):
    async def mission():
        async with Field(tmp_path / "run", drones="12") as f:
            f.pixhawks["2"].peer.params["RTL_ALT"] = 100.0
            await f.prepare()
            await f.until(lambda s: s["ready"]["1"] == [])
            assert (await f.press("start"))["ok"]
            await f.until(lambda s: s["drones"]["1"]["launch"]["state"] == "Clear")
            assert (await f.press("late_launch", drone="2"))["error"] == "check failed: pixhawk_settings"
            f.pixhawks["2"].peer.params["RTL_ALT"] = 2500.0
            flying = len(f.pixhawks["1"].peer.received_gcs_msgs)
            assert (await f.press("upload"))["ok"]
            await f.until(lambda s: s["can_launch"] == ["2"])
            sent = {m.get_type() for m in f.pixhawks["1"].peer.received_gcs_msgs[flying:]}
            assert not sent & {"MISSION_CLEAR_ALL", "MISSION_COUNT", "MISSION_ITEM_INT", "MISSION_REQUEST_LIST"}
            assert (await f.press("late_launch", drone="2"))["ok"]
            pressed = time.monotonic()
            await f.until(lambda s: s["drones"]["2"]["launch"]["state"] == "Clear")
            assert time.monotonic() - pressed > 10 and f.pis["2"].orders == ["strip_list", "launch"]

    play(mission())


def test_restart_before_start_reads_everything_back_again(tmp_path):
    async def mission():
        async with Field(tmp_path / "run", drones="1") as f:
            await f.prepare()
            await f.until(lambda s: s["stage"] == "Ready")
            await f.stop_gcs()
            f.pixhawks["1"].peer.missions[mav.MAV_MISSION_TYPE_MISSION].pop()  # someone changed it meanwhile
            await f.start_gcs()
            snap = await f.until(lambda s: s["drones"]["1"]["verified"])
            assert snap["drones"]["1"]["verified"]["mission"] is False and "plan not verified" in snap["ready"]["1"]
            assert "Mission count mismatch" in snap["setup"]["error"]
            assert len(f.pixhawks["1"].peer.missions[mav.MAV_MISSION_TYPE_FENCE]) == 4  # only read, not uploaded
            assert (await f.press("upload"))["ok"]
            await f.until(lambda s: s["ready"]["1"] == [])

    play(mission())


def test_only_real_and_fresh_data_makes_a_drone_ready(tmp_path):
    async def mission():
        async with Field(tmp_path / "run", drones="1") as f:
            f.pixhawks["1"].peer.params["FS_OPTIONS"] = 0.0
            snap = await f.prepare()
            assert "FS_OPTIONS is 0.0, expected 13.0" in snap["setup"]["error"]
            await f.until(lambda s: s["ready"]["1"] == ["check failed: pixhawk_settings"])
            assert (await f.press("start"))["error"] == "No scout is ready"
            assert "no contact" in snap["ready"]["2"]
            f.pixhawks["1"].peer.params["FS_OPTIONS"] = 13.0
            assert (await f.press("upload"))["ok"]
            await f.until(lambda s: s["ready"]["1"] == [])

            f.drones["1"].gps_ok = False
            await f.until(lambda s: s["ready"]["1"] == ["check failed: gps"])
            f.drones["1"].gps_ok = True
            f.board.works = False
            await f.until(lambda s: s["ready"]["1"] == ["no answer over lora"])
            f.board.works = True
            f.pis["1"].version = "older"
            await f.pis["1"].tell_setup()
            await f.until(lambda s: s["ready"]["1"] == ["check failed: program_version"])
            f.pis["1"].version = program_version()
            await f.pis["1"].tell_setup()
            await f.until(lambda s: s["ready"]["1"] == [])
            f.drones["1"].booted = time.time()  # the Pixhawk restarted, so it is read back again
            f.pixhawks["1"].peer.params["FS_OPTIONS"] = 0.0
            await f.until(lambda s: "check failed: pixhawk_settings" in s["ready"]["1"])
            f.pixhawks["1"].stopping = True
            snap = await f.until(lambda s: "no recent checks" in s["ready"]["1"])
            assert snap["stage"] == "Uploaded"

    play(mission())


def test_without_any_hardware(tmp_path):
    async def mission():
        async with Field(tmp_path / "run", drones="", model=False) as f:
            snap = await f.see()
            assert snap["stage"] == "Setup" and snap["can_launch"] == snap["safe_to_approach"] == []
            assert "No picture model, so pictures are not checked" in [m["text"] for m in snap["messages"]]
            assert (await f.http.get("/api/report")).json() is None
            assert (await f.press("plan"))["error"] == "Load a KML first"
            assert "KML cannot be used" in (await f.press("load_kml", kml="<kml"))["error"]
            assert (await f.press("load_kml", kml=KML))["ok"]
            assert (await f.see())["setup"]["boundary"] is None
            assert (await f.press("plan"))["error"] == "No drone on the pad has a GPS position yet"
            for action in ("upload", "start", "return_all", "kits_loaded"):
                assert (await f.press(action))["ok"] is False
            assert (await f.press("late_launch", drone="1"))["ok"] is False

            for path, headers in (("control/1", {"Origin": "http://evil.example"}), ("control/9", {})):
                with pytest.raises(websockets.WebSocketException):
                    async with websockets.connect(f"{f.url}/ws/{path}", additional_headers=headers) as ws:
                        await ws.recv()
            async with websockets.connect(f"{f.url}/ws/control/1") as ws:
                for junk in (b"junk", "junk", "[]", '{"type": "start"}'):
                    await ws.send(junk)
                assert isinstance(await ws.recv(), bytes)  # still served
            assert not f.runtime.failed.done()

    play(mission())


def test_full_disk_stops_the_program_instead_of_flying_on_unsaved_state(tmp_path, monkeypatch):
    async def mission():
        runtime = Runtime(tmp_path / "run", mavlink={})
        await runtime.start()

        def full(*args):
            raise OSError("disk full")

        monkeypatch.setattr("gcs.mission_state.write_file", full)
        runtime.state.note(0, "something new")
        with pytest.raises(OSError, match="disk full"):
            await asyncio.wait_for(runtime.failed, 5)
        await runtime.close()

    play(mission())


@pytest.mark.parametrize("change,problem", [
    ({"settings": {"kit_stock": 11}}, "cannot be changed"),
    ({"settings": {"kits_per_load": 11}}, "must be between"),
    ({"settings": {"kits_per_load": 2.5}}, "whole number"),
    ({"settings": {"hover_limit_s": True}}, "must be between"),
    ({"settings": {"hover_limit_s": math.nan}}, "must be between"),
    ({"settings": {"strip_spacing_m": 20}}, "overlap less than 20%"),
    ({"drones": {"1": {"height_m": 27}}}, "at least 5 m apart"),
    ({"drones": {"4": {}}}, "Unknown drone"),
    ({"drones": {"1": {"role": "carrier"}}}, "cannot be changed"),
])
def test_wrong_settings_are_refused(change, problem):
    with pytest.raises(ValueError, match=problem):
        checked_settings(SETTINGS, DRONES, change)


def test_settings_change_only_what_was_asked():
    settings, drones = checked_settings(SETTINGS, DRONES, {"drones": {"1": {"height_m": 35}}})
    assert settings == SETTINGS and drones["1"] == {**DRONES["1"], "height_m": 35} and DRONES["1"]["height_m"] == 30


# The program itself


def test_the_real_program_runs_and_goes_on_after_it_was_killed(tmp_path):
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
    command = [sys.executable, "-m", "gcs.main", "--folder", str(tmp_path / "run"), "--port", str(port)]
    url = f"http://127.0.0.1:{port}/api"

    def start():
        program = subprocess.Popen(command, cwd=Path(__file__).parent.parent)
        for _ in range(200):
            with contextlib.suppress(httpx.TransportError):
                return program, httpx.get(f"{url}/state").json()
            assert program.poll() is None
            time.sleep(0.1)
        raise AssertionError("it never answered")

    program, snap = start()
    try:
        assert snap["stage"] == "Setup"
        assert httpx.post(f"{url}/action", json={"action": "load_kml", "kml": KML}).json() == {"ok": True}
        program.kill()
        program.wait()
        program, snap = start()
        assert httpx.post(f"{url}/action", json={"action": "plan"}).json()["error"].startswith("No drone on the pad")
    finally:
        program.kill()
        program.wait()
    missing = subprocess.run([*command, "--model", "nothing.pt"], capture_output=True, text=True,
                             cwd=Path(__file__).parent.parent)
    assert missing.returncode == 2 and "does not exist" in missing.stderr
