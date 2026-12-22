"""The GCS program: connects the links, the Pixhawks, the screen and the picture model to MissionControl.

    The desktop app starts this backend and restarts it after a crash.

MissionControl runs only in the event loop. Each Pixhawk has its own thread, because an upload waits for answers.
The bigger model has its own process.

The Pi connects to ws://<laptop>:8000/ws/control/<drone>. Binary messages are the packets of shared/messages.py.
Text messages are the setup, which is too large for LoRa:

    to the Pi      {"type": "setup", "data": planner.setup_data(plan)}, only while the drone is disarmed
    from the Pi    {"type": "setup", "checksum": of the setup it has on disk or null, "version": program_version(),
                    "session": its session number}. Sent after connecting and after every setup it stored
"""

from __future__ import annotations

import argparse
import asyncio
import json
import math
import multiprocessing
import os
import queue
import sys
import threading
import time
import xml.etree.ElementTree as ET
from concurrent.futures import Future
from datetime import datetime
from pathlib import Path
from typing import Any, Awaitable, Callable

import uvicorn
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from pymavlink.dialects.v20 import ardupilotmega as mav

from gcs import mavlink_link
from gcs.image_receiver import is_allowed_drone_client
from gcs.kml_loader import boundary_to_metres, check_boundary, load_kml
from gcs.mission_control import BEFORE_START, MissionControl
from gcs.mission_planner_bridge import MissionPlannerBridge
from gcs.mission_state import DRONES, LINK_WEAK_S, SCOUTS, X8
from gcs.planner import footprint, make_plan, new_mission, setup_data
from gcs.radio_schedule import RadioSchedule
from gcs.survivors import check_image, load_model
from shared.geo import distance, is_inside, to_metres
from shared.links import LINKS, Links, next_session
from shared.lora_link import LoraLink
from shared.messages import MAX_POSITION_M, MAX_STRIPS, ORDERS, Message, program_version
from shared.settings import DEFAULT_CONFIG_DIR, load_mission_bundle, load_settings

ROOT = Path(__file__).resolve().parent.parent
LAPTOP_SYSID = 255

TICK_S = 0.2
CALL_S = 0.33  # calls over Wi-Fi, about as often as over LoRa
CHECKS_S = 1.0
VIDEO_S = 0.5  # one "video arrived" in this time is enough for the ready check
SEND_S = 3.0  # a Wi-Fi socket that blocks longer is closed, the Pi connects again
TRIES = 3  # for the upload to each Pixhawk and each Pi
SETUP_ANSWER_S = 5.0
REBOOT_S = 5.0  # the Pixhawk counts from its start, so a later start means a reboot
PREARM_S = 35.0  # ArduPilot repeats the reasons every 30 s while it cannot arm
PAD_SPREAD_M = 10.0  # drones on one pad cannot be further apart
MODEL_RESTART_S = 10.0


class Heard:
    """Wraps a MAVLink connection and remembers the last message of each type from this Pixhawk, and when it came."""

    def __init__(self, conn: Any, sysid: int):
        self._conn, self._sysid = conn, sysid
        self.last: dict[str, tuple[float, Any]] = {}
        self.fresh: set[str] = set()  # arrived since the last report to MissionControl

    def __getattr__(self, name: str) -> Any:
        return getattr(self._conn, name)

    def recv_match(self, *args: Any, **kwargs: Any) -> Any:
        msg = self._conn.recv_match(*args, **kwargs)
        if msg is not None and (msg.get_srcSystem(), msg.get_srcComponent()) == (self._sysid, 1):
            self.last[msg.get_type()] = (time.time(), msg)
            self.fresh.add(msg.get_type())
        return msg

    def age(self, kind_of_message: str) -> float:
        return time.time() - self.last[kind_of_message][0] if kind_of_message in self.last else math.inf


class PixhawkWorker(threading.Thread):
    """Owns the connection to one Pixhawk. Nothing else reads from it, so an upload never loses an answer."""

    def __init__(self, drone: str, address: str, report: Callable[[str, dict[str, Any], dict[str, Any]], None]):
        super().__init__(name=f"pixhawk-{drone}", daemon=True)
        self.drone, self._report = drone, report
        self._jobs: queue.SimpleQueue[tuple[Future, dict[str, Any], bool]] = queue.SimpleQueue()
        self._stopping = threading.Event()
        self._link = mavlink_link.connect(
            address, target_system=int(drone), source_system=LAPTOP_SYSID, request_streams=False
        )
        self._link.conn = self._heard = Heard(self._link.conn, int(drone))
        self._booted_at: float | None = None

    def prepare(self, plan: dict[str, Any], upload: bool) -> Future:
        """Check the settings, upload the fence and mission if asked, and read both back. Only while disarmed."""
        future: Future = Future()
        self._jobs.put((future, plan, upload))
        return future

    def stop(self) -> None:
        self._stopping.set()

    def run(self) -> None:
        asked, reported = False, 0.0
        try:
            while not self._stopping.is_set():
                mavlink_link.read_status(self._link)
                here = self._heard.age("HEARTBEAT") < LINK_WEAK_S
                if here and not asked:  # over UDP the laptop only now knows where to send to
                    mavlink_link.request_telemetry(self._link)
                    self._link.conn.mav.command_long_send(
                        int(self.drone), 1, mav.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                        mav.MAVLINK_MSG_ID_SYSTEM_TIME, 1e6, 0, 0, 0, 0, 0,
                    )
                asked = here
                if self._heard.fresh and time.time() - reported >= TICK_S:
                    reported = time.time()
                    self._tell()
                try:
                    future, plan, upload = self._jobs.get(timeout=0.02)
                except queue.Empty:
                    continue
                if not future.set_running_or_notify_cancel():
                    continue
                try:
                    future.set_result(self._prepare(plan, upload))
                except Exception as problem:  # the thread has to go on reading
                    future.set_exception(problem)
        finally:
            self._link.close()

    def _restarted(self, booted_at: float) -> bool:
        """A later start than in the message before. Compared with the first message, slow clock drift would add up to a restart."""
        before, self._booted_at = self._booted_at, booted_at
        return before is not None and booted_at - before > REBOOT_S

    def _tell(self) -> None:
        """Report only what the Pixhawk sent since the last time, never an old value again."""
        fresh, st = set(self._heard.fresh), self._link.status
        self._heard.fresh.clear()
        fields: dict[str, Any] = {}
        if "HEARTBEAT" in fresh:
            fields.update(armed=st["armed"], mode=st["mode"])
        if "GLOBAL_POSITION_INT" in fresh and (st["gps_fix"] or 0) >= 3:
            fields.update(lat=st["lat"], lon=st["lon"], height=st["alt_rel_m"])
        if fresh & {"SYS_STATUS", "BATTERY_STATUS"}:
            fields["battery"] = st["battery_pct"]

        clock = self._heard.last.get("SYSTEM_TIME")
        rebooted = clock is not None and self._restarted(clock[0] - clock[1].time_boot_ms / 1000)
        if rebooted:
            st.update(home_set=False, home_lat=None, home_lon=None)
        facts = {
            "rebooted": rebooted,
            "heartbeat_at": self._heard.last["HEARTBEAT"][0] if "HEARTBEAT" in self._heard.last else 0.0,
            "armed": st["armed"],
            "gps": (st["gps_fix"] or 0) >= 3 if self._heard.age("GPS_RAW_INT") < LINK_WEAK_S else None,
            "position": [st["lat"], st["lon"]] if self._heard.age("GLOBAL_POSITION_INT") < LINK_WEAK_S else None,
            "home": [st["home_lat"], st["home_lon"]] if st["home_set"] else None,
            "prearm": st["prearm_ok"] if self._heard.age("SYS_STATUS") < LINK_WEAK_S else None,
            "prearm_why": sorted({m["text"] for m in st["statustexts"] if m["text"].lower().startswith("prearm")
                                  and time.monotonic() - m["ts"] < PREARM_S}),
            # Seconds the laptop clock is behind GPS time, without the delay of the message
            "clock": clock[1].time_unix_usec / 1e6 - clock[0] if clock and clock[1].time_unix_usec else None,
        }
        self._report(self.drone, fields, facts)

    def _prepare(self, plan: dict[str, Any], upload: bool) -> dict[str, Any]:
        link, result, errors = self._link, None, []
        mission = plan["missions"][self.drone]
        link.origin = plan["origin"]
        for _ in range(TRIES):
            try:
                mavlink_link.wait_heartbeat(link, timeout=LINK_WEAK_S, min_ts=time.monotonic())
                if link.status["armed"] is not False:
                    raise RuntimeError("it is armed")
                if upload:
                    mavlink_link.clear_old_plans(link)
                    mavlink_link.upload_fence(link, plan["fence"])
                    mavlink_link.upload_mission(link, mission)
                    if plan["drones"][self.drone]["role"] == "carrier":
                        mavlink_link.write_carrier_speed(link, plan["drones"][self.drone]["speed_mps"])
                result = mavlink_link.verify(link, plan["fence"], mission)
                errors = list(result.errors)
                if result.fence_ok and result.mission_ok:
                    break
            except (TimeoutError, RuntimeError, OSError) as problem:
                result, errors = None, [str(problem)]
        settings_ok = False
        if result:
            settings = mavlink_link.check_settings(
                link, plan["drones"][self.drone], plan["settings"], pi_sysid=plan["drones"][self.drone]["pi_mavlink_id"]
            )
            settings_ok = settings.ok
            errors += [f"{name} is {v['actual']}, expected {v['expected']}" for name, v in settings.mismatches.items()]
            errors += [f"{name} not found" for name in settings.missing]
        return {
            "checksum": plan["checksum"], "fence": bool(result and result.fence_ok),
            "mission": bool(result and result.mission_ok), "settings": settings_ok, "errors": errors,
        }


def check_pictures(file: str, min_confidence: float, jobs: Any, answers: Any, load: Callable[[str], Any] = load_model) -> None:
    """The process of the bigger model. A picture that cannot be read gets no answer, never "nobody"."""
    model = load(file)
    answers.put(("ready", None, None, None))
    while (job := jobs.get()) is not None:
        report, path, image_time, target = job
        try:
            answers.put(("answer", report, check_image(path, model, min_confidence, target=target)["person"], image_time))
        except Exception as problem:  # one bad picture must not stop the others
            answers.put(("failed", report, repr(problem), image_time))


class PictureModel:
    """Keeps the model process running."""

    def __init__(self, file: Path, min_confidence: float, load: Callable[[str], Any] = load_model):
        self._args = (str(file), min_confidence)
        self._load = load
        self._context = multiprocessing.get_context("spawn")
        self._process: Any = None
        self._started = 0.0
        self.waiting: dict[tuple[str, float], tuple[str, tuple[float, float] | None]] = {}

    def check(self, report: str, path: Path, image_time: float, target: tuple[float, float] | None = None) -> None:
        key = (report, image_time)
        if key in self.waiting:
            return
        self.waiting[key] = (str(path), target)
        if self._process is not None:
            self._jobs.put((report, str(path), image_time, target))

    def answers(self) -> list[tuple[str, Any, Any, Any]]:
        """New answers. Starts the process again if it died, with the pictures it had not answered."""
        out = []
        if self._process is not None:
            while True:
                try:
                    answer = self._answers.get_nowait()
                except queue.Empty:
                    break
                self.waiting.pop((answer[1], answer[3]), None)
                out.append(answer)
            if not self._process.is_alive():
                out.append(("stopped", None, self._process.exitcode, None))
                if self.waiting:  # it may be the picture it was working on
                    (report, image_time), _ = next(iter(self.waiting.items()))
                    self.waiting.pop((report, image_time))
                    out.append(("failed", report, f"model worker exited ({self._process.exitcode})", image_time))
                self._process = None
        elif time.monotonic() - self._started >= MODEL_RESTART_S or not self._started:
            self._started = time.monotonic()
            self._jobs, self._answers = self._context.Queue(), self._context.Queue()
            for (report, image_time), (path, target) in self.waiting.items():
                self._jobs.put((report, path, image_time, target))
            self._process = self._context.Process(
                target=check_pictures, args=(*self._args, self._jobs, self._answers, self._load), daemon=True
            )
            self._process.start()
        return out

    def close(self) -> None:
        if self._process is not None:
            self._jobs.cancel_join_thread()
            self._process.terminate()
            self._process.join(timeout=5)
            self._process = None


class Runtime:
    """Everything the screen can see and ask for. See gcs/screen/server.py."""

    def __init__(
        self, folder: Path, *, host: str = "127.0.0.1", lora: Any = None, model: PictureModel | None = None,
        config: Path = DEFAULT_CONFIG_DIR, mavlink: dict[str, str] | None = None,
    ):
        self.folder = Path(folder)
        self.settings, self.drones = load_mission_bundle(config)
        self.map = load_settings(config / "map.yaml")
        self.control = MissionControl(self.folder)
        session = next_session(self.folder.parent / "session.json")
        if not self.control.restored:
            # A drone may still show a list number of an earlier run, so every run starts somewhere else
            first = session % 128 * 256
            for d in DRONES:
                self.state.set_drone(d, plan_count=first)
            self.state.update({"x8": {"list_number": first}})
        self.links = {d: Links(d, session, on_gcs=True) for d in DRONES}
        self._mavlink = mavlink or {d: f"udpin:{host}:{cfg['mavlink_port']}" for d, cfg in self.drones.items()}
        self.workers: dict[str, PixhawkWorker] = {}
        self.facts: dict[str, dict[str, Any]] = {}  # newest from each Pixhawk
        self.pis: dict[str, dict[str, Any]] = {}  # what each Pi says it has stored
        self.pixhawks: dict[str, dict[str, Any]] = {}  # result of the last read-back
        self._recheck: set[str] = set()
        self.lora, self.model = lora, model
        self.bridge: MissionPlannerBridge | None = None
        self._sockets: dict[str, WebSocket] = {}
        self._texts: dict[str, list[str]] = {d: [] for d in DRONES}
        self._wake = {d: asyncio.Event() for d in DRONES}
        self._pi_spoke = {d: asyncio.Event() for d in DRONES}
        self._video_at: dict[str, float] = {}
        self._boundary_gps: list[list[float]] | None = None
        self._origin: list[float] | None = None
        self._busy = False
        self._error = ""
        self._tasks: list[asyncio.Task] = []
        self._queued_checks: set[tuple[str, float]] = set()
        self.failed: asyncio.Future = asyncio.get_running_loop().create_future()

    @property
    def state(self) -> Any:
        return self.control.state

    @property
    def plan(self) -> dict[str, Any] | None:
        return self.state["plan"]

    @property
    def before_start(self) -> bool:
        return self.control.stage in BEFORE_START

    def now(self) -> float:
        """UTC as the drones know it from GPS. The difference is fixed at Start."""
        return time.time() + self.state["clock_offset"]

    # Lifetime

    async def start(self) -> None:
        self.recover()
        loop = asyncio.get_running_loop()

        def report(d: str, fields: dict[str, Any], facts: dict[str, Any]) -> None:
            try:
                loop.call_soon_threadsafe(self._guard, self._pixhawk_said, d, fields, facts)
            except RuntimeError:
                pass  # the loop is already closed

        for d, address in self._mavlink.items():
            self.workers[d] = PixhawkWorker(d, address, report)
        for worker in self.workers.values():
            worker.start()
        self._run_task(self._tick())
        if self.lora is not None:
            schedule = RadioSchedule(self.links, self.lora, self._lora_packet, time.monotonic)
            self._run_task(schedule.poll_drones())
        if self.model is None:
            self.state.note(self.now(), "No picture model, so pictures are not checked")

    def recover(self) -> None:
        """After a restart: read the boundary back, and ask every drone for its full state before any order."""
        kml = self.folder / "boundary.kml"
        if kml.exists():
            self._boundary_gps = load_kml(kml)
        if self.plan:
            self._origin = self.plan["origin"]
            self.settings, self.drones = self.plan["settings"], self.plan["drones"]
            self._new_bridge()
        if not self.control.restored:
            return
        self._recheck = {d for d in DRONES if self.state.drone(d)["verified"]}
        self.control.recover(self.now())
        self._send(self.control.tick(self.now()))
        if self.model:
            self._queue_picture_checks()

    async def close(self) -> None:
        for task in self._tasks:
            task.cancel()
        await asyncio.gather(*self._tasks, return_exceptions=True)
        for ws in list(self._sockets.values()):
            try:
                await ws.close(code=1001)
            except RuntimeError:
                pass  # it was closing anyway
        for worker in self.workers.values():
            worker.stop()
        for worker in self.workers.values():
            await asyncio.to_thread(worker.join, 5)
        if self.lora is not None:
            await asyncio.to_thread(self.lora.close)
        if self.model is not None:
            self.model.close()
        if self.bridge:
            self.bridge.close()
        self.control.log.close()

    def _run_task(self, work: Awaitable) -> None:
        async def run() -> None:
            try:
                await work
            except Exception as problem:
                self._fail(problem)

        self._tasks.append(asyncio.create_task(run()))

    def _fail(self, problem: Exception) -> None:
        """Stop the program. run.py starts it again, and it goes on from the state on disk."""
        if not self.failed.done():
            self.failed.set_exception(problem)

    def _guard(self, call: Callable[..., Any], *args: Any, **kwargs: Any) -> Any:
        """For calls from outside _run_task(). A wrong value is the caller's problem, anything else stops the program."""
        try:
            return call(*args, **kwargs)
        except ValueError:
            raise
        except Exception as problem:
            self._fail(problem)
            raise

    async def _tick(self) -> None:
        checked = 0.0
        while True:
            now = self.now()
            self._send(self.control.tick(now))
            if self.model:
                self._take_answers()
            if time.monotonic() - checked >= CHECKS_S:
                checked = time.monotonic()
                self._set_clock()
                for d in DRONES:
                    if self._hears_pixhawk(d):
                        self._handle("checks", drone=d, items=self._checks(d))
                self._verify_again()
            await asyncio.sleep(TICK_S)

    # MissionControl

    def _handle(self, event: str, **fields: Any) -> None:
        self._send(self.control.handle({"type": event, **fields}, self.now()))
        if event == "person" and self.model:
            self._queue_picture_checks()

    def _send(self, commands: list[dict[str, Any]]) -> None:
        for c in commands:
            d = c["drone"]
            self.links[d].cancel(
                n for n, message in self.links[d].waiting().items() if message["id"] in c["cancels"]
            )
            if c["id"] is not None:
                content = {k: v for k, v in c.items() if k not in ("type", "cancels", "urgent")}
                what = {"type": "order", "order": c["type"]} if c["type"] in ORDERS else {"type": c["type"]}
                self.links[d].queue_until_confirmed({**content, **what}, urgent=c["urgent"])
            self._wake[d].set()

    # Both links to the Pis

    def _lora_packet(self, data: bytes) -> str | None:
        """Returns the drone if this was its status, which ends its turn."""
        for d in DRONES:
            try:
                message = self._packet(d, data, "lora")
            except ValueError:
                continue  # damaged, or of another drone
            if message and message["type"] == "status":
                if self.bridge:
                    self.bridge.forward({**self.state.drone(d), "drone": d}, wifi_alive=self._hears_pixhawk(d))
                return d
            return None
        return None

    def _packet(self, d: str, data: bytes, link: str) -> Message | None:
        """Handle one packet. Returns its message, or None if nothing in it was new."""
        last = None
        for what, m in self.links[d].receive(data, link, time.monotonic()):
            last = m
            if what == "confirmed":
                self._handle("confirmed", drone=d, id=m["id"])
            elif what == "refused":
                self._handle("refused", drone=d, id=m["id"], reason=m["reason"])
            elif what == "restarted":
                self._handle("restarted", drone=d)
            elif what == "contact":
                if m[f"heard_{link}"]:
                    self._handle("contact", drone=d, link=link)
            elif m["type"] == "status":
                self._handle("status", link=link, two_way=m[f"heard_{link}"], **_content(m))
            else:
                fields = _content(m)
                if m["type"] == "extra_person":
                    fields["number"] = fields.pop("count")
                self._handle(m["type"], **fields)
                self.links[d].confirm(m)  # only now, because now it is on disk
        return last

    def attach(self, app: FastAPI) -> None:
        @app.websocket("/ws/control/{drone}")
        async def control_socket(ws: WebSocket, drone: str) -> None:
            # A browser always sends an origin and a Pi never does, so no web page can act as a drone
            host = ws.client.host if ws.client else None
            if "origin" in ws.headers or not is_allowed_drone_client(self.drones, drone, host):
                await ws.close(code=1008)
                return
            await ws.accept()
            await self._serve_pi(ws, drone)

    async def _serve_pi(self, ws: WebSocket, d: str) -> None:
        old, self._sockets[d] = self._sockets.get(d), ws
        if old is not None:
            await _close(old)
        sender = asyncio.create_task(self._send_wifi(ws, d))
        try:
            while (msg := await ws.receive())["type"] != "websocket.disconnect":
                try:
                    if msg.get("bytes") is not None:
                        self._guard(self._packet, d, msg["bytes"], "wifi")
                    else:
                        self._guard(self._pi_said, d, msg["text"])
                except ValueError as problem:
                    self.control.log.write(self.now(), "error", f"Drone {d} over Wi-Fi: {problem}")
        finally:
            sender.cancel()
            if self._sockets.get(d) is ws:
                del self._sockets[d]

    async def _send_wifi(self, ws: WebSocket, d: str) -> None:
        called = -CALL_S
        try:
            while True:
                self._wake[d].clear()
                now = time.monotonic()
                packets = self.links[d].due("wifi", now)
                if now - called >= CALL_S:
                    called = now
                    packets.append(self.links[d].beat({"type": "call"}, "wifi", now))
                async with asyncio.timeout(SEND_S):
                    for data in packets:
                        await ws.send_bytes(data)
                    while self._texts[d]:
                        await ws.send_text(self._texts[d].pop(0))
                try:
                    await asyncio.wait_for(self._wake[d].wait(), CALL_S / 2)
                except TimeoutError:
                    pass
        except (TimeoutError, RuntimeError, OSError):
            await _close(ws)  # the receiving side ends too, and the Pi connects again

    def _pi_said(self, d: str, text: str) -> None:
        said = json.loads(text)
        if not isinstance(said, dict) or said.get("type") != "setup" or not isinstance(said.get("session"), int):
            raise ValueError("Unknown text message")
        self.pis[d] = {"checksum": said.get("checksum"), "version": said.get("version")}
        if self.state.drone(d)["armed"] is False:
            self.links[d].expect(said["session"])
        self._pi_spoke[d].set()
        self._tell_verified(d)

    # Pixhawks

    def _pixhawk_said(self, d: str, fields: dict[str, Any], facts: dict[str, Any]) -> None:
        self.facts[d] = facts
        if facts["rebooted"] and self.pixhawks.pop(d, None):
            self.state.set_drone(d, verified=None)
            self._recheck.add(d)
        if any(value is not None for value in fields.values()):
            self._handle("telemetry", drone=d, **fields)

    def _hears_pixhawk(self, d: str) -> bool:
        return d in self.facts and time.time() - self.facts[d]["heartbeat_at"] < LINK_WEAK_S

    def _checks(self, d: str) -> dict[str, bool]:
        """Only what is known right now. MissionControl counts everything that is missing as failed."""
        facts, pi, px = self.facts[d], self.pis.get(d), self.pixhawks.get(d)
        r = self.state.drone(d)
        items: dict[str, bool | None] = {
            "gps": facts["gps"], "prearm": facts["prearm"],
            "pixhawk_settings": bool(px and px["settings"]),
        }
        if facts["home"] and self.plan:
            home = to_metres(*facts["home"], self.plan["origin"])
            items["home"] = distance(home, [0, 0]) <= self.plan["settings"]["home_near_pad_m"] and is_inside([home], self.plan["fence"])
        if r["status_at"] is not None and self.now() - r["status_at"] < LINK_WEAK_S:
            health = r["health"]
            items.update(pi_heartbeat=health.get("pixhawk_hears_pi"), camera=health.get("camera"),
                         detector=health.get("vision"))
        if pi:
            items["program_version"] = pi["version"] == program_version()
        return {name: value for name, value in items.items() if value is not None}

    def _set_clock(self) -> None:
        """Before Start the mission clock follows GPS time. Later a jump would move every time limit."""
        clocks = [f["clock"] for d, f in self.facts.items() if self._hears_pixhawk(d) and f["clock"] is not None]
        if self.before_start and clocks:
            offset = sorted(clocks)[len(clocks) // 2]
            delta = offset - self.state["clock_offset"]
            if abs(delta) > 0.2:
                time_keys = ("armed_at", "battery_at", "checks_at", "video_at", "heard_at", "contact_at", "status_at")
                drones = {}
                for d, r in self.state["drones"].items():
                    shifted = {k: r[k] + delta for k in time_keys if r.get(k) is not None}
                    if r.get("links"):
                        shifted["links"] = {name: ts + delta for name, ts in r["links"].items()}
                    if shifted:
                        drones[d] = shifted
                messages = [{**m, "time": m["time"] + delta} for m in self.state["messages"]]
                self.state.update({"clock_offset": offset, "drones": drones, "messages": messages})

    def _tell_verified(self, d: str) -> None:
        px, pi = self.pixhawks.get(d), self.pis.get(d)
        if px:
            self._handle("verified", drone=d, checksum=px["checksum"], fence=px["fence"], mission=px["mission"],
                         setup=bool(pi and pi["checksum"] == px["checksum"]))

    def _verify_again(self) -> None:
        """Read back once more after the GCS or a Pixhawk restarted. Nothing is uploaded here."""
        ready = [d for d in self._recheck if self._on_ground(d) and self._hears_pixhawk(d)]
        if self.plan and ready and not self._busy:
            self._recheck -= set(ready)
            self._busy = True
            self._run_task(self._prepare(ready, upload=False))

    def _on_ground(self, d: str) -> bool:
        return self.facts.get(d, {}).get("armed") is False and not self.state.flying(d, self.now())

    async def _prepare(self, drones: list[str], upload: bool) -> None:
        try:
            plan, errors = self.plan, []
            for d, problems in zip(drones, await asyncio.gather(*(self._prepare_one(d, plan, upload) for d in drones))):
                errors += [f"{plan['drones'][d]['name']}: {problem}" for problem in problems]
                self._tell_verified(d)
            self._error = "\n".join(errors)
        finally:
            self._busy = False

    async def _prepare_one(self, d: str, plan: dict[str, Any], upload: bool) -> list[str]:
        pixhawk = asyncio.wrap_future(self.workers[d].prepare(plan, upload))
        pi_problem = await self._setup_pi(d, plan) if upload else None
        result = await pixhawk
        self.pixhawks[d] = result
        return result["errors"] + ([pi_problem] if pi_problem else [])

    async def _setup_pi(self, d: str, plan: dict[str, Any]) -> str | None:
        """Send the setup over Wi-Fi until the Pi answers with the same checksum. Returns the problem, if any."""
        text = json.dumps({"type": "setup", "data": setup_data(plan)})
        for _ in range(TRIES):
            if d not in self._sockets:
                return "its Pi is not connected over Wi-Fi"
            self._pi_spoke[d].clear()
            self._texts[d] = [text]
            self._wake[d].set()
            try:
                await asyncio.wait_for(self._pi_spoke[d].wait(), SETUP_ANSWER_S)
            except TimeoutError:
                continue
            if self.pis[d]["checksum"] == plan["checksum"]:
                return None
        return "its Pi did not confirm the setup data"

    # Screen

    def snapshot(self) -> dict[str, Any]:
        now, pad = self.now(), self.control.pad
        boundary = None
        if self.plan:
            boundary = self.plan["boundary"]
        elif self._boundary_gps:
            try:
                boundary = boundary_to_metres(self._boundary_gps, self._find_origin())
            except ValueError:
                pass  # shown as soon as a drone has GPS
        return {
            **self.state.data,
            "now": now,
            "ready": {d: self._not_ready(d, now) for d in DRONES},
            "setup": {
                "origin": self._origin, "boundary": boundary, "boundary_gps": self._boundary_gps, "settings": self.settings, "drones": self.drones,
                "busy": self._busy, "error": self._error,
            },
            "up": {d: self._up(d, now) for d in DRONES},
            "safe_to_load": pad.loading_open(now),
            "kits_at_base": self.control.dispatcher.kits_at_base() if self.state["plan"] else None,
            "x8_route": self.control.dispatcher.shown_route,
            "safe_to_approach": [d for d in DRONES if pad.safe_to_approach(d, now)],
            "can_launch": [d for d in DRONES if not self._busy and not self.control.launch_problems(d, now)],
            "blocked": self._blocked(now),
        }

    def _blocked(self, now: float) -> dict[str, Any]:
        """What stops each mission button, for the screen. An empty list means it can be pressed."""
        c, busy = self.control, ["wait until the upload has finished"] if self._busy else []
        if not self.plan:
            return {}
        return {
            "pause": {d: c.pause_problems(d, now) for d in DRONES},
            "land": {d: c.pause_problems(d, now, land=True) for d in DRONES},
            "resume": {d: busy or c.resume_problems(d, now) for d in DRONES},
            "restart": {d: busy or c.restart_problems(d, now) for d in DRONES},
            "continue": busy or c.continue_problems(now),
            "new_mission": busy or c.new_mission_problems(now),
        }

    def _up(self, d: str, now: float) -> dict[str, bool]:
        """Which links and video of this drone work right now."""
        r = self.state.drone(d)
        times = {**{link: r["links"].get(link) for link in LINKS}, "video": r["video_at"]}
        return {name: at is not None and now - at < LINK_WEAK_S for name, at in times.items()}

    def _not_ready(self, d: str, now: float) -> list[str]:
        """What stops this drone, with the Pixhawk's own words if it cannot arm."""
        problems = self.control.ready_check(d, now)
        return problems + (self.facts[d]["prearm_why"] if "check failed: prearm" in problems else [])

    def report(self) -> dict[str, Any] | None:
        return None if self.state["started_at"] is None else self.control.report()

    async def action(self, name: str, data: dict[str, Any]) -> None:
        """A button on the screen. ValueError with the reason if it is not possible."""
        actions = {
            "load_kml": self._load_kml, "plan": self._make_plan, "upload": self._upload, "start": self._start,
            "late_launch": self._late_launch, "pause": self._pause, "resume": self._resume, "continue": self._continue,
            "restart": self._restart, "new_mission": self._new_mission, "kits_loaded": self._kits_loaded,
            "return_all": self._return_all, "land_all": self._land_all,
        }
        if name not in actions:
            raise ValueError(f"Unknown action {name!r}")
        result = self._guard(actions[name], data)
        if asyncio.iscoroutine(result):
            await result

    def _need_setup_stage(self) -> None:
        if not self.before_start:
            raise ValueError("The mission has started, so the plan is locked")
        if self._busy:
            raise ValueError("Wait until the upload has finished")

    def _load_kml(self, data: dict[str, Any]) -> None:
        self._need_setup_stage()
        new = self.folder / "boundary_new.kml"
        new.write_text(data["kml"], encoding="utf-8")
        try:
            boundary = load_kml(new)
        except (ET.ParseError, ValueError) as problem:
            new.unlink()
            raise ValueError(f"This KML cannot be used: {problem}") from problem
        os.replace(new, self.folder / "boundary.kml")
        self._boundary_gps, self._origin, self._error = boundary, None, ""
        self._handle("new_kml")

    def _find_origin(self) -> list[float]:
        """The pad: the middle of the drones that have GPS now and stand on the ground. Kept until the next plan."""
        if self._origin is None:
            found = [f["position"] for d, f in self.facts.items()
                     if self._hears_pixhawk(d) and f["gps"] and f["position"] and f["armed"] is False]
            if not found:
                raise ValueError("No drone on the pad has a GPS position yet")
            if any(distance(to_metres(*p, found[0]), [0, 0]) > PAD_SPREAD_M for p in found):
                raise ValueError("The drones are not on the same pad, or their GPS is not good yet")
            self._origin = [sum(p[i] for p in found) / len(found) for i in (0, 1)]
        return self._origin

    async def _make_plan(self, data: dict[str, Any]) -> None:
        self._need_setup_stage()
        if self._boundary_gps is None:
            raise ValueError("Load a KML first")
        settings, drones = checked_settings(self.settings, self.drones, data)
        self._origin = None  # from the GPS of this moment
        origin = self._find_origin()
        boundary = boundary_to_metres(self._boundary_gps, origin)
        check = check_boundary(boundary, settings["fence_margin_m"])
        if not check:
            raise ValueError(check.reason)
        self._busy = True
        try:
            plan = json.loads(json.dumps(new_mission(await asyncio.to_thread(make_plan, boundary, origin, settings, drones))))
        finally:
            self._busy = False
        if len(plan["strips"]) > MAX_STRIPS:
            raise ValueError(f"{len(plan['strips'])} strips are too many, at most {MAX_STRIPS} fit in one message")
        if max(abs(v) for point in plan["boundary"] for v in point) > MAX_POSITION_M:
            raise ValueError("The area is too far from the pad for our messages")
        self.settings, self.drones, self._error = settings, drones, ""
        self.pixhawks.clear()
        self._handle("plan", plan=plan)
        self._new_bridge()

    def _new_bridge(self) -> None:
        if self.bridge:
            self.bridge.close()
        self.bridge = MissionPlannerBridge(origin=self.plan["origin"])

    def _upload(self, data: dict[str, Any]) -> None:
        """Before Start to every drone that is there. During the mission only to one that was not launched."""
        if self._busy:
            raise ValueError("The upload is already running")
        if not self.plan or self.control.stage not in BEFORE_START + ("Running",):
            raise ValueError("There is no plan to upload")
        drones = [d for d in DRONES if self._hears_pixhawk(d) and self._on_ground(d)]
        if not self.before_start:
            drones = [d for d in drones if self.state.drone(d)["launch"]["state"] == "NotLaunched"]
        if not drones:
            raise ValueError("No disarmed drone is connected")
        self._busy, self._error = True, ""
        self._run_task(self._prepare(drones, upload=True))

    def _start(self, data: dict[str, Any]) -> None:
        self._need_setup_stage()
        self._handle("start")
        if self.before_start:
            raise ValueError("No scout is ready")

    def _late_launch(self, data: dict[str, Any]) -> None:
        d = str(data.get("drone"))
        if d not in DRONES:
            raise ValueError("Unknown drone")
        if self._busy:
            raise ValueError("Wait until the upload has finished")
        problems = self.control.launch_problems(d, self.now())
        if problems:
            raise ValueError(", ".join(problems))
        self._handle("launch", drone=d)
        if d in SCOUTS and self.state.drone(d)["launch"]["state"] != "Waiting":
            raise ValueError(self.state["messages"][-1]["text"])

    def _if_possible(self, *problems: list[str]) -> None:
        """One of several drones is enough."""
        if all(problems):
            raise ValueError("; ".join(dict.fromkeys(", ".join(p) for p in problems)))

    def _some_drones(self, data: dict[str, Any]) -> tuple[str, ...]:
        """The drone in `data`, or all if there is none."""
        if data.get("drone") is None:
            return DRONES
        if str(data["drone"]) not in DRONES:
            raise ValueError("Unknown drone")
        return (str(data["drone"]),)

    def _pause(self, data: dict[str, Any]) -> None:
        drones, land = self._some_drones(data), bool(data.get("land"))
        self._if_possible(*(self.control.pause_problems(d, self.now(), land) for d in drones))
        self._handle("pause", drone=drones[0] if len(drones) == 1 else None, land=land)

    def _resume(self, data: dict[str, Any]) -> None:
        drones, blocked = self._some_drones(data), self._blocked(self.now()).get("resume", {})
        self._if_possible(*(blocked.get(d, ["there is no plan"]) for d in drones))
        self._handle("resume", drone=drones[0] if len(drones) == 1 else None)

    def _continue(self, data: dict[str, Any]) -> None:
        self._if_possible(self._blocked(self.now()).get("continue", ["there is no plan"]))
        self._handle("continue")

    def _restart(self, data: dict[str, Any]) -> None:
        d = str(data.get("drone"))
        if d not in DRONES:
            raise ValueError("Unknown drone")
        self._if_possible(self._blocked(self.now()).get("restart", {}).get(d, ["there is no plan"]))
        self._handle("restart", drone=d)

    def _new_mission(self, data: dict[str, Any]) -> None:
        """The same plan from the start. A new mission ID makes every drone forget the last one with this upload."""
        self._if_possible(self._blocked(self.now()).get("new_mission", ["there is no plan"]))
        self.pixhawks.clear()
        self._queued_checks.clear()
        self._handle("new_mission", plan=new_mission(self.plan))
        self._upload({})

    def _kits_loaded(self, data: dict[str, Any]) -> None:
        if not self.control.pad.loading_open(self.now()):
            raise ValueError("Loading was not allowed yet")
        added = data.get("added")
        self.control.dispatcher.check_reload(added)
        self._handle("loaded", added=added)

    def _return_all(self, data: dict[str, Any]) -> None:
        if self.before_start or self.control.stage in ("Emergency", "Done"):
            raise ValueError(f"Not possible in stage {self.control.stage}")
        self._handle("return_all")

    def _land_all(self, data: dict[str, Any]) -> None:
        if self.control.stage == "Done":
            raise ValueError("The mission has ended")
        self._handle("land_all")

    # Pictures, called by gcs/image_receiver.py

    async def video(self, drone: str) -> None:
        if time.monotonic() - self._video_at.get(drone, -VIDEO_S) >= VIDEO_S:
            self._video_at[drone] = time.monotonic()
            self._guard(self._handle, "video", drone=drone)

    async def picture(self, drone: str, kind: str, id: str, path: str, image_time: float) -> None:
        """`path` is relative to the folder of this run."""
        if kind != "detection":
            if drone != X8 or id not in self.state["survivors"]:
                raise ValueError(f"No survivor {id}")
            self._guard(self._handle, "proof", survivor=id, path=path)
            return
        if not id.startswith(f"{drone}-"):
            raise ValueError(f"Report {id} is not from drone {drone}")
        self._guard(self._handle, "picture", report=id, path=path, time=image_time)
        if self.model:
            self._queue_picture_checks()

    def _queue_picture_checks(self) -> None:
        for report, path, image_time, target in self.control.survivors.pending_checks():
            key = (report, image_time)
            if key not in self._queued_checks:
                self._queued_checks.add(key)
                self.model.check(report, self.folder / path, image_time, target=target)

    def _take_answers(self) -> None:
        for what, report, answer, image_time in self.model.answers():
            if what == "answer":
                self._queued_checks.discard((report, image_time))
                self._handle("picture_result", report=report, person=answer, time=image_time)
            elif what == "failed":
                self._queued_checks.discard((report, image_time))
                self.state.note(self.now(), f"Picture of {report} could not be checked: {answer}")
                self._handle("picture_failed", report=report, reason=answer, time=image_time)
            else:
                text = {"ready": "Picture model ready", "stopped": f"Picture model stopped ({answer}), starting again"}[what]
                self.state.note(self.now(), text)


def checked_settings(
    settings: dict[str, Any], drones: dict[str, dict[str, Any]], data: dict[str, Any]
) -> tuple[dict[str, Any], dict[str, dict[str, Any]]]:
    """The settings with the operator's changes. ValueError for anything unknown or unsafe."""
    def changed(old: dict[str, Any], new: Any, limits: dict[str, list[float]], where: str) -> dict[str, Any]:
        for name, value in new.items():
            if name not in limits:
                raise ValueError(f"{where}{name} cannot be changed")
            low, high = limits[name]
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not low <= value <= high:
                raise ValueError(f"{where}{name} must be between {low} and {high}")
        return {**old, **new}

    drone_limits = settings["drone_limits"]
    settings = changed(settings, data.get("settings") or {}, settings["limits"], "")
    if type(settings["kits_per_load"]) is not int or not 1 <= settings["kits_per_load"] <= settings["kit_stock"]:
        raise ValueError("Starting kits must be a whole number within the mission stock")
    changes = data.get("drones") or {}
    if set(changes) - set(DRONES):
        raise ValueError("Unknown drone")
    drones = {d: changed(drones[d], changes.get(d) or {}, drone_limits, f"{drones[d]['name']}: ") for d in DRONES}

    heights, gap = sorted(cfg["height_m"] for cfg in drones.values()), settings["height_gap_m"]
    if any(b - a < gap for a, b in zip(heights, heights[1:])):
        raise ValueError(f"The drones must fly at least {gap} m apart in height")
    overlap = settings["strip_overlap_min_pct"]
    widest = min(footprint(drones[d])[0] for d in SCOUTS) * (1 - overlap / 100)
    if settings["strip_spacing_m"] > widest:
        raise ValueError(f"Strips overlap less than {overlap}%, use at most {widest:.1f} m")
    return settings, drones


def _content(m: Message) -> dict[str, Any]:
    """A received message without the parts only the links need."""
    hidden = ("type", "session", "number", "confirmed", "confirmed_session", "heard_lora", "heard_wifi")
    return {name: value for name, value in m.items() if name not in hidden}


async def _close(ws: WebSocket) -> None:
    try:
        await ws.close(code=1001)
    except (RuntimeError, WebSocketDisconnect):
        pass  # already closed, or its network is gone


async def serve(args: argparse.Namespace) -> None:
    from gcs.screen.server import create_app

    host = "0.0.0.0" if args.lan else "127.0.0.1"
    lora = LoraLink(args.lora) if args.lora else None
    settings, _ = load_mission_bundle(args.config)
    model = PictureModel(args.model, settings["model_min_confidence"]) if args.model else None
    runtime = Runtime(args.folder, host=host, lora=lora, model=model, config=args.config)
    config = uvicorn.Config(
        create_app(runtime), host=host, port=args.port, log_level="warning", timeout_graceful_shutdown=2,
    )
    sockets = [config.bind_socket()]  # exits here if another program uses the port
    server = uvicorn.Server(config)
    try:
        await runtime.start()
        print(f"Screen: http://localhost:{args.port}   Files: {args.folder}", flush=True)
        serving = asyncio.create_task(server.serve(sockets=sockets))
        await asyncio.wait({serving, runtime.failed}, return_when=asyncio.FIRST_COMPLETED)
        server.should_exit = True
        await serving
    finally:
        await runtime.close()
    if runtime.failed.done():
        runtime.failed.result()


def new_folder() -> Path:
    return ROOT / "logs" / datetime.now().strftime("%Y-%m-%d_%H-%M-%S")


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(prog="python -m gcs.main", description="RescueSwarm ground station")
    parser.add_argument("--folder", type=Path, default=None, help="folder of this run. An existing one is continued")
    parser.add_argument("--lan", action="store_true", help="accept the drones over the network, not only this laptop")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--lora", metavar="PORT", help="USB port of the LoRa board, for example COM5")
    parser.add_argument("--model", help="the laptop's picture check: a YOLO .pt file, or an Ollama model such as qwen3.6:35b-a3b")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG_DIR)
    args = parser.parse_args(argv)
    # A YOLO file has to be there. An Ollama model name is checked when it loads, with what to do if it is missing
    if args.model and args.model.lower().endswith(".pt") and not Path(args.model).is_file():
        parser.error(f"model file {args.model} does not exist")
    args.folder = (args.folder or new_folder()).resolve()
    args.folder.mkdir(parents=True, exist_ok=True)
    try:
        asyncio.run(serve(args))
    except KeyboardInterrupt:
        pass  # Ctrl+C, everything was closed


if __name__ == "__main__":
    multiprocessing.freeze_support()
    sys.exit(main())
