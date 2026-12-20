"""Drone Pi entry point: ties Pixhawk, vision process, dual links, and scout/carrier logic together.

    python -m drone.main --drone 1 --gcs 192.168.10.2 --mavlink udp:127.0.0.1:14540 --lora /dev/ttyUSB0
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
import time
from pathlib import Path
from typing import Any

from drone.carrier import DELIVERY_STAGES, MAX_CENTER_TRIES, SIDE_STEP_M, CarrierLogic
from drone.failsafe import early_return, watch_gcs, watch_process
from drone.kit_release import KitRelease
from drone.landing import MAX_GUIDE_M, STOP_GUIDE_M, my_minute
from drone.pixhawk import Pixhawk
from drone.radio import DroneRadio
from drone.scout import ScoutLogic
from drone.vision import run_vision
from drone.wifi_sender import MediaQueue, run_wifi_sender
from shared.links import next_session
from shared.lora_link import LoraLink
from shared.messages import Message
from shared.settings import DEFAULT_CONFIG_DIR, load_drones, load_settings

TICK_S = 0.2
JOB_REPEAT_S = 1.0


def _write_json(path: Path, data: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, indent=2), encoding="utf-8")
    os.replace(tmp, path)


def _read_json(path: Path) -> dict[str, Any] | None:
    if not path.is_file():
        return None
    return json.loads(path.read_text(encoding="utf-8"))


class DroneApp:
    """Control loop state machine for either a scout ('1'/'2') or the X8 carrier ('3')."""

    def __init__(
        self,
        drone_id: str,
        drone_cfg: dict[str, Any],
        mission_cfg: dict[str, Any],
        folder: Path,
        pixhawk: Pixhawk,
        *,
        lora: LoraLink | None = None,
        model_path: str | None = None,
        camera_source: int | str = 0,
    ) -> None:
        self.drone_id = str(drone_id)
        self.is_scout = drone_cfg["role"] == "scout"
        self.drone_cfg = drone_cfg
        self.mission_cfg = mission_cfg
        self.folder = Path(folder)
        self.folder.mkdir(parents=True, exist_ok=True)
        self.pixhawk = pixhawk
        self.model_path = model_path
        self.camera_source = camera_source

        self.setup_path = self.folder / "setup.json"
        self.state_path = self.folder / "state.json"
        self.setup: dict[str, Any] | None = _read_json(self.setup_path)
        if self.setup:
            self.pixhawk.origin = list(self.setup["origin"])
        saved = _read_json(self.state_path) or {}
        self.state = "Starting"
        self.error: str | None = None
        self.health = {"camera": False, "gps": False, "wifi": False, "lora": False, "vision": False, "pixhawk_hears_pi": False}

        if self.is_scout:
            self.logic: ScoutLogic | CarrierLogic = ScoutLogic(
                self.drone_id, saved=saved.get("logic"), save_cb=self.save_state
            )
        else:
            kits = saved.get("logic", {}).get("kits", mission_cfg["kits_per_load"])
            self.logic = CarrierLogic(KitRelease(kits), saved=saved.get("logic"), save_cb=self.save_state)

        self.session = next_session(self.folder / "session.json")
        self.media = MediaQueue(self.folder / "outbox")
        self.radio = DroneRadio(
            self.drone_id,
            self.session,
            on_message=self.handle_message,
            on_setup=self.save_setup,
            build_status=self.build_status,
            stored_checksum=lambda: self.setup["checksum"] if self.setup else None,
            lora=lora,
        )
        self._ctx = multiprocessing.get_context("spawn")
        self._vision_jobs: Any = None
        self._vision_results: Any = None
        self._vision_proc: Any = None
        self._last_job_sent = 0.0
        self._deliver: dict[str, Any] | None = None

    def _active_cfg(self) -> dict[str, Any]:
        return self.setup["drones"][self.drone_id] if self.setup else self.drone_cfg

    def save_state(self) -> None:
        _write_json(self.state_path, {"logic": self.logic.dump()})

    def save_setup(self, data: dict[str, Any]) -> str | None:
        if self.pixhawk.snapshot()["armed"] is True:
            return "in the air"
        _write_json(self.setup_path, data)
        self.setup = data
        self.pixhawk.origin = list(data["origin"])
        return None

    def find_state(self) -> str:
        """Infer initial state from the Pixhawk on boot/restart."""
        st = self.pixhawk.snapshot()
        if not self.pixhawk.hears_pixhawk():
            return "Starting"
        if st["armed"] is False:
            return "Ready" if self._ready_reason() is None else "NotReady"
        if st["mode"] in ("RTL", "LAND"):
            return "Returning"
        return "Searching" if self.is_scout else "Flying"

    def _ready_reason(self) -> str | None:
        st = self.pixhawk.snapshot()
        if self.setup is None:
            return "no setup data"
        if not self.pixhawk.hears_pixhawk():
            return "Pixhawk not answering"
        if st["gps_fix"] < 3:
            return "no GPS"
        if not self.health["camera"]:
            return "camera not working"
        if not self.health["vision"]:
            return "detector not working"
        if st["battery"] is not None and st["battery"] <= self.mission_cfg["battery_low_pct"]:
            return "battery low"
        return None

    def build_status(self) -> dict[str, Any]:
        st = self.pixhawk.snapshot()
        mono = time.monotonic()
        self.health.update(
            gps=st["gps_fix"] >= 3,
            wifi=self.radio.links.is_heard("wifi", mono),
            lora=self.radio.links.is_heard("lora", mono),
            pixhawk_hears_pi=self.pixhawk.hears_pixhawk(),
        )
        base: dict[str, Any] = {
            "x": st["x"],
            "y": st["y"],
            "height": st["height"],
            "battery": st["battery"],
            "mode": st["mode"],
            "state": self.state,
            "armed": st["armed"],
            "pilot": self.pixhawk.pilot_has_control(),
            "health": dict(self.health),
            "error": self.error,
        }
        if self.is_scout:
            base.update(strip=self.logic.current_strip, plan_number=self.logic.plan_number)
        else:
            tgt = self.logic.current_target()
            base.update(
                target=tgt["id"] if tgt else None,
                list_number=self.logic.list_number,
                kits=self.logic.release.kits,
            )
        return base

    def handle_message(self, msg: Message) -> None:
        mtype = msg["type"]
        if mtype == "strip_list" and self.is_scout:
            self.logic.set_strip_list(msg["strips"], msg["plan_number"])
            return
        if mtype == "targets" and not self.is_scout:
            self.logic.set_targets(msg["targets"], msg["list_number"])
            return
        if mtype == "kits" and not self.is_scout:
            self.logic.set_kits(msg["count"])
            return
        if mtype != "order":
            return

        order = msg["order"]
        if order == "full_state":
            self.radio.queue(self.logic.full_state())
            return
        if self.pixhawk.pilot_has_control() and order not in ("return_all", "land_all"):
            self.radio.refuse(msg, "pilot has control")
            return
        if order == "land_all":
            self.pixhawk.land()
            self.state = "Landing"
        elif order == "return_all":
            self.pixhawk.return_home()
            self.state = "Returning"
        elif order == "hold":
            if (self.pixhawk.snapshot()["height"] or 0.0) < 10.0:
                self.radio.refuse(msg, "below 10 m")
                return
            self.pixhawk.hold()
            self.state = "Hovering"
        elif order == "go_wait":
            if self.setup is None:
                self.radio.refuse(msg, "no setup data")
                return
            wx, wy = self.setup["waiting"][self.drone_id]
            self.pixhawk.go_to(wx, wy, self._active_cfg()["height_m"])
            self.state = "WaitingToLand"
        elif order == "land":
            self.pixhawk.return_home()
            self.state = "Landing"
        elif order == "launch":
            st = self.pixhawk.snapshot()
            if st["armed"] is True:
                self.radio.refuse(msg, "in the air")
                return
            reason = self._ready_reason()
            if reason is not None:
                self.error = reason
                self.radio.refuse(msg, reason)
                return
            self.error = None
            self.state = "TakingOff"
            if self.is_scout:
                self.pixhawk.start_saved_mission()
            else:
                self.pixhawk.arm()
                self.pixhawk.take_off(self._active_cfg()["height_m"])

    def _active_vision_job(self) -> dict[str, Any]:
        h = self.pixhawk.snapshot()["height"] or 0.0
        if self.state == "TakingOff":
            return {"job": "takeoff_pics", "height_m": h}
        if self.state in ("Landing", "Returning"):
            return {"job": "landing", "height_m": h}
        if self.is_scout and self.state == "Searching":
            return {"job": "detect", "height_m": h}
        if not self.is_scout and self.state == "Delivering":
            return {"job": "centre", "height_m": h}
        return {"job": "idle", "height_m": h}

    def _spawn_vision(self) -> Any:
        self._vision_jobs = self._ctx.Queue()
        self._vision_results = self._ctx.Queue()
        return self._ctx.Process(
            target=run_vision,
            args=(
                self.drone_cfg["camera"],
                self.model_path,
                self.mission_cfg["model_min_confidence"],
                self._vision_jobs,
                self._vision_results,
                self.camera_source,
            ),
            daemon=True,
        )

    def _drain_vision(self, now_mono: float) -> None:
        if self._vision_results is None:
            return
        while True:
            try:
                ev = self._vision_results.get_nowait()
            except queue.Empty:
                break
            kind = ev["type"]
            if kind == "health":
                self.health["camera"] = bool(ev["camera"])
                self.health["vision"] = bool(ev["vision"])
            elif kind == "video":
                self.media.set_video_jpeg(ev["jpeg"])
            elif kind == "sighting" and self.is_scout:
                pose = self.pixhawk.position_at(ev["time"])
                if pose is not None and pose["x"] is not None:
                    msg = self.logic.report_person(
                        ev["track"], ev["det"], pose, ev["time"], is_better=(ev["kind"] == "better")
                    )
                    if msg is not None:
                        self.radio.queue(msg)
                        if ev["kind"] == "new":
                            self.media.enqueue_jpeg("detection", msg["id"], ev["jpeg"], float(ev["time"]))
            elif kind == "landing_offset":
                h = float(ev["height_m"])
                if STOP_GUIDE_M < h <= MAX_GUIDE_M:
                    f = float(self.drone_cfg["camera"]["focal_px"])
                    self.pixhawk.send_landing_target(math.atan2(ev["dx_px"], f), math.atan2(ev["dy_px"], f), h)
            elif kind == "people" and not self.is_scout and self._deliver and self._deliver["phase"] == "centre":
                self._step_centre(ev["detections"], now_mono)

    def _step_centre(self, detections: list[dict[str, Any]], now_mono: float) -> None:
        d = self._deliver
        st = self.pixhawk.snapshot()
        if not d or st["x"] is None or st["height"] is None or not detections:
            return
        d["seen_at"] = now_mono
        cam = self._active_cfg()["camera"]
        cx, cy = cam["width"] / 2.0, cam["height"] / 2.0
        det = min(detections, key=lambda p: math.hypot(p["px"] - cx, p["py"] - cy))
        right, ahead = self.logic.centre_offset(det, st["height"], st["roll"], st["pitch"], cam)
        off = math.hypot(right, ahead)
        _, limit_m = DELIVERY_STAGES[d["stage"]]
        if off <= limit_m or (d["tries"] >= MAX_CENTER_TRIES and off <= 2.0):
            if d["stage"] + 1 < len(DELIVERY_STAGES):
                d["stage"] += 1
                d["tries"] = 0
                d["phase"] = "descend"
                self.pixhawk.go_to(st["x"], st["y"], DELIVERY_STAGES[d["stage"]][0])
            else:
                d["phase"] = "sidestep"
                d["step_from"] = (st["x"], st["y"])
                d["step_at"] = now_mono
                self.pixhawk.move_by(SIDE_STEP_M, 0.0)
        elif d["tries"] < MAX_CENTER_TRIES:
            d["tries"] += 1
            self.pixhawk.move_by(right, ahead)
        else:
            self.radio.queue(self.logic.finish_delivery(d["id"], "nobody_found", st["x"], st["y"]))
            self._deliver = None
            self.state = "Flying"

    def _update_carrier(self, st: dict[str, Any], now_mono: float) -> None:
        if self.is_scout or self.setup is None or st["x"] is None or st["armed"] is not True:
            return
        if self.state in ("Flying", "Hovering") and self._deliver is None:
            tgt = self.logic.current_target()
            if tgt is not None:
                self.pixhawk.go_to(tgt["x"], tgt["y"], DELIVERY_STAGES[0][0])
                self._deliver = {"id": tgt["id"], "target": tgt, "stage": 0, "tries": 0, "phase": "goto",
                                 "started": now_mono, "seen_at": now_mono}
                self.state = "Delivering"
            return
        d = self._deliver
        if d is None:
            return
        if now_mono - d["started"] > self.mission_cfg["delivery_limit_s"]:
            self.radio.queue(self.logic.finish_delivery(d["id"], "out_of_time", st["x"], st["y"]))
            self._deliver = None
            self.state = "Flying"
        elif d["phase"] == "goto" and math.hypot(st["x"] - d["target"]["x"], st["y"] - d["target"]["y"]) <= 3.0:
            d["phase"] = "centre"
            d["seen_at"] = now_mono
        elif d["phase"] == "descend" and st["height"] is not None and abs(st["height"] - DELIVERY_STAGES[d["stage"]][0]) <= 0.6:
            d["phase"] = "centre"
            d["seen_at"] = now_mono
        elif d["phase"] == "sidestep":
            sx, sy = d["step_from"]
            if math.hypot(st["x"] - sx, st["y"] - sy) >= SIDE_STEP_M * 0.6 or now_mono - d["step_at"] >= 3.0:
                self.radio.queue(self.logic.execute_drop(d["id"], st["x"], st["y"]))
                self._deliver = None
                self.state = "Flying"
        elif d["phase"] == "centre" and now_mono - d["seen_at"] > 5.0:
            self.radio.queue(self.logic.finish_delivery(d["id"], "nobody_found", st["x"], st["y"]))
            self._deliver = None
            self.state = "Flying"

    def _update_scout_strip(self, st: dict[str, Any]) -> None:
        if not self.is_scout or self.setup is None or self.state != "Searching" or st["x"] is None:
            return
        idx_map = self.setup["strip_wp_index"].get(self.drone_id, {})
        seq = st.get("mission_seq")
        active = next((int(k) for k, v in idx_map.items() if seq is not None and v <= seq < v + 2), None)
        strips_by_no = {s["number"]: s for s in self.setup["strips"]}
        prev = self.logic.current_strip
        if prev is not None and active != prev:
            self.radio.queue(self.logic.finish_strip(prev))
            nxt = self.logic.next_strip()
            if nxt is not None and str(nxt) in idx_map:
                self.pixhawk.jump_to_strip(idx_map[str(nxt)])
                self.logic.current_strip = nxt
            elif nxt is None:
                wx, wy = self.setup["waiting"][self.drone_id]
                self.pixhawk.go_to(wx, wy, self._active_cfg()["height_m"])
                self.state = "WaitingToLand"
        elif active is not None and active in strips_by_no:
            self.logic.current_strip = active
            prog = self.logic.strip_progress(st["x"], st["y"], strips_by_no[active])
            self.logic.record_frame_on_strip(active, prog)

    def step(self, now_mono: float, now_utc: float) -> None:
        """One control tick (priority: pilot > links-lost > battery > normal state updates)."""
        self.pixhawk.send_heartbeat()
        self.radio.poll_lora()
        self._drain_vision(now_mono)
        st = self.pixhawk.snapshot()

        if st["armed"] is False and self.state in ("Landing", "Returning", "TakingOff"):
            self.state = "Ready" if self._ready_reason() is None else "NotReady"
        elif self.state == "Starting":
            self.state = self.find_state()
        elif self.state == "TakingOff" and (st["height"] or 0.0) >= self._active_cfg()["height_m"] - 1.5:
            self.state = "Searching" if self.is_scout else "Flying"

        if self.pixhawk.pilot_has_control():
            return
        if (
            st["armed"] is True
            and self.state not in ("Returning", "Landing")
            and watch_gcs(self.radio.links, now_mono, self.mission_cfg["link_lost_s"])
            and my_minute(self.drone_id, now_utc, self.mission_cfg["landing_slot_s"])
        ):
            self.pixhawk.return_home()
            self.state = "Returning"
            return

        if st["armed"] is True and self.setup is not None and self.state not in ("Returning", "Landing"):
            wx, wy = self.setup["waiting"][self.drone_id]
            cfg = self._active_cfg()
            home_s = math.hypot(st["x"] - wx, st["y"] - wy) / cfg["speed_mps"] if st["x"] is not None else 0.0
            wait_s = self.mission_cfg["wait_allowance_s"] if self.is_scout else self.mission_cfg["x8_wait_allowance_s"]
            if early_return(st["battery"], self.mission_cfg["battery_low_pct"], cfg["battery_pct_per_min"], home_s, wait_s, 30.0):
                self.pixhawk.return_home()
                self.state = "Returning"
                return

        self._update_scout_strip(st)
        self._update_carrier(st, now_mono)

        if self._vision_jobs is not None and now_mono - self._last_job_sent >= JOB_REPEAT_S:
            self._last_job_sent = now_mono
            self._vision_jobs.put(self._active_vision_job())

    async def run(self, gcs_host: str, gcs_port: int = 8000) -> None:
        self.pixhawk.start()
        self._vision_proc, _ = watch_process(None, self._spawn_vision)
        stop = asyncio.Event()
        control_url = f"ws://{gcs_host}:{gcs_port}/ws/control/{self.drone_id}"
        media_url = f"ws://{gcs_host}:{gcs_port}/ws/media/{self.drone_id}"
        tasks = [
            asyncio.create_task(self.radio.run_wifi(control_url, stop)),
            asyncio.create_task(run_wifi_sender(media_url, self.media, stop)),
        ]
        try:
            while True:
                self._vision_proc, _ = watch_process(self._vision_proc, self._spawn_vision)
                self.step(time.monotonic(), time.time())
                await asyncio.sleep(TICK_S)
        finally:
            stop.set()
            for t in tasks:
                t.cancel()
            await asyncio.gather(*tasks, return_exceptions=True)
            if self._vision_proc is not None and self._vision_proc.is_alive():
                self._vision_jobs.put(None)
                self._vision_proc.join(timeout=3.0)
                if self._vision_proc.is_alive():
                    self._vision_proc.terminate()
            self.pixhawk.close()


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(prog="python -m drone.main", description="RescueSwarm drone program")
    parser.add_argument("--drone", required=True, choices=("1", "2", "3"))
    parser.add_argument("--gcs", default="192.168.10.2", help="GCS laptop IP")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--mavlink", default="udp:127.0.0.1:14540")
    parser.add_argument("--lora", metavar="PORT", help="USB port of the LoRa board")
    parser.add_argument("--model", help="YOLO model file (.pt or ncnn folder)")
    parser.add_argument("--camera", default="0", help="Camera index or video path")
    parser.add_argument("--folder", type=Path, default=Path("drone_data"))
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG_DIR)
    args = parser.parse_args(argv)

    mission_cfg = load_settings(args.config / "mission.yaml")
    drone_cfg = load_drones(args.config)[args.drone]
    px = Pixhawk(args.mavlink, drone_sysid=drone_cfg["mavlink_id"], pi_sysid=drone_cfg["pi_mavlink_id"])
    lora = LoraLink(args.lora) if args.lora else None
    cam_src: int | str = int(args.camera) if args.camera.isdigit() else args.camera
    app = DroneApp(
        args.drone, drone_cfg, mission_cfg, args.folder, px,
        lora=lora, model_path=args.model, camera_source=cam_src,
    )
    try:
        asyncio.run(app.run(args.gcs, args.port))
    except KeyboardInterrupt:
        pass
    finally:
        if lora is not None:
            lora.close()


if __name__ == "__main__":
    multiprocessing.freeze_support()
    sys.exit(main())
