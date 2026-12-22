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

from drone.carrier import DELIVERY_STAGES, MAX_STALLED_CORRECTIONS, SIDE_STEP_M, CarrierLogic
from drone.failsafe import early_return, watch_gcs, watch_process
from drone.kit_release import KitRelease
from drone.landing import MAX_GUIDE_M, STOP_GUIDE_M, my_minute
from drone.pixhawk import Pixhawk
from drone.radio import DroneRadio
from drone.scout import ScoutLogic, is_turning
from drone.detector import SeenTwice
from shared.camera_math import report_position
from shared.geo import is_inside
from drone.vision import CENTRE_IMGSZ, frame_size_ok, run_vision
from drone.wifi_sender import MediaQueue, run_wifi_sender
from shared.links import next_session
from shared.lora_link import LoraLink
from shared.messages import MAX_POSITION_M, Message
from shared.settings import DEFAULT_CONFIG_DIR, load_drones, load_settings

TICK_S = 0.05
JOB_REPEAT_S = 1.0
MAX_FRAME_AGE_S = 0.5


def _write_json(path: Path, data: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp")
    with tmp.open("w", encoding="utf-8") as out:
        json.dump(data, out)
        out.flush()
        os.fsync(out.fileno())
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
        self.health = {
            "camera": False,
            "gps": False,
            "wifi": False,
            "lora": False,
            "vision": False,
            "pixhawk_hears_pi": False,
        }

        self.logic = self._new_logic(saved.get("logic") or {}, mission_cfg["kits_per_load"])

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
        self._vision_started_at: float | None = None
        self._last_job_sent = 0.0
        self._deliver: dict[str, Any] | None = None
        self._tracker = SeenTwice()
        self._return_pending = False
        self._return_locked = False
        self._emergency = False
        self._boot_at = None
        self._arm_at = None
        self._arm_attempts = 0
        self._climbing = False
        self._jump_pending = None
        self._last_health = None
        self._last_photo = None
        self._last_job = None
        self._proof_high = None
        self._proof_low = None
        self._extra_seen = []
        if self.setup:
            self.mission_cfg = self.setup["settings"]

    def _active_cfg(self) -> dict[str, Any]:
        return self.setup["drones"][self.drone_id] if self.setup else self.drone_cfg

    def _new_logic(self, saved: dict[str, Any], kits_per_load: int) -> ScoutLogic | CarrierLogic:
        if self.is_scout:
            return ScoutLogic(self.drone_id, saved=saved, save_cb=self.save_state)
        kits = saved.get("kits", kits_per_load)
        release = self.logic.release if hasattr(self, "logic") else KitRelease.from_driver(kits)  # same motor
        release.kits = kits
        return CarrierLogic(release, saved=saved, save_cb=self.save_state)

    def save_state(self) -> None:
        _write_json(self.state_path, {"logic": self.logic.dump()})

    def save_setup(self, data: dict[str, Any]) -> str | None:
        if self.pixhawk.snapshot()["armed"] is True:
            return "in the air"
        if not self.setup or self.setup["checksum"] != data["checksum"]:
            # Another plan is another mission. Old finished strips, delivered spots, kits and list numbers would
            # mark strips as searched, skip people and make the drone ignore the new GCS's lower numbers.
            # The plan is locked once the mission starts, so a restart mid-mission keeps its progress.
            # Only the report counter stays, so report IDs never repeat.
            keep = {"counter": self.logic.counter} if self.is_scout else {"extra_count": self.logic.extra_count}
            self.logic = self._new_logic(keep, data["settings"]["kits_per_load"])
            self.save_state()
        _write_json(self.setup_path, data)
        self.setup = data
        self.mission_cfg = data["settings"]
        self.pixhawk.origin = list(data["origin"])
        return None

    def find_state(self) -> str:
        """Infer initial state from the Pixhawk on boot/restart."""
        st = self.pixhawk.snapshot()
        if not self.pixhawk.hears_pixhawk():
            return "Starting"
        if st["armed"] is None:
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
        if st["gps_fix"] < 3 or st["clock_offset"] is None:
            return "no GPS"
        if not self.is_scout and self.logic.release.release is None:
            return "kit release failed"
        if st["prearm_ok"] is False or st["battery"] is None:
            return "not ready"
        if not self.health["camera"]:
            return "camera not working"
        if not self.health["vision"]:
            return "detector not working"
        if st["battery"] is not None and st["battery"] <= self.mission_cfg["battery_low_pct"]:
            return "battery low"
        return None

    def _can_divert(self, st: dict[str, Any]) -> bool:
        """Allow one route change on a long, level transit, never during an approach."""
        d = self._deliver
        return bool(
            self.state == "Delivering" and d and d["phase"] == "goto" and not d.get("diverted")
            and not self._return_pending and not self._return_locked and not self._emergency
            and st["armed"] and st["mode"] == "GUIDED" and self.pixhawk.hears_pixhawk()
            and not self.pixhawk.pilot_has_control() and st["gps_fix"] >= 3
            and st["height"] is not None and abs(st["height"] - DELIVERY_STAGES[0][0]) <= 0.6
            and 0 <= time.time() - st["height_at"] <= 1 and st["x"] is not None
            and math.hypot(st["x"] - d["target"]["x"], st["y"] - d["target"]["y"]) > 30
        )

    def build_status(self) -> dict[str, Any]:
        st = self.pixhawk.snapshot()
        mono = time.monotonic()
        self.health.update(
            gps=st["gps_fix"] >= 3,
            wifi=self.radio.links.is_heard("wifi", mono),
            lora=self.radio.links.is_heard("lora", mono),
            pixhawk_hears_pi=0 <= time.time() - st["echo_at"] < 3.0,
        )
        # A plan made for another place puts the drone too far from its origin to send. The status still goes out
        far = any(v is not None and abs(v) > MAX_POSITION_M for v in (st["x"], st["y"]))
        base: dict[str, Any] = {
            "x": None if far else st["x"],
            "y": None if far else st["y"],
            "height": st["height"],
            "battery": st["battery"],
            "mode": st["mode"],
            "state": self.state,
            "armed": st["armed"],
            "pilot": self.pixhawk.pilot_has_control(),
            "health": dict(self.health),
            "error": self.error or ("far from the plan" if far else None),
        }
        if self.is_scout:
            base.update(strip=self.logic.current_strip, plan_number=self.logic.plan_number)
        else:
            tgt = self.logic.current_target()
            if self._can_divert(st):
                base["state"] = "Flying"  # GCS may now evaluate a shorter route.
            base.update(
                target=tgt["id"] if tgt else None,
                list_number=self.logic.list_number,
                kits=self.logic.release.kits,
            )
        return base

    def _wait(self, *, locked: bool = False) -> None:
        self._deliver = None
        self._return_pending = False
        self._return_locked |= locked
        self._jump_pending = None
        if self.is_scout:
            self.logic.current_strip = None
        wx, wy = self.setup["waiting"][self.drone_id]
        self.pixhawk.go_to(wx, wy, self._active_cfg()["height_m"])
        self.state = "WaitingToLand"

    def _arm(self) -> None:
        self._arm_attempts += 1
        self._arm_at = time.monotonic()
        if self.is_scout:
            self.pixhawk.start_saved_mission()
        else:
            self.pixhawk.arm()

    def handle_message(self, msg: Message) -> None:
        mtype = msg["type"]
        order = msg.get("order")
        if order == "full_state":
            self.radio.queue(self.logic.full_state())
            return
        if self.pixhawk.pilot_has_control():
            self.radio.refuse(msg, "pilot has control")
            return
        st = self.pixhawk.snapshot()
        if self._emergency and order != "land_all":
            self.radio.refuse(msg, "not possible in this state")
            return
        if mtype in ("strip_list", "targets"):
            if self.state in ("Landing", "Returning") or (st["armed"] and self._return_locked):
                self.radio.refuse(msg, "not possible in this state")
                return
            if mtype == "strip_list" and self.is_scout:
                if self.setup is not None and any(
                    str(n) not in self.setup["strip_wp_index"][self.drone_id] for n in msg["strips"]
                ):
                    self.radio.refuse(msg, "not possible in this state")
                    return
                changed = self.logic.set_strip_list(msg["strips"], msg["plan_number"])
                if changed and self.state == "WaitingToLand" and self.logic.strips:
                    self._jump(self.logic.next_strip(), resume=True)
            elif mtype == "targets" and not self.is_scout:
                targets = msg["targets"]
                if self.logic.list_number is not None and msg["list_number"] <= self.logic.list_number:
                    return
                d = self._deliver
                divert = d and (not targets or targets[0]["id"] != d["id"])
                if divert and (not targets or not self._can_divert(st) or not is_inside(
                    [[st["x"], st["y"]], [targets[0]["x"], targets[0]["y"]]], self.setup["fence"]
                )):
                    self.radio.refuse(msg, "not possible in this state")
                    return
                changed = self.logic.set_targets(targets, msg["list_number"])
                if changed and divert:
                    tgt = self.logic.current_target()
                    d.update(id=tgt["id"], target=tgt, diverted=True)
                    self.pixhawk.go_to(tgt["x"], tgt["y"], DELIVERY_STAGES[0][0])
                if changed and self.state == "WaitingToLand" and self.logic.current_target():
                    self.state = "Flying"
            return
        if mtype == "kits" and not self.is_scout:
            if st["armed"] is not False or not 1 <= msg["count"] <= self.mission_cfg.get("kit_stock", 10):
                self.radio.refuse(msg, "not possible in this state")
            else:
                self.logic.set_kits(msg["count"])
            return
        if order == "land_all":
            self._emergency = True
            self._deliver = None
            self._return_pending = False
            self._return_locked = True
            self.pixhawk.land()
            self.state = "Landing"
        elif order in ("return_all", "go_wait", "hold"):
            if self.setup is None:
                self.radio.refuse(msg, "no setup data")
            elif self.state in ("Returning", "Landing") and order != "hold":
                return
            elif order == "hold" and (st["height"] or 0.0) <= 10:
                self.radio.refuse(msg, "below 10 m")
            elif order == "go_wait" and self._deliver:
                self._return_pending = True
            else:
                self._wait(locked=order == "return_all")
        elif order == "land":
            if self.state not in ("WaitingToLand", "TakingOff"):
                self.radio.refuse(msg, "not possible in this state")
                return
            self.pixhawk.return_home()
            self.state = "Landing"
        elif order == "launch":
            reason = self._ready_reason()
            if st["armed"] is not False or self.state == "TakingOff":
                reason = "in the air"
            if reason is not None:
                self.error = reason
                self.radio.refuse(msg, reason)
                return
            self.error = None
            self._arm_attempts = 0
            self._climbing = self._return_locked = False
            self.state = "TakingOff"
            self._arm()

    def _active_vision_job(self) -> dict[str, Any]:
        h = self.pixhawk.snapshot()["height"] or 0.0
        if self.state == "TakingOff":
            return {"job": "takeoff_pics", "height_m": h}
        if self.state in ("Landing", "Returning"):
            return {"job": "landing", "height_m": h}
        if self.is_scout and self.state == "Searching":
            return {"job": "detect", "height_m": h}
        if not self.is_scout and self.state == "Delivering":
            return {"job": "centre", "height_m": h, "imgsz": CENTRE_IMGSZ}
        return {"job": "idle", "height_m": h}

    def _drop_vision_queues(self) -> None:
        for old_q in (self._vision_jobs, self._vision_results):
            if old_q is not None:
                old_q.cancel_join_thread()  # avoid hanging on exit if a killed child left the feeder blocked
                old_q.close()
        self._vision_jobs = None
        self._vision_results = None

    def _spawn_vision(self) -> Any:
        self._drop_vision_queues()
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

    def _check_vision(self, now_mono: float) -> bool:
        self._vision_proc, restarted = watch_process(
            self._vision_proc,
            self._spawn_vision,
            now=now_mono,
            started_at=self._vision_started_at,
            last_health=self._last_health,
        )
        if restarted:
            self._vision_started_at = now_mono
            self._last_health = None
            self._last_job = None
            self._last_job_sent = 0.0
            self.health.update(camera=False, vision=False)
        return restarted

    def _scan(self, ev: dict[str, Any]) -> None:
        camera = self._active_cfg()["camera"]
        if not frame_size_ok(ev.get("frame_size"), camera):
            return
        pose = self.pixhawk.position_at(ev["time"])
        if not pose or pose["x"] is None or not pose["height"] or is_turning(pose):
            return
        n = self.logic.current_strip
        if n is not None:
            strip = next((s for s in self.setup["strips"] if s["number"] == n), None)
            if strip is not None:
                progress = self.logic.strip_progress(
                    pose["x"], pose["y"], strip, self.mission_cfg.get("strip_spacing_m", 19.0)
                )
                if progress is not None:
                    self.logic.record_frame_on_strip(n, progress)

        def ground(x, y):
            return report_position(dict(pose, px=x, py=y), camera)

        for det in ev["detections"]:
            det["center_dist"] = math.hypot(det["px"] - camera["width"] / 2, det["py"] - camera["height"] / 2)
        for hit in self._tracker.update(ev["detections"], ev["time"], ground):
            msg = self.logic.report_person(
                hit["track"], hit["det"], pose, ev["time"], is_better=hit["kind"] == "better"
            )
            if msg:
                self.radio.queue(msg)
                if hit["kind"] == "new":
                    self.media.enqueue_jpeg("detection", msg["id"], ev["jpeg"], ev["time"])

    @staticmethod
    def _record_rejection(d: dict[str, Any], ev: dict[str, Any], age: float, category: str, detail: str) -> None:
        counts = d.setdefault("reject_counts", {})
        counts[category] = counts.get(category, 0) + 1
        d["rejection"] = category
        d["rejection_detail"] = detail
        d["max_age"] = max(d.get("max_age", 0.0), age)
        infer = ev.get("infer_s")
        infer_txt = ""
        if infer is not None:
            d["max_infer_s"] = max(d.get("max_infer_s", 0.0), float(infer))
            infer_txt = f" infer={float(infer):.2f}s"
        imgsz = ev.get("imgsz")
        imgsz_txt = f" imgsz={imgsz}" if imgsz is not None else ""
        size = ev.get("frame_size")
        size_txt = f" size={size[0]}x{size[1]}" if size else ""
        dets = len(ev.get("detections") or ())
        print(
            f"X8 {d['id']} {d['phase']} stage={d['stage']} t={ev['time']:.3f} age={age:.2f}s"
            f"{infer_txt}{imgsz_txt}{size_txt} dets={dets}: {detail}",
            flush=True,
        )

    @staticmethod
    def _reject_summary(d: dict[str, Any]) -> str:
        counts = d.get("reject_counts") or {}
        if not counts:
            return "no frames received"
        parts = [f"{k}={v}" for k, v in sorted(counts.items())]
        extra = f" max_age={d.get('max_age', 0.0):.2f}s"
        if "max_infer_s" in d:
            extra += f" max_infer={d['max_infer_s']:.2f}s"
        return f"{', '.join(parts)};{extra}"

    def _drain_vision(self, now_mono: float, *, video_only: bool = False) -> None:
        if self._vision_results is None:
            return
        people_events: list[dict[str, Any]] = []
        while True:
            try:
                ev = self._vision_results.get_nowait()
            except queue.Empty:
                break
            kind = ev["type"]
            if kind == "health":
                self._last_health = now_mono
                self.health.update(camera=bool(ev["camera"]), vision=bool(ev["vision"]))
            elif kind == "video":
                self.media.set_video_jpeg(ev["jpeg"])
                self._last_photo = ev
            elif video_only or self.pixhawk.pilot_has_control():
                continue
            elif kind == "scan" and self.state == "Searching" and time.time() - ev["time"] <= 1:
                self._scan(ev)
            elif kind == "landing_offset" and self.state in ("Landing", "Returning"):
                h = ev["height_m"]
                if STOP_GUIDE_M < h <= MAX_GUIDE_M:
                    f = self.drone_cfg["camera"]["focal_px"]
                    self.pixhawk.send_landing_target(math.atan2(ev["dx_px"], f), math.atan2(ev["dy_px"], f), h)
            elif kind == "people" and self.state == "Delivering" and self._deliver:
                people_events.append(ev)

        if not people_events or self.state != "Delivering" or not self._deliver:
            return
        d = self._deliver
        if now_mono - d["started"] >= self.mission_cfg["delivery_limit_s"]:
            return
        if d["phase"] not in ("centre", "search"):
            return

        # Evaluate newest frames first so an older frame in the same tick cannot mask a fresher one.
        now_utc = time.time()
        chosen = None
        for ev in sorted(people_events, key=lambda item: item["time"], reverse=True):
            age = now_utc - ev["time"]
            if ev["time"] < d["after"]:
                self._record_rejection(
                    d, ev, age, "before movement ended",
                    f"before movement ended (dt={ev['time'] - d['after']:.2f}s)",
                )
            elif age < 0:
                self._record_rejection(
                    d, ev, age, "future frame", f"future frame timestamp (age={age:.2f}s)",
                )
            elif age > MAX_FRAME_AGE_S:
                self._record_rejection(
                    d, ev, age, "stale frame",
                    f"stale frame (age={age:.2f}s > {MAX_FRAME_AGE_S:.2f}s)",
                )
            elif chosen is None:
                chosen = (ev, age)
            else:
                self._record_rejection(
                    d, ev, age, "superseded", "superseded by newer frame in same tick",
                )
        if chosen is None:
            return
        ev, age = chosen
        if not ev["detections"]:
            h = self.pixhawk.snapshot()["height"]
            self._record_rejection(d, ev, age, "no detection", f"no detection (h={h})")
            return
        result = self._step_centre(
            ev["detections"], now_mono, frame_time=ev["time"], frame_size=ev.get("frame_size")
        )
        if result and self._deliver is d:
            category, detail = result if isinstance(result, tuple) else (result, result)
            self._record_rejection(d, ev, age, category, detail)
        elif self._deliver is d:
            d["rejection"] = None
            d["rejection_detail"] = None

    def _step_centre(
        self,
        detections: list[dict[str, Any]],
        now_mono: float,
        *,
        frame_time: float | None = None,
        frame_size: tuple[int, int] | list[int] | None = None,
    ) -> tuple[str, str] | str | None:
        d = self._deliver
        st = self.pixhawk.snapshot()
        if not d or d["phase"] not in ("centre", "search"):
            return "movement pending", f"movement pending (phase={d['phase'] if d else None})"
        if st["x"] is None or st["height"] is None or st["height"] <= 0:
            return "missing pose", f"missing pose (x={st['x']}, h={st['height']})"
        if is_turning(st):
            return "excessive tilt", f"excessive tilt (roll={st['roll']:.1f}, pitch={st['pitch']:.1f})"
        if d["stage"] == 2 and not self._at_drop_height(st):
            h_age = time.time() - st["height_at"]
            return (
                "stale or incorrect release altitude",
                f"stale or incorrect release altitude (h={st['height']:.2f}m, h_age={h_age:.2f}s)",
            )
        camera = self._active_cfg()["camera"]
        if not frame_size_ok(frame_size, camera):
            return (
                "frame size mismatch",
                f"frame size mismatch ({frame_size[0]}x{frame_size[1]} != {camera['width']}x{camera['height']})",
            )
        pose = st
        if frame_time is not None:
            matched = self.pixhawk.position_at(frame_time)
            if matched is not None:
                if matched["x"] is None or matched["height"] is None or matched["height"] <= 0:
                    return "missing pose", f"missing pose at frame time (x={matched['x']}, h={matched['height']})"
                if is_turning(matched):
                    return (
                        "excessive tilt",
                        f"excessive tilt at frame time (roll={matched['roll']:.1f}, pitch={matched['pitch']:.1f})",
                    )
                pose = matched
            elif getattr(self.pixhawk, "_poses", None):
                return "no pose at frame time", "no recorded pose within 1.0s of frame time"
        target = d["target"]
        candidates = []
        invalid_errors: list[str] = []
        served_count = 0
        for det in detections:
            try:
                x, y = report_position({**pose, **det}, camera)
            except ValueError as exc:
                invalid_errors.append(str(exc))
                continue
            if self.logic.already_served(x, y):
                served_count += 1
            else:
                candidates.append((math.hypot(x - target["x"], y - target["y"]), det, x, y))
        if not candidates:
            if invalid_errors and not served_count:
                return "invalid projection", f"invalid projection ({invalid_errors[0]})"
            return "no unserved candidate", f"no unserved candidate (served={served_count}, invalid={len(invalid_errors)})"
        candidates.sort(key=lambda item: item[0])
        _, det, x, y = candidates[0]
        for _, _, ex, ey in candidates[1:]:
            if all(math.hypot(ex - t["x"], ey - t["y"]) > 5 for t in self.logic.targets + self._extra_seen):
                self.radio.queue(self.logic.report_extra_person(ex, ey))
                self._extra_seen.append(dict(x=ex, y=ey))
        if d.get("recovering"):
            d["reacquired"] = True
        d.update(phase="centre", seen_at=now_mono, acquired=True)
        d.pop("search_at", None)
        if pose is st:
            right, ahead = self.logic.centre_offset(det, st["height"], st["roll"], st["pitch"], camera)
        else:
            dx, dy = x - st["x"], y - st["y"]
            heading = math.radians(st["heading"])
            right = dx * math.cos(heading) - dy * math.sin(heading)
            ahead = dx * math.sin(heading) + dy * math.cos(heading)
        off = math.hypot(right, ahead)
        _, limit = DELIVERY_STAGES[d["stage"]]
        print(f"X8 {d['id']} stage {d['stage']} offset {off:.2f} m, limit {limit:.2f} m", flush=True)
        if off <= limit:
            if d["stage"] < 2:
                d.update(stage=d["stage"] + 1, stalled=0, best=math.inf, phase="descend")
                self.pixhawk.go_to(st["x"], st["y"], DELIVERY_STAGES[d["stage"]][0])
            else:
                right_step, ahead_step, step_vec = self._pick_sidestep(st)
                d.update(
                    phase="sidestep",
                    step_from=(st["x"], st["y"]),
                    step_at=now_mono,
                    final=(x, y),
                    heading=math.radians(st["heading"]),
                    step_vec=step_vec,
                )
                self.pixhawk.move_by(right_step, ahead_step)
        else:
            if off < d["best"] - 0.05:
                d.update(best=off, stalled=0)
            else:
                d["stalled"] += 1
            if d["stalled"] >= MAX_STALLED_CORRECTIONS:
                self._end_delivery(st, "centring_failed")
                return None
            d.update(phase="settle", move_from=(st["x"], st["y"]), moved_at=now_mono, stable_at=None)
            print(f"X8 {d['id']} move right {right:.2f} m, ahead {ahead:.2f} m", flush=True)
            self.pixhawk.move_by(right, ahead)
        return None

    def _settle(self, st, now):
        d = self._deliver
        if now - d["moved_at"] > 8:
            self._end_delivery(st, "centring_failed")
            return
        # Require actual displacement and consecutive fresh, slow position samples.
        if (not 0 <= time.time() - st["height_at"] <= 1 or st["speed"] is None
                or st["speed"] > 0.25 or is_turning(st)
                or math.dist(d["move_from"], (st["x"], st["y"])) < 0.15):
            d["stable_at"] = None
        elif d["stable_at"] is None:
            d["stable_at"] = st["height_at"]
        elif st["height_at"] - d["stable_at"] >= 0.4:
            print(f"X8 {d['id']} settled after {now - d['moved_at']:.1f} s", flush=True)
            d.update(phase="centre", seen_at=now, after=time.time())

    def _end_delivery(self, st, result=None):
        if result:
            print(
                f"X8 {self._deliver['id']} {self._deliver['phase']}: {result} "
                f"({self._reject_summary(self._deliver)})",
                flush=True,
            )
            self.radio.queue(self.logic.finish_delivery(self._deliver["id"], result, st["x"], st["y"]))
        self._deliver = None
        if self._return_pending:
            self._wait(locked=True)
        else:
            self.state = "Flying"
            self.pixhawk.go_to(st["x"], st["y"], self._active_cfg()["height_m"])

    @staticmethod
    def _at_drop_height(st):
        # GLOBAL_POSITION_INT.relative_alt is above home, not terrain clearance.
        return (st["height"] is not None and 0 <= time.time() - st["height_at"] <= 1
                and abs(st["height"] - DELIVERY_STAGES[2][0]) <= 0.6)

    def _pick_sidestep(self, st: dict[str, Any]) -> tuple[float, float, tuple[float, float]]:
        """Pick a body-frame sidestep direction that stays inside the fence (right first when clear)."""
        heading = math.radians(st["heading"])
        right = (math.cos(heading), -math.sin(heading))
        ahead = (math.sin(heading), math.cos(heading))
        options = (
            (SIDE_STEP_M, 0.0, right),
            (-SIDE_STEP_M, 0.0, (-right[0], -right[1])),
            (0.0, SIDE_STEP_M, ahead),
            (0.0, -SIDE_STEP_M, (-ahead[0], -ahead[1])),
        )
        fence = self.setup["fence"]
        for margin in (SIDE_STEP_M + 1.0, SIDE_STEP_M):
            for r, a, vec in options:
                if is_inside([[st["x"] + vec[0] * margin, st["y"] + vec[1] * margin]], fence):
                    return r, a, vec
        return options[0]

    def _release(self, st, now):
        d = self._deliver
        dx, dy = st["x"] - d["step_from"][0], st["y"] - d["step_from"][1]
        vx, vy = d.get("step_vec") or (math.cos(d["heading"]), -math.sin(d["heading"]))
        moved = dx * vx + dy * vy
        if now - d["step_at"] > 5:
            print(f"X8 {d['id']} sidestep timed out after 5 s (moved={moved:.2f}m, h={st['height']})", flush=True)
            self._end_delivery(st, "out_of_time")
            return
        if (
            moved < SIDE_STEP_M * 0.8
            or not self._at_drop_height(st)
            or is_turning(st)
            or self.pixhawk.pilot_has_control()
            or st["mode"] != "GUIDED"
        ):
            return
        msg = self.logic.execute_drop(d["id"], *d["final"])
        self.radio.queue(msg)
        if msg.get("result") == "delivered":
            self._proof_high = d["id"]
            self._proof_low = (d["id"], time.time())
        self._end_delivery(st)

    def _search(self, st, now):
        d = self._deliver
        if d["phase"] == "centre":
            print(
                f"X8 {d['id']} no usable detection for 5 s at stage {d['stage']} ({self._reject_summary(d)})",
                flush=True,
            )
            # A recovery can climb several stages, but only one re-approach is allowed.
            if d["reacquired"]:
                self._end_delivery(st, "target_lost")
                return
            if d["stage"]:
                d.update(stage=d["stage"] - 1, phase="descend", recovering=True, stalled=0, best=math.inf)
                self.pixhawk.go_to(st["x"], st["y"], DELIVERY_STAGES[d["stage"]][0])
                return
            d.update(phase="search", search_at=now, corner=-1, recovering=d["acquired"])
        corner = int((now - d["search_at"]) / 5)
        if corner >= 4:
            self._end_delivery(st, "target_lost" if d["acquired"] else "nobody_found")
        elif corner != d["corner"]:
            d["corner"] = corner
            dx, dy = ((-5, -5), (-5, 5), (5, 5), (5, -5))[corner]
            point = [d["target"]["x"] + dx, d["target"]["y"] + dy]
            if is_inside([[st["x"], st["y"]], point], self.setup["fence"]):
                self.pixhawk.go_to(*point, DELIVERY_STAGES[0][0])

    def _update_carrier(self, st: dict[str, Any], now_mono: float) -> None:
        if self.is_scout or self.setup is None or st["x"] is None or st["armed"] is not True:
            return
        if self._proof_low and self._last_photo:
            sid, released = self._proof_low
            if self._last_photo["time"] > released:
                if st["height"] is not None and 2.9 <= st["height"] <= 4.1:
                    self.media.enqueue_jpeg("proof", sid, self._last_photo["jpeg"], self._last_photo["time"])
                self._proof_low = None
        if self._proof_high and st["height"] is not None and 7 <= st["height"] <= 9 and self._last_photo:
            if time.time() - self._last_photo["time"] < 0.5:
                self.media.enqueue_jpeg(
                    "proof_high", self._proof_high, self._last_photo["jpeg"], self._last_photo["time"]
                )
                self._proof_high = None
        if self._proof_high and (st["height"] or 0) > 9:
            self._proof_high = None
        if self.state == "Flying":
            tgt = self.logic.current_target()
            if tgt and self.logic.release.kits and not self._proof_high:
                self.pixhawk.go_to(tgt["x"], tgt["y"], DELIVERY_STAGES[0][0])
                self._deliver = dict(
                    id=tgt["id"],
                    target=tgt,
                    stage=0,
                    stalled=0,
                    best=math.inf,
                    acquired=False,
                    recovering=False,
                    reacquired=False,
                    phase="goto",
                    started=now_mono,
                    seen_at=now_mono,
                )
                self.state = "Delivering"
            return
        d = self._deliver
        if not d or self.state != "Delivering":
            return
        if now_mono - d["started"] >= self.mission_cfg["delivery_limit_s"]:
            self._end_delivery(st, "out_of_time")
        elif d["phase"] in ("goto", "descend"):
            height = st["height"]
            if d["phase"] == "goto" and math.hypot(st["x"] - d["target"]["x"], st["y"] - d["target"]["y"]) > 3:
                return
            if d["stage"] == 2 and not self._at_drop_height(st):
                return
            if height is not None and abs(height - DELIVERY_STAGES[d["stage"]][0]) <= 0.6:
                d.update(phase="centre", seen_at=now_mono, after=time.time())
        elif d["phase"] == "settle":
            self._settle(st, now_mono)
        elif d["phase"] == "sidestep":
            self._release(st, now_mono)
        elif d["phase"] == "search" or (d["phase"] == "centre" and now_mono - d["seen_at"] > 5):
            self._search(st, now_mono)

    def _jump(self, number: int, resume: bool = False) -> None:
        index = self.setup["strip_wp_index"][self.drone_id][str(number)]
        if resume:
            self.pixhawk.resume_strip(index)
        else:
            self.pixhawk.jump_to_strip(index)
        self._jump_pending = number
        self.state = "Searching"

    def _update_scout_strip(self, st: dict[str, Any]) -> None:
        if not self.is_scout or not self.setup or self.state != "Searching":
            return
        seq = st.get("mission_seq")
        if seq is None:
            return
        idx_map = self.setup["strip_wp_index"][self.drone_id]
        active = next((int(k) for k, v in idx_map.items() if v <= seq < v + 2), None)
        if self._jump_pending is not None:
            if active != self._jump_pending:
                return
            self._jump_pending = None
        prev = self.logic.current_strip
        if prev is not None and active != prev:
            self.radio.queue(self.logic.finish_strip(prev))
            nxt = self.logic.next_strip()
            if nxt is None:
                self._wait()
            else:
                self._jump(nxt)
        elif active is not None:
            if active == prev or active in self.logic.strips:  # a new list starts where this strip ends
                self.logic.current_strip = active
            elif self.logic.strips:
                self._jump(self.logic.next_strip())
            else:
                self._wait()

    def _takeoff(self, st):
        if st["armed"] is False:
            if self._climbing or time.monotonic() - self._arm_at >= 4:
                if not self._climbing and self._arm_attempts < 2 and not self._ready_reason():
                    self._arm()
                else:
                    self.state, self.error = "Locked", "did not arm"
            return
        if st["armed"] is not True:
            return
        if not self._climbing:
            self._climbing = True
            if not self.is_scout:
                self.pixhawk.take_off(self._active_cfg()["height_m"])
        if (st["height"] or 0) >= self._active_cfg()["height_m"] - 1.5:
            self.state = "Searching" if self.is_scout else "Flying"

    def _return_check(self, st, now, utc):
        if self.state in ("Returning", "Landing") or not self.setup:
            return
        wx, wy = self.setup["waiting"][self.drone_id]
        cfg = self._active_cfg()
        home_s = math.hypot(st["x"] - wx, st["y"] - wy) / cfg["speed_mps"] if st["x"] is not None else 0.0
        m = self.mission_cfg
        lost = now - self._boot_at >= m["link_lost_s"] and watch_gcs(self.radio.links, now, m["link_lost_s"])
        wait_s = m["wait_allowance_s"] if self.is_scout else m["x8_wait_allowance_s"]
        low = early_return(st["battery"], m["battery_low_pct"], cfg["battery_pct_per_min"], home_s, wait_s, 30)
        if not (lost or low):
            return
        if self._deliver:
            self._return_pending = True
            return
        if self.state != "WaitingToLand":
            self._wait(locked=low)
        elif (
            lost
            and st["x"] is not None
            and home_s * cfg["speed_mps"] <= 10
            and utc is not None
            and my_minute(self.drone_id, utc, m["landing_slot_s"])
        ):
            self.pixhawk.return_home()
            self.state = "Returning"

    def step(self, now_mono: float, now_utc: float | None) -> None:
        if self._boot_at is None:
            self._boot_at = now_mono
        self.pixhawk.send_heartbeat()
        self.radio.poll_lora()
        st = self.pixhawk.snapshot()
        if self._last_health is not None and now_mono - self._last_health > 2:
            self.health.update(camera=False, vision=False)
        if self.pixhawk.pilot_has_control():
            self._deliver = None
            self._return_locked = True
            self.state = "Starting"
            self._drain_vision(now_mono, video_only=True)
            return
        if not self.pixhawk.hears_pixhawk():
            # Keep video current without acting on detections against a stale pose.
            self._drain_vision(now_mono, video_only=True)
            return
        if st["armed"] and st["mode"] in ("RTL", "LAND", "SMART_RTL") and self.state != "Landing":
            self.state = "Returning"
            self._deliver = None
        if self.state == "Starting":
            self.state = self.find_state()
        if self.state == "TakingOff":
            self._takeoff(st)
        elif st["armed"] is False and self.state != "Locked":
            self._deliver = None
            self._return_pending = self._return_locked = self._emergency = False
            self.state = "Ready" if self._ready_reason() is None else "NotReady"
        if st["armed"] is True:
            self._return_check(st, now_mono, now_utc)
        self._drain_vision(now_mono)
        if st["armed"] is True:
            self._update_scout_strip(st)
            self._update_carrier(st, now_mono)
        job = self._active_vision_job()
        if self._vision_jobs is not None and (
            job != self._last_job or now_mono - self._last_job_sent >= JOB_REPEAT_S
        ):
            self._last_job_sent = now_mono
            self._last_job = job
            self._vision_jobs.put(job)

    async def _poll_radio(self):
        while True:
            self.radio.poll_lora()
            await asyncio.sleep(0.01)

    async def run(self, gcs_host: str, gcs_port: int = 8000) -> None:
        self.pixhawk.start()
        self._check_vision(time.monotonic())
        stop = asyncio.Event()
        control_url = f"ws://{gcs_host}:{gcs_port}/ws/control/{self.drone_id}"
        media_url = f"ws://{gcs_host}:{gcs_port}/ws/media/{self.drone_id}"
        tasks = [
            asyncio.create_task(self._poll_radio()),
            asyncio.create_task(self.radio.run_wifi(control_url, stop)),
            asyncio.create_task(run_wifi_sender(media_url, self.media, stop)),
        ]
        try:
            while True:
                now_mono = time.monotonic()
                self._check_vision(now_mono)
                self.step(now_mono, self.pixhawk.gps_time())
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
            self._drop_vision_queues()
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
        args.drone,
        drone_cfg,
        mission_cfg,
        args.folder,
        px,
        lora=lora,
        model_path=args.model,
        camera_source=cam_src,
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
