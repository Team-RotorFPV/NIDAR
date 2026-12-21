"""The survivor list: positions, how sure we are, and where the kit is (DIAGRAMS.md 2.6)."""

from __future__ import annotations

import math
from typing import Any, Sequence

from gcs.geotag import report_position, sighting_weight
from gcs.mission_state import PAD, MissionState
from shared.geo import distance, is_inside


OPEN_JOBS = ("Open", "Queued", "Active")
REPORT_TIME_MATCH_S = 0.01  # packets round capture timestamps to milliseconds
CROP_HALF_PX = 160
YOLO_MATCH_MARGIN_PX = 1.0  # covers round(px), round(py) in packed person messages
MAX_FULL_FRAME_BOX_FRAC = 0.25
MAX_CROP_BOX_FRAC = 0.65


def _is_number(value: Any) -> bool:
    return not isinstance(value, bool) and isinstance(value, (int, float)) and math.isfinite(value)


def _valid_box(box: Any) -> list[float] | None:
    if not isinstance(box, (list, tuple)) or len(box) != 4 or not all(_is_number(v) for v in box):
        return None
    x1, y1, x2, y2 = (float(v) for v in box)
    if x2 <= x1 or y2 <= y1:
        return None
    return [x1, y1, x2, y2]


def _box_matches_target(
    box: Any,
    px: float,
    py: float,
    bounds_w: float,
    bounds_h: float,
    *,
    margin_px: float,
    max_area_frac: float,
    offset_xy: tuple[float, float] = (0.0, 0.0),
) -> list[float] | None:
    """Return full-image [x1, y1, x2, y2] if `box` is valid, not oversized, and overlaps (px, py)."""
    parsed = _valid_box(box)
    if parsed is None:
        return None
    ox, oy = offset_xy
    x1 = max(0.0, min(bounds_w, parsed[0] - ox))
    y1 = max(0.0, min(bounds_h, parsed[1] - oy))
    x2 = max(0.0, min(bounds_w, parsed[2] - ox))
    y2 = max(0.0, min(bounds_h, parsed[3] - oy))
    if x2 <= x1 or y2 <= y1:
        return None
    if bounds_w >= 200 and bounds_h >= 200 and (x2 - x1) * (y2 - y1) > bounds_w * bounds_h * max_area_frac:
        return None
    full = [x1 + ox, y1 + oy, x2 + ox, y2 + oy]
    if not (full[0] - margin_px <= px <= full[2] + margin_px and full[1] - margin_px <= py <= full[3] + margin_px):
        return None
    return full


def _crop_around(image: Any, px: float, py: float, half_px: int = CROP_HALF_PX) -> tuple[Any, int, int]:
    h, w = image.shape[:2]
    cx, cy = round(px), round(py)
    x1, x2 = max(0, cx - half_px), min(w, cx + half_px)
    y1, y2 = max(0, cy - half_px), min(h, cy + half_px)
    return image[y1:y2, x1:x2], x1, y1


def _to_rows(value: Any) -> list[Any]:
    return value.tolist() if hasattr(value, "tolist") else list(value)


def load_model(file: str) -> Any:
    """The laptop's picture model. Runs in its own process, see check_image().

    A .pt file is the bigger YOLO model. Any other name is a vision language model in Ollama, such as
    qwen3.6:35b-a3b, which answers the same question.
    """
    if str(file).lower().endswith(".pt"):
        from ultralytics import YOLO

        return YOLO(file)
    from gcs.qwen_model import QwenModel

    return QwenModel(str(file))


def check_image(
    image: Any,
    model: Any,
    min_confidence: float,
    target: tuple[float, float] | list[float] | None = None,
) -> dict[str, Any]:
    """Run the bigger model on one picture (a path or an array). Class 0 is a person.

    When `target=(px, py)` is provided:
    - models exposing `check_target` receive the full image with original (px, py)
    - legacy `check` models receive a clamped local crop and returned boxes must overlap (px, py)
    - YOLO runs on the full image and only boxes overlapping (px, py) count

    Raises if the picture cannot be read or target is invalid. That is not the same as seeing nobody.
    """
    if isinstance(image, (str, bytes)) or hasattr(image, "__fspath__"):
        import cv2

        pixels = cv2.imread(str(image))
        if pixels is None:
            raise ValueError(f"Cannot read picture {image}")
        image = pixels
    if target is not None:
        if not isinstance(target, (tuple, list)) or len(target) != 2 or not all(_is_number(v) for v in target):
            raise ValueError(f"Invalid target pixel: {target!r}")
        px, py = float(target[0]), float(target[1])
        h, w = image.shape[:2]
        if not (0 <= px < w and 0 <= py < h):
            raise ValueError(f"Target pixel ({px}, {py}) outside {w}x{h} image")
        if hasattr(model, "check_target"):
            return model.check_target(image, px, py, min_confidence)
        if hasattr(model, "check"):  # legacy Qwen-style interface without check_target
            crop, x1, y1 = _crop_around(image, px, py, CROP_HALF_PX)
            ch, cw = crop.shape[:2]
            result = model.check(crop, min_confidence)
            matched = []
            for box in result.get("boxes") or []:
                shifted = [box[0] + x1, box[1] + y1, box[2] + x1, box[3] + y1] if isinstance(box, (list, tuple)) and len(box) == 4 and all(_is_number(v) for v in box) else box
                hit = _box_matches_target(
                    shifted, px, py, float(cw), float(ch),
                    margin_px=YOLO_MATCH_MARGIN_PX, max_area_frac=MAX_CROP_BOX_FRAC,
                    offset_xy=(float(x1), float(y1)),
                )
                if hit is not None:
                    matched.append(hit)
            person = bool(result.get("person")) and bool(matched)
            return {
                "person": person,
                "confidence": float(result.get("confidence", 0.0)) if person else 0.0,
                "boxes": matched,
            }
        boxes = model.predict(image, classes=[0], conf=min_confidence, verbose=False)[0].boxes
        confs = _to_rows(boxes.conf)
        xyxy = _to_rows(boxes.xyxy)
        if len(xyxy) != len(confs):
            raise ValueError("YOLO boxes.xyxy and boxes.conf length mismatch")
        matched_boxes: list[list[float]] = []
        matched_confs: list[float] = []
        for box, conf in zip(xyxy, confs, strict=True):
            c = float(conf)
            if c < min_confidence:
                continue
            hit = _box_matches_target(
                box, px, py, float(w), float(h),
                margin_px=YOLO_MATCH_MARGIN_PX, max_area_frac=MAX_FULL_FRAME_BOX_FRAC,
            )
            if hit is not None:
                matched_boxes.append(hit)
                matched_confs.append(c)
        return {
            "person": bool(matched_confs),
            "confidence": max(matched_confs, default=0.0),
            "boxes": matched_boxes,
        }
    if hasattr(model, "check_target") and not hasattr(model, "check"):
        raise ValueError("Model requires target pixel coordinates")
    if hasattr(model, "check"):  # Qwen
        return model.check(image, min_confidence)
    boxes = model.predict(image, classes=[0], conf=min_confidence, verbose=False)[0].boxes
    confidences = [float(c) for c in boxes.conf]
    return {"person": bool(confidences), "confidence": max(confidences, default=0.0)}


class Survivors:
    def __init__(self, state: MissionState):
        self.state = state

    @property
    def all(self) -> dict[str, dict[str, Any]]:
        return self.state["survivors"]

    def open(self, status: str) -> list[dict[str, Any]]:
        """Survivors of this status that still need a kit and can be put on the X8's list."""
        return [s for s in self.all.values() if s["status"] == status and s["job"] in OPEN_JOBS]

    def delivered(self) -> int:
        return sum(s["kit"] for s in self.all.values())

    def label(self, s_or_id: dict[str, Any] | str) -> str:
        """Human-facing name: 'Node N' once confirmed, otherwise 'Survivor <id>'."""
        s = self.all.get(s_or_id) if isinstance(s_or_id, str) else s_or_id
        if s and s.get("node"):
            return f"Node {s['node']}"
        sid = s["id"] if s else str(s_or_id)
        return f"Survivor {sid}"

    def set_status(self, sid: str, status: str) -> None:
        fields = {"status": status}
        if status == "Confirmed" and not self.all[sid].get("node"):
            number = self.state.data.get("next_node", 1)
            fields["node"] = number
            self.state.update({"next_node": number + 1})
        self.state.update({"survivors": {sid: fields}})

    def set_job(self, sid: str, job: str, **fields: Any) -> None:
        self.state.update({"survivors": {sid: {"job": job, **fields}}})

    # Reports from the scouts

    def add_report(self, report: dict[str, Any], now: float) -> str | None:
        """Main entry for every detection. Returns the survivor's ID, or None if it was thrown away.

        report: id ("1-07"), drone, time, confidence, and the fields of geotag.report_position().
        """
        camera = self.state.config(report["drone"])["camera"]
        try:
            position = report_position(report, camera)
        except ValueError as problem:
            self.state.note(now, f"Report {report['id']} ignored: {problem}")
            return None
        if not self.is_possible(position):
            return None
        self._record_report_pixel(report)

        sighting = {
            "x": position[0], "y": position[1], "weight": sighting_weight(report, camera),
            "confidence": report["confidence"], "images": [[report["drone"], report["time"]]],
        }
        known = next((s for s in self.all.values() if report["id"] in s["sightings"]), None)
        if known is None:
            known = self.find_match(position, [[report["drone"], report["time"]]])
        elif (known["job"] == "Open" and not known["exact"] and not known["tries"]
              and len(known["sightings"]) == 1 and known["active_list"] is None):
            # A pass may start at the edge of the image, just outside the merge radius.
            old = known["sightings"][report["id"]]
            if sighting["weight"] > old["weight"]:
                images = old["images"] + sighting["images"]
                earlier = self.find_match(position, images, known["created_at"])
                if earlier:
                    sighting["images"] = images
                    self.state.remove_survivor(known["id"])
                    self.state.note(now, f"Joined {known['id']} to {earlier['id']} after a better position")
                    known = earlier
        if known:
            self.merge(known, report["id"], sighting)
            sid = known["id"]
        else:
            sid = self._create(report["id"], position, now, "New", report["drone"])
            self.merge(self.all[sid], report["id"], sighting)
            self.state.note(now, f"Survivor {sid} found")
        self._judge(sid, now)
        return sid

    def is_possible(self, position: Sequence[float]) -> bool:
        return is_inside([position], self.state["plan"]["boundary"]) and distance(position, PAD) > self.state.settings["near_pad_m"]

    def find_match(self, position: Sequence[float], images: list, before: float = float("inf")) -> dict[str, Any] | None:
        """Nearest known survivor within 5 m. Two people in the same image are never the same survivor."""
        near = [
            (distance(position, [s["x"], s["y"]]), s["id"])
            for s in self.all.values()
            if s["created_at"] < before and not any(
                image in seen["images"] for seen in s["sightings"].values() for image in images
            )
        ]
        best = min(near, default=None)
        return self.all[best[1]] if best and best[0] <= self.state.settings["merge_m"] else None

    def merge(self, survivor: dict[str, Any], report_id: str, sighting: dict[str, Any]) -> None:
        """Join a sighting. Each report counts once, with its best sighting, the middle of the image counts most."""
        old = survivor["sightings"].get(report_id)
        if old:
            images = old["images"] + [i for i in sighting["images"] if i not in old["images"]]
            sighting = {**(sighting if sighting["weight"] > old["weight"] else old), "images": images}
        sightings = {**survivor["sightings"], report_id: sighting}
        fields: dict[str, Any] = {
            "sightings": sightings,
            "confidence": max(s["confidence"] for s in sightings.values()),
        }
        if not survivor["exact"]:
            total = sum(s["weight"] for s in sightings.values())
            fields["x"] = sum(s["x"] * s["weight"] for s in sightings.values()) / total
            fields["y"] = sum(s["y"] * s["weight"] for s in sightings.values()) / total
        self.state.update({"survivors": {survivor["id"]: fields}})

    def _create(self, sid: str, position: Sequence[float], now: float, status: str, drone: str) -> str:
        self.state.update({"survivors": {sid: {
            "id": sid, "status": status, "job": "Open", "x": position[0], "y": position[1],
            "exact": False,  # True once the X8 measured the position
            "sightings": {}, "confidence": None, "found_by": drone, "created_at": now,
            "tries": 0, "active_list": None, "not_found_at": None, "delivered_at": None,
            "kit": False, "proofs": [],
        }}})
        return sid

    # Pictures

    @staticmethod
    def _empty_image() -> dict[str, Any]:
        return {"paths": [], "person": None, "seen_at": None, "arrived_at": None, "time": None,
                "reports": [], "pending_pics": [], "failed": False, "checked_at": None}

    def _record_report_pixel(self, report: dict[str, Any]) -> None:
        rid = report["id"]
        old = {**self._empty_image(), **self.state["images"].get(rid, {})}
        ts = float(report["time"])
        reports = list(old["reports"])
        if not any(abs(r["time"] - ts) < 0.001 for r in reports):
            reports.append({"time": ts, "px": float(report["px"]), "py": float(report["py"])})
            self.state.update({"images": {rid: {**old, "reports": reports}}})

    def match_report_pixel(self, report_id: str, image_time: float) -> tuple[float, float] | None:
        """Match `image_time` to the original report's (px, py) within milliseconds; never fall back to last report."""
        rec = self.state["images"].get(report_id)
        if not rec:
            return None
        reports = rec.get("reports") or []
        best = min(reports, key=lambda r: abs(r["time"] - image_time), default=None)
        if best is None or abs(best["time"] - image_time) > REPORT_TIME_MATCH_S:
            return None
        return float(best["px"]), float(best["py"])

    def pending_checks(self) -> list[tuple[str, str, float, tuple[float, float]]]:
        """Unchecked, non-failed pictures that already have a timestamp-matched report pixel."""
        out: list[tuple[str, str, float, tuple[float, float]]] = []
        for report_id, rec in self.state["images"].items():
            if rec.get("person") is not None or rec.get("failed"):
                continue
            items = rec.get("pending_pics")
            if items is None:
                items = [{"path": rec["paths"][-1], "time": rec["time"]}] if rec.get("paths") and rec.get("time") is not None else []
            for item in items:
                target = self.match_report_pixel(report_id, item["time"])
                if target is not None:
                    out.append((report_id, item["path"], float(item["time"]), target))
        return out

    def add_picture(self, report_id: str, path: str, image_time: float, now: float) -> None:
        """A picture arrived. It can be earlier than its report or arrive out of order."""
        old = {**self._empty_image(), **self.state["images"].get(report_id, {})}
        pending = list(old["pending_pics"])
        failed = old["failed"]
        if old["person"] is None and not any(abs(p["time"] - image_time) < 0.001 for p in pending):
            pending.append({"path": path, "time": float(image_time)})
            failed = False
        self.state.update({"images": {report_id: {
            **old, "paths": old["paths"] + [path], "time": image_time, "arrived_at": now,
            "pending_pics": pending, "failed": failed,
        }}})

    def add_result(self, report_id: str, person: bool, image_time: float, now: float) -> None:
        """The bigger model's answer for a picture taken at image_time."""
        old = {**self._empty_image(), **self.state["images"].get(report_id, {})}
        arrived_at = old["arrived_at"] if old["arrived_at"] is not None else now
        seen_at = max(old["seen_at"] or image_time, image_time) if person else old["seen_at"]
        pending = [p for p in old["pending_pics"] if abs(p["time"] - image_time) >= 0.001]
        checked_at = old["checked_at"]
        # Latest picture wins; an exact timestamp tie errs toward False.
        if checked_at is None or image_time > checked_at or (image_time == checked_at and not person):
            person_val, checked_at, failed = person, image_time, False
        else:
            person_val, failed = old["person"], old["failed"]
        self.state.update({"images": {report_id: {
            **old, "arrived_at": arrived_at, "person": person_val, "checked_at": checked_at,
            "seen_at": seen_at, "pending_pics": pending, "failed": failed,
        }}})
        for sid, s in self.all.items():
            if report_id in s["sightings"]:
                self._judge(sid, now)

    def latest_answer(self, survivor: dict[str, Any]) -> bool | None:
        """The newest picture check verdict for `survivor`; exact timestamp ties err toward False."""
        answered = [
            p for p in (self.state["images"].get(r) for r in survivor["sightings"])
            if p and p.get("person") is not None
        ]
        if not answered:
            return None
        latest = max(
            answered,
            key=lambda p: (
                p["checked_at"] if p.get("checked_at") is not None else (p.get("time") or 0.0),
                not p["person"],
            ),
        )
        return bool(latest["person"])

    def add_failure(self, report_id: str, image_time: float, now: float) -> None:
        """Mark a picture check as failed so it never auto-confirms or hangs until timeout."""
        old = {**self._empty_image(), **self.state["images"].get(report_id, {})}
        pending = [p for p in old["pending_pics"] if abs(p["time"] - image_time) >= 0.001]
        self.state.update({"images": {report_id: {
            **old, "pending_pics": pending, "failed": old["person"] is None,
        }}})
        for sid, s in self.all.items():
            if report_id in s["sightings"]:
                self._judge(sid, now)

    def run(self, now: float) -> None:
        for sid, s in self.all.items():
            if s["status"] == "New":
                self._judge(sid, now)

    def _judge(self, sid: str, now: float) -> None:
        """Set New, Confirmed or Doubtful from the pictures of all its reports.

        Missing, timed-out, or failed verification never becomes Confirmed automatically.
        """
        s = self.all[sid]
        pictures = [
            p for p in (self.state["images"].get(r) for r in s["sightings"])
            if p and (p.get("paths") or p["person"] is not None or p.get("failed"))
        ]
        verdict = self.latest_answer(s)
        model_wait = self.state.settings["model_wait_s"]
        picture_wait = self.state.settings["picture_wait_s"]
        reason = None
        if verdict is True:
            status = "Confirmed"
        elif any(
            p.get("paths") and p["person"] is None and not p.get("failed")
            and p.get("arrived_at") is not None and now - p["arrived_at"] < model_wait
            for p in pictures
        ):
            status = "New" if verdict is False and s["status"] == "Confirmed" else s["status"]
        elif verdict is False:
            reason = "latest picture showed no person" if s["status"] == "Confirmed" else None
            status = "Doubtful"
        elif pictures:
            reason = "verification failed" if any(p.get("failed") for p in pictures) else "verification timed out"
            status = "Doubtful"
        elif now - s["created_at"] >= picture_wait:
            reason = "no picture arrived"
            status = "Doubtful"
        else:
            status = s["status"]

        # A late picture counts only until the X8 is on its way
        if status != "Confirmed" and s["job"] not in ("Open", "Queued", "NotFound"):
            status = s["status"]
        if status != s["status"]:
            self.set_status(sid, status)
            suffix = f" ({reason})" if reason else ""
            self.state.note(now, f"{self.label(sid)} is {status}{suffix}")
        if s["job"] == "NotFound" and any(
            rid not in s.get("missed_reports", ()) and (self.state["images"].get(rid, {}).get("seen_at") or 0) > s["not_found_at"]
            for rid in s["sightings"]
        ):
            self.set_job(sid, "Open", tries=0, last_failure=None)
            self.state.note(now, f"{self.label(sid)} was seen again")

    # What the X8 found

    def add_extra_person(self, report: dict[str, Any], now: float) -> str | None:
        """The X8 saw someone who was not on its list. It only knows 3 targets, so compare with all."""
        sid = f"{report['drone']}-{report['number']:02d}"
        position = [report["x"], report["y"]]
        if sid in self.all or not self.is_possible(position):
            return None
        near = sorted((distance(position, [s["x"], s["y"]]), s["id"]) for s in self.all.values())
        if any(gap <= self.state.settings["served_m"] and self.all[i]["kit"] for gap, i in near):
            return None
        for gap, i in near:
            if gap <= self.state.settings["merge_m"] and self.all[i]["job"] in ("Open", "Queued"):
                if self.all[i]["status"] == "Confirmed":
                    self.set_final_position(i, position)
                else:
                    self.state.note(now, f"X8 saw {self.all[i]['id']}, keeping unverified status {self.all[i]['status']}")
                return i
        self._create(sid, position, now, "Doubtful", report["drone"])
        self.state.update({"survivors": {sid: {"exact": True}}})
        self.state.note(now, f"Survivor {sid} found by the X8 (unverified)")
        return sid

    def set_final_position(self, sid: str, position: Sequence[float]) -> None:
        """Use the X8's own position once it was centred over the person."""
        self.state.update({"survivors": {sid: {"x": position[0], "y": position[1], "exact": True}}})

    def drop_point(self, survivor: dict[str, Any]) -> list[float]:
        """Where the X8 goes: the person, or the nearest point inside the fence."""
        return self.state.nearest_inside([survivor["x"], survivor["y"]])
