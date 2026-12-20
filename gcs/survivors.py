"""The survivor list: positions, how sure we are, and where the kit is (DIAGRAMS.md 2.6)."""

from __future__ import annotations

from typing import Any, Sequence

from gcs.geotag import report_position, sighting_weight
from gcs.mission_state import PAD, MissionState
from shared.geo import distance, is_inside


OPEN_JOBS = ("Open", "Queued", "Active")


def load_model(file: str) -> Any:
    """The bigger detection model. Runs in its own process, see check_image()."""
    from ultralytics import YOLO

    return YOLO(file)


def check_image(image: Any, model: Any, min_confidence: float) -> dict[str, Any]:
    """Run the bigger model on one picture (a path or an array). Class 0 is a person.

    Raises if the picture cannot be read. That is not the same as seeing nobody.
    """
    if isinstance(image, (str, bytes)) or hasattr(image, "__fspath__"):
        import cv2

        pixels = cv2.imread(str(image))
        if pixels is None:
            raise ValueError(f"Cannot read picture {image}")
        image = pixels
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

    def set_status(self, sid: str, status: str) -> None:
        self.state.update({"survivors": {sid: {"status": status}}})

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

        sighting = {
            "x": position[0], "y": position[1], "weight": sighting_weight(report, camera),
            "confidence": report["confidence"], "images": [[report["drone"], report["time"]]],
        }
        known = next((s for s in self.all.values() if report["id"] in s["sightings"]), None)
        if known is None:
            known = self.find_match(position, report)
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

    def find_match(self, position: Sequence[float], report: dict[str, Any]) -> dict[str, Any] | None:
        """Nearest known survivor within 5 m. Two people in the same image are never the same survivor."""
        image = [report["drone"], report["time"]]
        near = [
            (distance(position, [s["x"], s["y"]]), s["id"])
            for s in self.all.values()
            if not any(image in seen["images"] for seen in s["sightings"].values())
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

    def add_picture(self, report_id: str, path: str, image_time: float, now: float) -> None:
        """A picture arrived. It can be earlier than its report."""
        old = self.state["images"].get(report_id, {"paths": [], "person": None, "seen_at": None})
        self.state.update({"images": {report_id: {
            **old, "paths": old["paths"] + [path], "time": image_time, "arrived_at": now,
        }}})

    def add_result(self, report_id: str, person: bool, image_time: float, now: float) -> None:
        """The bigger model's answer for a picture taken at image_time."""
        old = self.state["images"].get(report_id, {"paths": [], "arrived_at": now, "seen_at": None, "person": None})
        seen_at = max(old["seen_at"] or image_time, image_time) if person else old["seen_at"]
        self.state.update({"images": {report_id: {**old, "person": person or bool(old["person"]), "seen_at": seen_at}}})
        for sid, s in self.all.items():
            if report_id in s["sightings"]:
                self._judge(sid, now)

    def run(self, now: float) -> None:
        for sid, s in self.all.items():
            if s["status"] == "New":
                self._judge(sid, now)

    def _judge(self, sid: str, now: float) -> None:
        """Set New, Confirmed or Doubtful from the pictures of all its reports."""
        s = self.all[sid]
        pictures = [self.state["images"][r] for r in s["sightings"] if r in self.state["images"]]
        answers = [p["person"] for p in pictures if p["person"] is not None]
        if any(answers):
            status = "Confirmed"
        elif answers:
            status = "Doubtful"
        elif pictures:
            late = now - min(p["arrived_at"] for p in pictures) >= self.state.settings["model_wait_s"]
            status = "Confirmed" if late else s["status"]
        else:
            status = "Confirmed" if now - s["created_at"] >= self.state.settings["picture_wait_s"] else s["status"]

        # A late picture counts only until the X8 is on its way
        if status == "Doubtful" and s["job"] not in ("Open", "Queued", "NotFound"):
            status = s["status"]
        if status != s["status"]:
            self.set_status(sid, status)
            self.state.note(now, f"Survivor {sid} is {status}")
        if s["job"] == "NotFound" and any((p["seen_at"] or 0) > s["not_found_at"] for p in pictures):
            self.set_job(sid, "Open")
            self.state.note(now, f"Survivor {sid} was seen again")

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
                self.set_status(i, "Confirmed")
                self.set_final_position(i, position)
                return i
        self._create(sid, position, now, "Confirmed", report["drone"])
        self.state.update({"survivors": {sid: {"exact": True}}})
        self.state.note(now, f"Survivor {sid} found by the X8")
        return sid

    def set_final_position(self, sid: str, position: Sequence[float]) -> None:
        """Use the X8's own position once it was centred over the person."""
        self.state.update({"survivors": {sid: {"x": position[0], "y": position[1], "exact": True}}})

    def drop_point(self, survivor: dict[str, Any]) -> list[float]:
        """Where the X8 goes: the person, or the nearest point inside the fence."""
        return self.state.nearest_inside([survivor["x"], survivor["y"]])
