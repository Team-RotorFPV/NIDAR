"""Person detection (YOLO26 with Ultralytics, .pt or ncnn) and two-frame confirmation tracker."""

from __future__ import annotations

import math
from typing import Any, Callable

PERSON_CLASS_ID = 0


def load_detector(model_path: str) -> Any:
    from ultralytics import YOLO

    return YOLO(model_path)


def find_people(
    image: Any,
    model: Any,
    min_confidence: float = 0.25,
    imgsz: tuple[int, int] | None = None,
) -> list[dict[str, Any]]:
    """Run `model` on `image` and return people as {px, py, box, confidence} in original image pixels. `imgsz` is (height, width)."""
    kwargs: dict[str, Any] = {"classes": [PERSON_CLASS_ID], "conf": min_confidence, "verbose": False}
    if imgsz is not None:
        kwargs["imgsz"] = imgsz
    results = model.predict(image, **kwargs)
    out: list[dict[str, Any]] = []
    for res in results:
        boxes = getattr(res, "boxes", None)
        if boxes is None or len(boxes) == 0:
            continue
        xyxy = boxes.xyxy.tolist()
        confs = boxes.conf.tolist()
        clss = boxes.cls.tolist()
        for (x1, y1, x2, y2), conf, cls_id in zip(xyxy, confs, clss, strict=True):
            if int(cls_id) != PERSON_CLASS_ID or float(conf) < min_confidence:
                continue
            out.append({
                "box": [float(x1), float(y1), float(x2), float(y2)],
                "px": (float(x1) + float(x2)) / 2.0,
                "py": (float(y1) + float(y2)) / 2.0,
                "confidence": float(conf),
            })
    return out


class SeenTwice:
    """Matches detections across frames in ground coordinates and confirms each person after 2 sightings."""

    def __init__(self, match_m: float = 4.0, max_tracks: int = 100, ttl_s: float = 15.0) -> None:
        self.match_m = float(match_m)
        self.max_tracks = int(max_tracks)
        self.ttl_s = float(ttl_s)
        self._tracks: list[dict[str, Any]] = []
        self._next_id = 1

    def update(
        self,
        detections: list[dict[str, Any]],
        ts: float,
        to_ground: Callable[[float, float], tuple[float, float]] | None = None,
    ) -> list[dict[str, Any]]:
        """Return tracks that just reached >= 2 sightings or improved closeness to image centre."""
        self._tracks = [t for t in self._tracks if ts - t["last_ts"] <= self.ttl_s]
        events: list[dict[str, Any]] = []

        for det in detections:
            gx, gy = to_ground(det["px"], det["py"]) if to_ground else (det["px"], det["py"])
            best_i, best_d = None, self.match_m
            for i, tr in enumerate(self._tracks):
                if tr["last_ts"] >= ts:
                    continue
                d = math.hypot(gx - tr["gx"], gy - tr["gy"])
                if d <= best_d:
                    best_i, best_d = i, d
            if best_i is None:
                self._tracks.append({
                    "gx": gx, "gy": gy, "hits": 1, "last_ts": ts,
                    "confirmed": False, "best_dist": det.get("center_dist", math.inf), "det": det,
                    "track_id": self._next_id,
                })
                self._next_id += 1
                if len(self._tracks) > self.max_tracks:
                    self._tracks.pop(0)
                continue
            tr = self._tracks[best_i]
            tr.update(gx=gx, gy=gy, last_ts=ts, hits=tr["hits"] + 1)
            cd = det.get("center_dist", math.inf)
            if not tr["confirmed"] and tr["hits"] >= 2:
                tr["confirmed"] = True
                tr["best_dist"] = cd
                tr["det"] = det
                events.append({"kind": "new", "track": tr["track_id"], "det": det})
            elif tr["confirmed"] and cd + 5.0 < tr["best_dist"]:
                tr["best_dist"] = cd
                tr["det"] = det
                events.append({"kind": "better", "track": tr["track_id"], "det": det})
        return events
