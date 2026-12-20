"""X8 carrier logic: target queue, kit tracking, already-served guard, and drop persistence."""

from __future__ import annotations

import math
from typing import Any, Callable

from shared.camera_math import pixel_to_metres

DELIVERY_STAGES = ((20.0, 1.5), (10.0, 0.7), (3.5, 0.3))
SIDE_STEP_M = 0.5
SERVED_RADIUS_M = 2.0
MAX_CENTER_TRIES = 5


class CarrierLogic:
    """Manages the X8's target list, served spots, and drop-in-progress recovery."""

    def __init__(
        self,
        kit_release: Any,
        *,
        saved: dict[str, Any] | None = None,
        save_cb: Callable[[], None] | None = None,
    ) -> None:
        self.release = kit_release
        self._save_cb = save_cb or (lambda: None)
        s = saved or {}
        self.list_number: int | None = s.get("list_number")
        self.targets: list[dict[str, Any]] = list(s.get("targets", []))
        self.served: list[dict[str, Any]] = list(s.get("served", []))
        self.drop_in_progress: str | None = s.get("drop_in_progress")
        self.extra_count: int = int(s.get("extra_count", 0))
        if "kits" in s:
            self.release.kits = int(s["kits"])

    def dump(self) -> dict[str, Any]:
        return {
            "list_number": self.list_number,
            "targets": list(self.targets),
            "served": list(self.served),
            "drop_in_progress": self.drop_in_progress,
            "extra_count": self.extra_count,
            "kits": self.release.kits,
        }

    def set_targets(self, targets: list[dict[str, Any]], list_number: int) -> bool:
        """Accept a newer target list only; ignore older/duplicate numbers."""
        if self.list_number is not None and list_number <= self.list_number:
            return False
        self.list_number = int(list_number)
        self.targets = [dict(t) for t in targets]
        self._save_cb()
        return True

    def set_kits(self, count: int) -> None:
        """Reload resets kit count; never silently increase mid-flight without GCS kits message."""
        self.release.kits = max(0, int(count))
        self._save_cb()

    def current_target(self) -> dict[str, Any] | None:
        return self.targets[0] if self.targets else None

    def already_served(self, x: float, y: float, radius_m: float = SERVED_RADIUS_M) -> bool:
        return any(math.hypot(x - p["x"], y - p["y"]) <= radius_m for p in self.served)

    def mark_drop_started(self, survivor_id: str) -> None:
        """Persist 'about to drop' before actuating so a reboot never drops a second kit."""
        self.drop_in_progress = survivor_id
        self._save_cb()

    def finish_delivery(self, survivor_id: str, result: str, x: float, y: float) -> dict[str, Any]:
        """Record delivery result, clear target from queue, persist, and build `delivery` message."""
        if result == "delivered":
            self.served.append({"survivor": survivor_id, "x": float(x), "y": float(y)})
        if self.drop_in_progress == survivor_id:
            self.drop_in_progress = None
        self.targets = [t for t in self.targets if t["id"] != survivor_id]
        self._save_cb()
        return {
            "type": "delivery",
            "survivor": survivor_id,
            "result": result,
            "x": float(x),
            "y": float(y),
            "kits_left": self.release.kits,
        }

    def execute_drop(self, survivor_id: str, x: float, y: float) -> dict[str, Any]:
        """Save drop_in_progress, actuate release once, and emit `delivery`."""
        if self.already_served(x, y):
            return self.finish_delivery(survivor_id, "already_delivered", x, y)
        self.mark_drop_started(survivor_id)
        ok = self.release.drop_kit()
        result = "delivered" if ok else "release_failed"
        return self.finish_delivery(survivor_id, result, x, y)

    def centre_offset(
        self,
        det: dict[str, Any],
        height_m: float,
        roll_deg: float,
        pitch_deg: float,
        camera: dict[str, Any],
    ) -> tuple[float, float]:
        """Horizontal (right, ahead) metres from drone to detected person."""
        return pixel_to_metres(det["px"], det["py"], height_m, (roll_deg, pitch_deg), camera)

    def report_extra_person(self, x: float, y: float) -> dict[str, Any]:
        self.extra_count += 1
        self._save_cb()
        return {"type": "extra_person", "count": self.extra_count, "x": float(x), "y": float(y)}

    def full_state(self) -> dict[str, Any]:
        return {
            "type": "full_state",
            "list_number": self.list_number,
            "kits": self.release.kits,
            "drop_in_progress": self.drop_in_progress,
            "served": list(self.served),
        }
