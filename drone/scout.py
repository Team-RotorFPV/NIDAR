"""Scout drone logic: strip list execution, coverage tracking, and persistent survivor IDs."""

from __future__ import annotations

import math
from typing import Any, Callable

MAX_TILT_DEG = 15.0


def is_turning(pose: dict[str, Any]) -> bool:
    """True when tilted past 15 deg so image geotags are skipped."""
    return abs(float(pose.get("roll", 0.0))) > MAX_TILT_DEG or abs(float(pose.get("pitch", 0.0))) > MAX_TILT_DEG


class ScoutLogic:
    """Tracks the scout's assigned strip list, coverage, and survivor counter."""

    def __init__(
        self,
        drone_id: str,
        *,
        saved: dict[str, Any] | None = None,
        save_cb: Callable[[], None] | None = None,
    ) -> None:
        self.drone_id = str(drone_id)
        self._save_cb = save_cb or (lambda: None)
        s = saved or {}
        self.plan_number: int | None = s.get("plan_number")
        self.strips: list[int] = list(s.get("strips", []))
        self.strips_done: set[int] = set(s.get("strips_done", []))
        self.counter: int = int(s.get("counter", 0))
        self.current_strip: int | None = None
        self._seen_slices: dict[int, set[int]] = {}
        self._track_ids: dict[int, str] = {}

    def dump(self) -> dict[str, Any]:
        return {
            "plan_number": self.plan_number,
            "strips": list(self.strips),
            "strips_done": sorted(self.strips_done),
            "counter": self.counter,
        }

    def set_strip_list(self, strips: list[int], plan_number: int) -> bool:
        """Accept a newer strip list and persist it. Ignores older/duplicate plan numbers."""
        if self.plan_number is not None and plan_number <= self.plan_number:
            return False
        self.plan_number = int(plan_number)
        self.strips = [int(n) for n in strips]
        for n in self.strips:
            if n != self.current_strip:
                self._seen_slices.pop(n, None)
        self.strips_done.difference_update(self.strips)
        self._save_cb()
        return True

    def record_frame_on_strip(self, strip_no: int, progress: float) -> None:
        """Mark one 10% slice along `strip_no` as seen (progress in [0, 1])."""
        if not 0.0 <= progress <= 1.0:
            return
        bucket = min(9, int(progress * 10))
        self._seen_slices.setdefault(strip_no, set()).add(bucket)

    def strip_was_covered(self, strip_no: int) -> tuple[bool, int]:
        """Return (covered, percent) for `strip_no` (covered if >= 80% of strip slices seen)."""
        pct = len(self._seen_slices.get(strip_no, ())) * 10
        return pct >= 80, pct

    def finish_strip(self, strip_no: int) -> dict[str, Any]:
        """Mark a strip done, advance the list, and build the strip_result message."""
        covered, pct = self.strip_was_covered(strip_no)
        if covered:
            self.strips_done.add(strip_no)
        self._seen_slices.pop(strip_no, None)
        self.strips = [n for n in self.strips if n != strip_no]
        if self.current_strip == strip_no:
            self.current_strip = None
        self._save_cb()
        return {"type": "strip_result", "strip": strip_no, "covered": covered, "percent": pct}

    def next_strip(self) -> int | None:
        return self.strips[0] if self.strips else None

    def report_person(
        self,
        track: int,
        det: dict[str, Any],
        pose: dict[str, Any],
        ts: float,
        *,
        is_better: bool = False,
    ) -> dict[str, Any] | None:
        """Build a `person` message. Allocates a persistent ID on first report, reuses it on improve_report."""
        if is_turning(pose):
            return None
        sid = self._track_ids.get(track)
        if sid is None:
            if is_better:
                return None
            self.counter += 1
            sid = f"{self.drone_id}-{self.counter:02d}"
            self._track_ids[track] = sid
            self._save_cb()
        elif not is_better:
            return None
        return {
            "type": "person",
            "id": sid,
            "time": float(ts),
            "confidence": float(det["confidence"]),
            "x": float(pose["x"]),
            "y": float(pose["y"]),
            "height": float(pose["height"]),
            "heading": float(pose["heading"]),
            "roll": float(pose["roll"]),
            "pitch": float(pose["pitch"]),
            "px": float(det["px"]),
            "py": float(det["py"]),
        }

    def full_state(self) -> dict[str, Any]:
        return {
            "type": "full_state",
            "plan_number": self.plan_number,
            "strips_done": sorted(self.strips_done),
        }

    def strip_progress(
        self,
        x: float,
        y: float,
        strip_info: dict[str, Any],
        strip_spacing_m: float = 19.0,
    ) -> float | None:
        """Fraction along `strip_info` in [0, 1], or None past its ends or half `strip_spacing_m` aside."""
        sx, sy = strip_info["start"]
        ex, ey = strip_info["end"]
        dx, dy = ex - sx, ey - sy
        length = math.hypot(dx, dy)
        if length <= 0:
            return None
        # Divide by dx*dx + dy*dy so exact end points yield 1.0 without hypot rounding overshoot.
        proj = ((x - sx) * dx + (y - sy) * dy) / (dx * dx + dy * dy)
        if not 0.0 <= proj <= 1.0:
            return None
        side = abs((x - sx) * dy - (y - sy) * dx) / length
        if side > strip_spacing_m / 2:
            return None
        return proj
