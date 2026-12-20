"""Works out where a person in a scout's report is."""

from __future__ import annotations

import math
from typing import Any

from shared.camera_math import report_position as report_position


def sighting_weight(report: dict[str, Any], camera: dict[str, Any]) -> float:
    """1 in the middle of the image, 0.1 in a corner."""
    half = math.hypot(camera["width"] / 2, camera["height"] / 2)
    off = math.hypot(report["px"] - camera["width"] / 2, report["py"] - camera["height"] / 2)
    return 1 - 0.9 * min(off / half, 1.0)
