"""Works out where a person in a scout's report is."""

from __future__ import annotations

import math
from typing import Any

from shared.camera_math import pixel_to_metres


def report_position(report: dict[str, Any], camera: dict[str, Any]) -> list[float]:
    """[x, y] metres from the origin. Raises ValueError if the report cannot be right.

    The report has the drone's x, y, height, heading, roll and pitch at image time,
    and the place in the image as px, py.
    """
    right, ahead = pixel_to_metres(
        report["px"], report["py"], report["height"], (report["roll"], report["pitch"]), camera
    )
    heading = math.radians(report["heading"])
    return [
        report["x"] + right * math.cos(heading) + ahead * math.sin(heading),
        report["y"] + ahead * math.cos(heading) - right * math.sin(heading),
    ]


def sighting_weight(report: dict[str, Any], camera: dict[str, Any]) -> float:
    """1 in the middle of the image, 0.1 in a corner."""
    half = math.hypot(camera["width"] / 2, camera["height"] / 2)
    off = math.hypot(report["px"] - camera["width"] / 2, report["py"] - camera["height"] / 2)
    return 1 - 0.9 * min(off / half, 1.0)
