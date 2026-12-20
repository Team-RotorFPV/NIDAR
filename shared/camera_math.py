"""Where a point in a straight-down camera image is on the ground. Used by the GCS and the X8."""

from __future__ import annotations

import math
from typing import Any


def pixel_to_metres(
    x: float,
    y: float,
    height: float,
    tilt: tuple[float, float],
    camera: dict[str, Any],
) -> tuple[float, float]:
    """Metres (right, ahead) of the drone for image point (x, y), assuming flat ground.

    x grows to the right and y downwards, and the top of the image points ahead.
    camera is the part of the drone's settings with width, height and focal_px.
    tilt is (roll, pitch) in degrees, with ArduPilot signs: right side down and nose up are positive.
    Raises ValueError for anything that cannot be a real measurement.
    """
    if not all(math.isfinite(v) for v in (x, y, height, *tilt)):
        raise ValueError("Image point, height and tilt must be finite numbers")
    if not (0 <= x < camera["width"] and 0 <= y < camera["height"]):
        raise ValueError(f"Point ({x}, {y}) is outside the {camera['width']} x {camera['height']} image")
    if height <= 0:
        raise ValueError(f"Height must be above 0, got {height}")
    right = (x - camera["width"] / 2) / camera["focal_px"]
    ahead = (camera["height"] / 2 - y) / camera["focal_px"]
    roll, pitch = math.radians(tilt[0]), math.radians(tilt[1])

    # Turn the camera ray (ahead, right, down = 1) by roll, then by pitch
    level_right = right * math.cos(roll) - math.sin(roll)
    down = right * math.sin(roll) + math.cos(roll)
    level_ahead = ahead * math.cos(pitch) + down * math.sin(pitch)
    down = down * math.cos(pitch) - ahead * math.sin(pitch)
    if down <= 0:
        raise ValueError("This point of the image is above the horizon")
    return height * level_right / down, height * level_ahead / down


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
