"""Visual landing guidance using saved takeoff reference images and ORB feature matching."""

from __future__ import annotations

import math
from typing import Any

import cv2
import numpy as np

MIN_MATCHES = 12
MIN_INLIER_RATIO = 0.5
STOP_GUIDE_M = 1.0
MAX_GUIDE_M = 15.0
MY_MINUTE_WINDOW_S = 10.0


def my_minute(drone_id: str, now_s: float, slot_s: float = 60.0, count: int = 3) -> bool:
    """True in the first 10 s of this drone's lost-link landing minute by GPS time."""
    idx = (int(drone_id) - 1) % count
    period = slot_s * count
    offset = now_s % period
    start = idx * slot_s
    return start <= offset < start + MY_MINUTE_WINDOW_S


def _to_gray(img: Any) -> np.ndarray:
    if img.ndim == 2:
        return img
    return cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)


def compare(
    live: Any,
    saved: Any,
    *,
    min_matches: int = MIN_MATCHES,
    min_inliers: float = MIN_INLIER_RATIO,
) -> dict[str, Any]:
    """Estimate pixel shift (dx, dy) from `live` to `saved` using ORB + RANSAC partial affine.

    Returns {"ok": bool, "dx_px": float, "dy_px": float, "confidence": float, "matches": int}.
    """
    orb = cv2.ORB_create(nfeatures=500)
    kp1, des1 = orb.detectAndCompute(_to_gray(live), None)
    kp2, des2 = orb.detectAndCompute(_to_gray(saved), None)
    if des1 is None or des2 is None or len(kp1) < min_matches or len(kp2) < min_matches:
        return {"ok": False, "dx_px": 0.0, "dy_px": 0.0, "confidence": 0.0, "matches": 0}

    matcher = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)
    matches = sorted(matcher.match(des1, des2), key=lambda m: m.distance)[:80]
    if len(matches) < min_matches:
        return {"ok": False, "dx_px": 0.0, "dy_px": 0.0, "confidence": 0.0, "matches": len(matches)}

    src = np.float32([kp2[m.trainIdx].pt for m in matches])  # saved -> live: locates saved pad centre in live frame
    dst = np.float32([kp1[m.queryIdx].pt for m in matches])
    mat, inliers = cv2.estimateAffinePartial2D(src, dst, method=cv2.RANSAC, ransacReprojThreshold=4.0)
    if mat is None or inliers is None:
        return {"ok": False, "dx_px": 0.0, "dy_px": 0.0, "confidence": 0.0, "matches": len(matches)}

    inlier_count = int(inliers.sum())
    ratio = inlier_count / len(matches)
    if inlier_count < min_matches or ratio < min_inliers:
        return {"ok": False, "dx_px": 0.0, "dy_px": 0.0, "confidence": ratio, "matches": inlier_count}

    h, w = live.shape[:2]
    cx, cy = w / 2.0, h / 2.0
    tx = float(mat[0, 0] * cx + mat[0, 1] * cy + mat[0, 2] - cx)
    ty = float(mat[1, 0] * cx + mat[1, 1] * cy + mat[1, 2] - cy)
    if not (math.isfinite(tx) and math.isfinite(ty)):
        return {"ok": False, "dx_px": 0.0, "dy_px": 0.0, "confidence": 0.0, "matches": 0}
    return {"ok": True, "dx_px": tx, "dy_px": ty, "confidence": ratio, "matches": inlier_count}


class TakeoffGallery:
    """Stores takeoff reference pictures by height and links climb drift back to pad centre."""

    def __init__(self, step_m: float = 2.0) -> None:
        self.step_m = float(step_m)
        self.entries: list[dict[str, Any]] = []  # {height_m, image, offset_px: [dx, dy]}

    def clear(self) -> None:
        self.entries.clear()

    def save_takeoff_pictures(self, height_m: float, image: Any) -> bool:
        """Save one reference frame per `step_m` altitude band while climbing."""
        if height_m < STOP_GUIDE_M or height_m > MAX_GUIDE_M:
            return False
        if self.entries and abs(height_m - self.entries[-1]["height_m"]) < self.step_m:
            return False
        self.entries.append({"height_m": float(height_m), "image": image.copy(), "offset_px": [0.0, 0.0]})
        return True

    def link_takeoff_pictures(self) -> None:
        """Chain each higher frame back to the lowest frame so drift during climb is tracked."""
        if len(self.entries) < 2:
            return
        acc_x, acc_y = 0.0, 0.0
        for prev, cur in zip(self.entries, self.entries[1:]):
            res = compare(cur["image"], prev["image"])
            if res["ok"]:
                acc_x += res["dx_px"]
                acc_y += res["dy_px"]
            cur["offset_px"] = [acc_x, acc_y]

    def pick_picture(self, height_m: float) -> dict[str, Any] | None:
        if not self.entries:
            return None
        return min(self.entries, key=lambda e: abs(e["height_m"] - height_m))


def guide_landing(
    live: Any,
    height_m: float,
    gallery: TakeoffGallery,
    camera: dict[str, Any],
    pixhawk: Any,
) -> bool:
    """Compute pad offset from nearest takeoff frame and send LANDING_TARGET while 1 m < height <= 15 m."""
    if not (STOP_GUIDE_M < height_m <= MAX_GUIDE_M):
        return False
    ref = gallery.pick_picture(height_m)
    if ref is None:
        return False
    res = compare(live, ref["image"])
    if not res["ok"]:
        return False
    dx_px = res["dx_px"] + ref["offset_px"][0]
    dy_px = res["dy_px"] + ref["offset_px"][1]
    focal = float(camera["focal_px"])
    angle_x = math.atan2(dx_px, focal)
    angle_y = math.atan2(dy_px, focal)
    pixhawk.send_landing_target(angle_x, angle_y, height_m)
    return True
