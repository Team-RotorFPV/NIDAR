"""Render static paused Gazebo Harmonic (ogre2) PNG previews of the world.

Usage:
    ~/nidar-sim/env/bin/python -m sim.world.preview [--world sim/world/world.sdf]

Creates temporary wrapper SDFs with static camera sensors, captures one frame per
view via gz-sim headless ogre2 rendering (no flight, no aircraft, no interactive loop),
and writes PNGs into sim/world/previews/.
"""

from __future__ import annotations

import argparse
import json
import math
import subprocess
import sys
import tempfile
import threading
import xml.etree.ElementTree as ET
from pathlib import Path

import cv2
import numpy as np
from gz.msgs10.image_pb2 import Image
from gz.transport13 import Node

WORLD_DIR = Path(__file__).resolve().parent


def _look_at_rpy(eye: tuple[float, float, float], target: tuple[float, float, float]) -> tuple[float, float, float]:
    """Compute roll=0, pitch, yaw for Gazebo camera (+X forward, +Z up)."""
    dx = target[0] - eye[0]
    dy = target[1] - eye[1]
    dz = target[2] - eye[2]
    horiz = math.hypot(dx, dy)
    yaw = math.atan2(dy, dx)
    pitch = -math.atan2(dz, horiz)  # Gazebo +pitch tilts camera nose down
    return (0.0, pitch, yaw)


def _add_static_camera(
    world_el: ET.Element,
    name: str,
    eye: tuple[float, float, float],
    target: tuple[float, float, float],
    topic: str,
    fov: float = 1.05,
    width: int = 1600,
    height: int = 960,
) -> None:
    r, p, y = _look_at_rpy(eye, target)
    model = ET.SubElement(world_el, "model", name=name)
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = f"{eye[0]:.3f} {eye[1]:.3f} {eye[2]:.3f} {r:.5f} {p:.5f} {y:.5f}"
    link = ET.SubElement(model, "link", name="link")
    sensor = ET.SubElement(link, "sensor", name=name, type="camera")
    cam = ET.SubElement(sensor, "camera")
    ET.SubElement(cam, "horizontal_fov").text = f"{fov:.4f}"
    img = ET.SubElement(cam, "image")
    ET.SubElement(img, "width").text = str(width)
    ET.SubElement(img, "height").text = str(height)
    clip = ET.SubElement(cam, "clip")
    ET.SubElement(clip, "near").text = "0.2"
    ET.SubElement(clip, "far").text = "2500"
    ET.SubElement(sensor, "always_on").text = "1"
    ET.SubElement(sensor, "update_rate").text = "10"
    ET.SubElement(sensor, "topic").text = topic


def render_previews(
    world_path: Path = WORLD_DIR / "world.sdf",
    out_dir: Path = WORLD_DIR / "previews",
    timeout_s: float = 25.0,
) -> dict[str, str]:
    """Render static Gazebo ogre2 previews without modifying world_path."""
    out_dir.mkdir(parents=True, exist_ok=True)
    tree = ET.parse(world_path)
    root = tree.getroot()
    world_el = root.find("world")
    if world_el is None:
        raise RuntimeError(f"Missing <world> in {world_path}")

    # Normalize relative asset URIs to absolute paths so a temp wrapper SDF finds them
    base_dir = world_path.resolve().parent
    for uri_el in world_el.iter("uri"):
        raw = (uri_el.text or "").strip()
        if raw and not raw.startswith(("http://", "https://", "file://", "/")):
            uri_el.text = str((base_dir / raw).resolve())
    for tag in ("albedo_map", "normal_map", "roughness_map", "metalness_map", "light_map", "emissive_map"):
        for map_el in world_el.iter(tag):
            raw = (map_el.text or "").strip()
            if raw and not raw.startswith(("http://", "https://", "file://", "/")):
                map_el.text = str((base_dir / raw).resolve())

    views = [
        ("overview_aerial", (0.0, -240.0, 175.0), (0.0, 110.0, 0.0), 1.05),
        ("scout_view_28m", (-18.0, 62.0, 28.0), (-18.0, 67.0, 0.0), 0.92),
        ("grazing_grass_shadow", (101.0, 25.0, 0.80), (108.0, 34.0, 0.65), 0.95),
        ("staging_pad_fence", (11.5, 14.5, 4.4), (-0.5, -5.5, 0.8), 1.15),
        ("low_oblique_staging", (-24.0, -28.0, 4.2), (2.0, -4.0, 1.1), 1.05),
        ("low_oblique_field", (112.0, 72.0, 3.6), (138.0, 98.0, 2.0), 1.00),
    ]

    truth_path = world_path.parent / "ground_truth.json"
    if truth_path.exists():
        import json as _json
        truth = _json.loads(truth_path.read_text(encoding="utf-8"))
        survivors = truth.get("survivors") or []
        if survivors:
            sx, sy = float(survivors[0]["x"]), float(survivors[0]["y"])
            views.append(("mannequin_detail", (sx - 3.6, sy - 3.6, 2.0), (sx, sy, 0.55), 0.90))

    events: dict[str, threading.Event] = {}
    saved: dict[str, str] = {}
    node = Node()

    for vname, eye, target, fov in views:
        topic = f"/preview/{vname}"
        _add_static_camera(world_el, f"preview_cam_{vname}", eye, target, topic, fov=fov)
        ev = threading.Event()
        events[vname] = ev

        def _make_cb(name: str, done_ev: threading.Event):
            def _cb(msg: Image) -> None:
                if done_ev.is_set():
                    return
                arr = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
                out_file = out_dir / f"{name}.png"
                cv2.imwrite(str(out_file), arr[:, :, ::-1])
                saved[name] = str(out_file.resolve())
                done_ev.set()
            return _cb

        node.subscribe(Image, topic, _make_cb(vname, ev))

    with tempfile.TemporaryDirectory(prefix="nidar_preview_") as tmpdir:
        tmp_sdf = Path(tmpdir) / "preview_world.sdf"
        tree.write(tmp_sdf, encoding="utf-8", xml_declaration=True)
        proc = subprocess.Popen(
            ["gz", "sim", "-s", "--headless-rendering", "--iterations", "2", str(tmp_sdf)],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )
        try:
            for vname, ev in events.items():
                if not ev.wait(timeout_s):
                    raise TimeoutError(f"Timed out waiting for preview camera {vname}")
        finally:
            proc.terminate()
            try:
                proc.wait(timeout=8)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=5)

    return saved


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Render static Gazebo Harmonic previews")
    parser.add_argument("--world", type=Path, default=WORLD_DIR / "world.sdf")
    parser.add_argument("--out-dir", type=Path, default=WORLD_DIR / "previews_v3")
    args = parser.parse_args(argv)
    paths = render_previews(args.world, args.out_dir)
    print(json.dumps(paths, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
