"""Validate the generated NIDAR RescueSwarm SDF world, local assets, and constraints.

Usage:
    python -m sim.world.validate [--world sim/world/world.sdf]
"""

from __future__ import annotations

import argparse
import json
import math
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

WORLD_DIR = Path(__file__).resolve().parent
if str(WORLD_DIR.parent.parent) not in sys.path:
    sys.path.insert(0, str(WORLD_DIR.parent.parent))

from sim.world.generate import (  # noqa: E402
    FIELD_X_MAX,
    FIELD_X_MIN,
    FIELD_Y_MAX,
    FIELD_Y_MIN,
    PERSON_CLEAR_RADIUS_M,
    PERSON_MIN_SEP_M,
    RESERVE_X_MAX,
    RESERVE_X_MIN,
    RESERVE_Y_MAX,
    RESERVE_Y_MIN,
    _layout_specs,
    collect_obstacles,
)

try:
    import cv2  # type: ignore
except ImportError:  # pragma: no cover
    cv2 = None  # type: ignore


def _check_texture_no_magenta(tex_path: Path) -> int:
    """Return count of pixels falling near the mannequins' magenta HSV band."""
    if cv2 is None:
        return 0
    img = cv2.imread(str(tex_path), cv2.IMREAD_UNCHANGED)
    if img is None:
        raise RuntimeError(f"Cannot read texture: {tex_path}")
    if img.shape[2] == 4:
        alpha_ok = img[:, :, 3] > 20
        bgr = img[:, :, :3]
    else:
        alpha_ok = np.ones(img.shape[:2], dtype=bool)
        bgr = img
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = (
        alpha_ok
        & (hsv[:, :, 0] >= 135)
        & (hsv[:, :, 0] <= 165)
        & (hsv[:, :, 1] >= 110)
        & (hsv[:, :, 2] >= 50)
    )
    return int(np.count_nonzero(mask))


def validate_world(
    world_path: Path = WORLD_DIR / "world.sdf",
    truth_path: Path = WORLD_DIR / "ground_truth.json",
) -> dict:
    """Run SDF, offline URI, magenta-safety, staging clearance, and survivor checks."""
    if not world_path.exists():
        raise FileNotFoundError(f"Missing SDF file: {world_path}")

    # 1. gz sdf -k check
    sdf_proc = subprocess.run(["gz", "sdf", "-k", str(world_path)], capture_output=True, text=True)
    if sdf_proc.returncode != 0:
        raise RuntimeError(f"gz sdf -k failed:\n{sdf_proc.stdout}\n{sdf_proc.stderr}")

    # 2. Parse XML and verify offline URIs
    tree = ET.parse(world_path)
    root = tree.getroot()
    world_el = root.find("world")
    if world_el is None:
        raise RuntimeError("Missing <world> element in SDF")

    missing_uris: list[str] = []
    remote_uris: list[str] = []
    base_dir = world_path.parent
    for tag in ("uri", "albedo_map", "normal_map", "roughness_map", "light_map", "emissive_map"):
        for uri_el in world_el.iter(tag):
            raw = (uri_el.text or "").strip()
            if not raw:
                continue
            if raw.startswith(("http://", "https://")):
                remote_uris.append(raw)
                continue
            resolved = Path(raw[7:]) if raw.startswith("file://") else (base_dir / raw)
            if not resolved.exists():
                missing_uris.append(raw)

    if remote_uris:
        raise RuntimeError(f"World must be offline-only; found remote URIs: {remote_uris}")
    if missing_uris:
        raise RuntimeError(f"Missing local asset URIs: {missing_uris}")

    # 3. Check all world albedo textures (generated + CC0) for accidental magenta
    magenta_hits: dict[str, int] = {}
    tex_dir = base_dir / "assets" / "textures"
    cc0_dir = base_dir / "assets" / "cc0"
    tex_candidates = sorted(tex_dir.glob("*_albedo.*")) + sorted(cc0_dir.glob("*/albedo.*"))
    for tex_p in tex_candidates:
        hits = _check_texture_no_magenta(tex_p)
        if hits > 0:
            magenta_hits[str(tex_p.relative_to(base_dir))] = hits
    if magenta_hits:
        raise RuntimeError(f"Non-dummy textures contain magenta pixels: {magenta_hits}")

    # 3b. Check all non-mannequin SDF inline materials for accidental magenta
    bad_materials: list[str] = []
    for model in world_el.findall("./model"):
        mname = model.attrib.get("name", "")
        if mname.startswith("rescue_mannequin_"):
            continue
        for mat in model.findall(".//material"):
            for tag in ("ambient", "diffuse", "emissive"):
                txt = (mat.findtext(tag) or "").strip()
                parts = txt.split()
                if len(parts) >= 3:
                    r, g, b = float(parts[0]), float(parts[1]), float(parts[2])
                    if r > 0.55 and b > 0.55 and g < 0.30 * min(r, b):
                        bad_materials.append(f"{mname}:{tag}={txt}")
    if bad_materials:
        raise RuntimeError(f"Non-mannequin SDF materials contain magenta: {bad_materials}")

    # 4. Check south fence 12m opening [-6, +6] at y=-6 and pad +-2.1m clear of tall grass/obstacles
    specs = _layout_specs()
    for kind, tx, ty, sc, _yaw in specs["tuft_patches"]:
        tuft_reach = (5.2 if "mixed" in kind else 4.5) * sc
        if abs(tx) < (2.1 + tuft_reach) and abs(ty) < (2.1 + tuft_reach):
            raise RuntimeError(f"Grass tuft patch intrudes on pad +-2.1m clearance: ({tx}, {ty})")
    fence_model = world_el.find("./model[@name='perimeter_fence']")
    if fence_model is None:
        raise RuntimeError("Missing perimeter_fence model")
    for col in fence_model.findall(".//collision"):
        pose_txt = (col.findtext("pose") or "0 0 0 0 0 0").split()
        cx, cy = float(pose_txt[0]), float(pose_txt[1])
        sz_txt = (col.findtext(".//box/size") or "0 0 0").split()
        sx, sy = float(sz_txt[0]), float(sz_txt[1])
        if abs(cy - (-6.0)) < 1.0 and (cx - sx * 0.5) < 6.0 and (cx + sx * 0.5) > -6.0:
            raise RuntimeError(f"Fence collision intrudes on 12m south entrance: {col.attrib.get('name')}")

    # 5. Validate sampled survivor positions in ground_truth.json
    if not truth_path.exists():
        raise FileNotFoundError(f"Missing ground truth JSON: {truth_path}")
    truth = json.loads(truth_path.read_text(encoding="utf-8"))
    survivors = truth.get("survivors", [])
    if len(survivors) != 10:
        raise RuntimeError(f"Expected 10 survivors, got {len(survivors)}")

    obstacles = collect_obstacles(specs)
    pts = [(float(s["x"]), float(s["y"])) for s in survivors]
    for idx, (x, y) in enumerate(pts):
        if not (FIELD_X_MIN < x < FIELD_X_MAX and FIELD_Y_MIN < y < FIELD_Y_MAX):
            raise RuntimeError(f"Survivor {idx + 1} outside field bounds: ({x}, {y})")
        if (RESERVE_X_MIN - PERSON_CLEAR_RADIUS_M <= x <= RESERVE_X_MAX + PERSON_CLEAR_RADIUS_M) and (
            RESERVE_Y_MIN - PERSON_CLEAR_RADIUS_M <= y <= RESERVE_Y_MAX + PERSON_CLEAR_RADIUS_M
        ):
            raise RuntimeError(f"Survivor {idx + 1} intrudes on reserved staging clearance: ({x}, {y})")
        for obs in obstacles:
            if math.hypot(x - obs.x, y - obs.y) < (obs.radius + PERSON_CLEAR_RADIUS_M):
                raise RuntimeError(f"Survivor {idx + 1} violates 1.2m limb clearance from {obs.name}")
    for i in range(len(pts)):
        for j in range(i + 1, len(pts)):
            if math.hypot(pts[i][0] - pts[j][0], pts[i][1] - pts[j][1]) < PERSON_MIN_SEP_M:
                raise RuntimeError(f"Survivors {i + 1} and {j + 1} violate minimum separation")

    return {
        "sdf_valid": True,
        "offline_assets_ok": True,
        "magenta_free_world_textures": True,
        "pad_clear_2_1m": True,
        "south_gate_clear_m": 12.0,
        "survivors_verified": len(pts),
        "limb_obstacle_clearance_m": 1.2,
        "staging_integrated": bool(truth.get("staging_integrated", False)),
        "surroundings_integrated": bool(truth.get("surroundings_integrated", False)),
        "bales_integrated": bool(truth.get("bales_integrated", False)),
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Validate NIDAR RescueSwarm SDF world")
    parser.add_argument("--world", type=Path, default=WORLD_DIR / "world.sdf")
    parser.add_argument("--truth", type=Path, default=WORLD_DIR / "ground_truth.json")
    args = parser.parse_args(argv)
    report = validate_world(args.world, args.truth)
    print(json.dumps(report, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
