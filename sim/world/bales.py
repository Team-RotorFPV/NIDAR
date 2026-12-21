"""NIDAR Gazebo Harmonic realistic round straw bale builder (pure Python stdlib runtime).

Integration contract:
    bales.add_bale(world, name, x, y, z, yaw, radius, length)
        world:  xml.etree.ElementTree.Element (<world>)
        name:   unique model name (deterministically selects profile bale_a or bale_b)
        x, y:   world ENU horizontal center coordinates (meters)
        z:      ground height underneath the bale (meters; flattened bottom rests flush at z)
        yaw:    radians measured from +X along the horizontal bale axis
        radius: bale nominal radius (meters)
        length: bale axial length (meters)

Notes:
  - Emits local offline relative URIs ("bale_assets/...") relative to final SDF in sim/world/.
  - Zero magenta, zero spikes, rough matte diffuse dry-straw materials.
"""

from __future__ import annotations

import json
import math
import xml.etree.ElementTree as ET
import zlib
from pathlib import Path
from typing import Dict, Mapping

ASSET_ROOT_REL = "bale_assets"
ASSET_DIR = Path(__file__).resolve().parent / ASSET_ROOT_REL
MANIFEST_PATH = ASSET_DIR / "manifest.json"


def _load_manifest() -> Dict[str, object]:
    if not MANIFEST_PATH.is_file():
        raise FileNotFoundError(
            f"Missing bale asset manifest at {MANIFEST_PATH}. "
            "Run sim/world/bale_assets/generate_bales.py offline first."
        )
    return json.loads(MANIFEST_PATH.read_text(encoding="utf-8"))


def _append_material(parent: ET.Element, mat: Mapping[str, object]) -> None:
    m_el = ET.SubElement(parent, "material")
    if "diffuse" in mat:
        d = mat["diffuse"]  # type: ignore[assignment]
        ET.SubElement(m_el, "diffuse").text = " ".join(f"{float(v):.4f}" for v in d)
    else:
        ET.SubElement(m_el, "diffuse").text = "1 1 1 1"
    ET.SubElement(m_el, "specular").text = "0.04 0.04 0.04 1"
    if mat.get("double_sided"):
        ET.SubElement(m_el, "double_sided").text = "true"

    pbr = ET.SubElement(m_el, "pbr")
    metal = ET.SubElement(pbr, "metal")
    if "albedo_map" in mat:
        ET.SubElement(metal, "albedo_map").text = str(mat["albedo_map"])
    if "normal_map" in mat:
        ET.SubElement(metal, "normal_map").text = str(mat["normal_map"])
    ET.SubElement(metal, "roughness").text = f"{float(mat.get('roughness', 0.96)):.3f}"
    ET.SubElement(metal, "metalness").text = f"{float(mat.get('metalness', 0.0)):.3f}"


def add_bale(
    world: ET.Element,
    name: str,
    x: float,
    y: float,
    z: float,
    yaw: float,
    radius: float,
    length: float,
) -> ET.Element:
    """Append a realistic static round straw bale grounded at (x, y, z) along horizontal yaw from +X."""
    manifest = _load_manifest()
    profiles: Mapping[str, object] = manifest["profiles"]  # type: ignore[assignment]
    # Deterministic profile selection independent of PYTHONHASHSEED
    profile_key = "bale_a" if (zlib.crc32(name.encode("utf-8")) % 2 == 0) else "bale_b"
    spec: Mapping[str, object] = profiles[profile_key]  # type: ignore[index]

    r = float(radius)
    l_m = float(length)
    model = ET.SubElement(world, "model", name=name)
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = f"{float(x):.4f} {float(y):.4f} {float(z):.4f} 0 0 {float(yaw):.5f}"
    link = ET.SubElement(model, "link", name="link")

    scale_str = f"{l_m:.5f} {r:.5f} {r:.5f}"
    for vis in spec["visuals"]:  # type: ignore[index]
        v_el = ET.SubElement(link, "visual", name=f"vis_{vis['name']}")
        if not vis.get("cast_shadows", True):
            ET.SubElement(v_el, "cast_shadows").text = "false"
        mesh = ET.SubElement(ET.SubElement(v_el, "geometry"), "mesh")
        ET.SubElement(mesh, "uri").text = str(vis["mesh"])
        ET.SubElement(mesh, "scale").text = scale_str
        _append_material(v_el, vis["material"])

    # Simple matching horizontal cylinder collision aligned along local +X
    cz = float(spec.get("center_z_factor", 0.94)) * r
    c_el = ET.SubElement(link, "collision", name="col_0")
    ET.SubElement(c_el, "pose").text = f"0 0 {cz:.4f} 0 {math.pi * 0.5:.6f} 0"
    cyl = ET.SubElement(ET.SubElement(c_el, "geometry"), "cylinder")
    ET.SubElement(cyl, "radius").text = f"{r * 0.98:.4f}"
    ET.SubElement(cyl, "length").text = f"{l_m:.4f}"

    return model
