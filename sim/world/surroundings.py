"""NIDAR Gazebo Harmonic rural surroundings builder (pure Python stdlib runtime).

Extends the landscape organically outside the 400m x 250m arena ([-200, 200] x [-6, 244])
with irregular agricultural patchwork fields, uneven hedgerows tracing parcel margins,
multi-limb broadleaf trees with real CC0 photographic alpha-cutout foliage sprays, distant
weathered farm outbuildings/silos, and roadside wooden utility poles strictly outside the
perimeter fence (zero overhead wires crossing the arena or central south approach).

Integration contract:
    surroundings.add_surroundings(world)
        world: xml.etree.ElementTree.Element (<world>)

Notes:
  - Leaves scene lights, shadows, sky, terrain base, fence, and staging to Hydrogen/staging.py.
  - Emits local offline URIs ("surroundings_assets/...") relative to final SDF in sim/world/.
  - Uses batched single-material meshes for low Gazebo ogre2 draw-call overhead.
  - Zero magenta pixels; zero aircraft or mission elements.
"""

from __future__ import annotations

import json
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Dict, Mapping

ASSET_ROOT_REL = "surroundings_assets"
ASSET_DIR = Path(__file__).resolve().parent / ASSET_ROOT_REL
MANIFEST_PATH = ASSET_DIR / "manifest.json"


def _load_manifest() -> Dict[str, object]:
    if not MANIFEST_PATH.is_file():
        raise FileNotFoundError(
            f"Missing surroundings asset manifest at {MANIFEST_PATH}. "
            "Run sim/world/surroundings_assets/generate_surroundings.py offline first."
        )
    return json.loads(MANIFEST_PATH.read_text(encoding="utf-8"))


def _append_material(parent: ET.Element, mat: Mapping[str, object]) -> None:
    m_el = ET.SubElement(parent, "material")
    if "diffuse" in mat:
        d = mat["diffuse"]  # type: ignore[assignment]
        ET.SubElement(m_el, "diffuse").text = " ".join(f"{float(v):.4f}" for v in d)
    else:
        ET.SubElement(m_el, "diffuse").text = "1 1 1 1"
    if mat.get("double_sided"):
        ET.SubElement(m_el, "double_sided").text = "true"

    pbr = ET.SubElement(m_el, "pbr")
    metal = ET.SubElement(pbr, "metal")
    if "albedo_map" in mat:
        ET.SubElement(metal, "albedo_map").text = str(mat["albedo_map"])
    if "normal_map" in mat:
        ET.SubElement(metal, "normal_map").text = str(mat["normal_map"])
    if "roughness_map" in mat:
        ET.SubElement(metal, "roughness_map").text = str(mat["roughness_map"])
    if "roughness" in mat:
        ET.SubElement(metal, "roughness").text = f"{float(mat['roughness']):.3f}"
    if "metalness" in mat:
        ET.SubElement(metal, "metalness").text = f"{float(mat['metalness']):.3f}"


def add_surroundings(world: ET.Element) -> ET.Element:
    """Append batched rural landscape, hedgerows, trees, farmsteads, and outer poles to <world>."""
    manifest = _load_manifest()
    model = ET.SubElement(world, "model", name="nidar_rural_surroundings")
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = "0 0 0 0 0 0"
    link = ET.SubElement(model, "link", name="link")

    for layer in manifest["layers"]:  # type: ignore[index]
        v_el = ET.SubElement(link, "visual", name=f"vis_{layer['name']}")
        if not layer.get("cast_shadows", True):
            ET.SubElement(v_el, "cast_shadows").text = "false"
        geom = ET.SubElement(v_el, "geometry")
        mesh = ET.SubElement(geom, "mesh")
        ET.SubElement(mesh, "uri").text = str(layer["mesh"])
        _append_material(v_el, layer["material"])

    return model
