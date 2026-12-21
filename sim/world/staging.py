"""NIDAR Gazebo Harmonic staging builder (pure Python stdlib runtime).

Adds a plain, flat, solid matte muted-green 12 ft x 12 ft launch/landing pad, the
weathered GCS and jury field compound south of the arena fence, support/comms/safety
accessories, and the anatomically sculpted rescue mannequins at Hydrogen's randomized
(x, y, yaw) poses.

Integration contract:
    staging.add_staging(world, people)
        world:  xml.etree.ElementTree.Element (<world>)
        people: sequence of (x, y, yaw_radians) poses

Notes:
  - Leaves scene lights, shadows, sky, ground plane, and south fence to Hydrogen.
  - Emits local relative asset URIs ("staging_assets/...") relative to final SDF in sim/world/.
  - Zero floating labels, rings, or graphics.
  - Non-emissive matte magenta appears ONLY on rescue mannequin upper garments.
"""

from __future__ import annotations

import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Dict, List, Mapping, Sequence, Tuple

MAT_SIZE_M = 3.6576
MAT_TOP_Z = 0.012
# Matte muted green sampled from reference site plan (RGB ~[0.416, 0.745, 0.373]),
# slightly muted for natural outdoor late-morning sunlight.
MAT_COLOR_RGBA: Tuple[float, float, float, float] = (0.35, 0.56, 0.32, 1.0)
ASSET_ROOT_REL = "staging_assets"
ASSET_DIR = Path(__file__).resolve().parent / ASSET_ROOT_REL
MANIFEST_PATH = ASSET_DIR / "manifest.json"

RESERVED_BOUNDS: Dict[str, float] = {
    "x_min": -18.0,
    "x_max": 18.0,
    "y_min": -25.0,
    "y_max": 14.0,
    "fence_y": -6.0,
    "opening_x_min": -6.0,
    "opening_x_max": 6.0,
}

# Distinct unobstructed spawn poses on the 3.6576 m square mat (all facing +Y north, yaw = pi/2).
# Clearances verified against DRONES.md rotor diameters:
#   scout_9inch radius ~0.40 m, scout_7inch radius ~0.32 m, x8_carrier radius ~0.72 m.
#   Minimum rotor-tip-to-tip gap >= 0.78 m; minimum edge margin >= 0.33 m.
SPAWN_POSES: Dict[str, Dict[str, float]] = {
    "scout_9inch": {
        "x": -0.92,
        "y": 0.90,
        "z": MAT_TOP_Z,
        "roll": 0.0,
        "pitch": 0.0,
        "yaw": math.pi * 0.5,
        "clearance_radius_m": 0.40,
    },
    "scout_7inch": {
        "x": 0.92,
        "y": 0.90,
        "z": MAT_TOP_Z,
        "roll": 0.0,
        "pitch": 0.0,
        "yaw": math.pi * 0.5,
        "clearance_radius_m": 0.32,
    },
    "x8_carrier": {
        "x": 0.00,
        "y": -0.78,
        "z": MAT_TOP_Z,
        "roll": 0.0,
        "pitch": 0.0,
        "yaw": math.pi * 0.5,
        "clearance_radius_m": 0.72,
    },
}

PERSON_VARIANTS: Tuple[str, ...] = tuple(f"mannequin_{i:02d}" for i in range(1, 11))

TABLE_TOP_Z = 0.74


def get_spawn_poses() -> Dict[str, Dict[str, float]]:
    """Return a copy of named unobstructed spawn poses on the launch/landing mat."""
    return {name: dict(pose) for name, pose in SPAWN_POSES.items()}


def _load_manifest() -> Dict[str, object]:
    if not MANIFEST_PATH.is_file():
        raise FileNotFoundError(
            f"Missing staging asset manifest at {MANIFEST_PATH}. "
            "Run sim/world/staging_assets/generate_assets.py offline first."
        )
    return json.loads(MANIFEST_PATH.read_text(encoding="utf-8"))


def _fmt_vec(vals: Sequence[float]) -> str:
    return " ".join(f"{float(v):.4f}" for v in vals)


def _append_material(parent: ET.Element, mat: Mapping[str, object]) -> None:
    m_el = ET.SubElement(parent, "material")
    if "ambient" in mat:
        ET.SubElement(m_el, "ambient").text = _fmt_vec(mat["ambient"])  # type: ignore[arg-type]
    if "diffuse" in mat:
        ET.SubElement(m_el, "diffuse").text = _fmt_vec(mat["diffuse"])  # type: ignore[arg-type]
    if "specular" in mat:
        ET.SubElement(m_el, "specular").text = _fmt_vec(mat["specular"])  # type: ignore[arg-type]
    if "emissive" in mat:
        ET.SubElement(m_el, "emissive").text = _fmt_vec(mat["emissive"])  # type: ignore[arg-type]
    if mat.get("double_sided"):
        ET.SubElement(m_el, "double_sided").text = "true"

    # Gazebo Harmonic PBR metal-roughness workflow
    pbr = ET.SubElement(m_el, "pbr")
    metal = ET.SubElement(pbr, "metal")
    if "albedo_map" in mat:
        ET.SubElement(metal, "albedo_map").text = str(mat["albedo_map"])
    if "normal_map" in mat:
        ET.SubElement(metal, "normal_map").text = str(mat["normal_map"])
    if "roughness_map" in mat:
        ET.SubElement(metal, "roughness_map").text = str(mat["roughness_map"])
    if "emissive_map" in mat:
        ET.SubElement(metal, "emissive_map").text = str(mat["emissive_map"])
    if "roughness" in mat:
        ET.SubElement(metal, "roughness").text = f"{float(mat['roughness']):.3f}"
    if "metalness" in mat:
        ET.SubElement(metal, "metalness").text = f"{float(mat['metalness']):.3f}"


def _add_model(
    world: ET.Element,
    model_name: str,
    spec: Mapping[str, object],
    pose: Tuple[float, float, float, float, float, float],
    cast_shadows: bool = True,
) -> ET.Element:
    model = ET.SubElement(world, "model", name=model_name)
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = (
        f"{pose[0]:.4f} {pose[1]:.4f} {pose[2]:.4f} {pose[3]:.5f} {pose[4]:.5f} {pose[5]:.5f}"
    )
    link = ET.SubElement(model, "link", name="link")

    for vis in spec["visuals"]:  # type: ignore[index]
        v_el = ET.SubElement(link, "visual", name=f"vis_{vis['name']}")
        if not cast_shadows:
            ET.SubElement(v_el, "cast_shadows").text = "false"
        geom = ET.SubElement(v_el, "geometry")
        mesh = ET.SubElement(geom, "mesh")
        ET.SubElement(mesh, "uri").text = str(vis["mesh"])
        _append_material(v_el, vis["material"])

    for idx, cb in enumerate(spec.get("collision", [])):  # type: ignore[arg-type]
        c_el = ET.SubElement(link, "collision", name=f"col_{idx}")
        ET.SubElement(c_el, "pose").text = f"{_fmt_vec(cb['center'])} 0 0 0"
        geom = ET.SubElement(c_el, "geometry")
        box = ET.SubElement(geom, "box")
        ET.SubElement(box, "size").text = _fmt_vec(cb["size"])

    return model


def _add_launch_pad(world: ET.Element) -> ET.Element:
    """Add plain, flat, solid-colour matte muted-green launch/landing square at origin."""
    model = ET.SubElement(world, "model", name="nidar_launch_mat")
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = "0.0000 0.0000 0.0000 0.00000 0.00000 0.00000"
    link = ET.SubElement(model, "link", name="link")
    size_str = f"{MAT_SIZE_M:.4f} {MAT_SIZE_M:.4f} {MAT_TOP_Z:.4f}"
    pose_str = f"0.0000 0.0000 {MAT_TOP_Z * 0.5:.4f} 0 0 0"

    v_el = ET.SubElement(link, "visual", name="vis_pad")
    ET.SubElement(v_el, "pose").text = pose_str
    ET.SubElement(v_el, "cast_shadows").text = "false"
    v_box = ET.SubElement(ET.SubElement(v_el, "geometry"), "box")
    ET.SubElement(v_box, "size").text = size_str
    _append_material(
        v_el,
        {
            "ambient": [MAT_COLOR_RGBA[0] * 0.85, MAT_COLOR_RGBA[1] * 0.85, MAT_COLOR_RGBA[2] * 0.85, 1.0],
            "diffuse": list(MAT_COLOR_RGBA),
            "specular": [0.05, 0.05, 0.05, 1.0],
            "roughness": 0.92,
            "metalness": 0.0,
        },
    )

    c_el = ET.SubElement(link, "collision", name="col_0")
    ET.SubElement(c_el, "pose").text = pose_str
    c_box = ET.SubElement(ET.SubElement(c_el, "geometry"), "box")
    ET.SubElement(c_box, "size").text = size_str
    return model


def _static_placements() -> List[Tuple[str, str, Tuple[float, float, float, float, float, float]]]:
    """Return list of (model_name, asset_key, (x, y, z, roll, pitch, yaw))."""
    items: List[Tuple[str, str, Tuple[float, float, float, float, float, float]]] = []

    def add(name: str, key: str, x: float, y: float, z: float = 0.0, yaw: float = 0.0) -> None:
        items.append((name, key, (x, y, z, 0.0, 0.0, yaw)))

    # --- Canopies (south of fence y = -6.0; central 6.8 m corridor x in [-3.4, +3.4] clear) ---
    add("canopy_gcs", "canopy_gcs", -6.40, -12.10, 0.0, 0.0)
    add("canopy_jury", "canopy_jury", 6.40, -12.10, 0.0, 0.0)
    add("canopy_equip", "canopy_equip", -12.90, -12.10, 0.0, 0.0)
    add("canopy_firstaid", "canopy_firstaid", 12.90, -12.10, 0.0, 0.0)

    # --- GCS Ops Tables, Workstations, Radios, Chairs, Cases ---
    add("gcs_table_west", "folding_table", -7.40, -11.50, 0.0, 0.0)
    add("gcs_table_east", "folding_table", -5.40, -11.50, 0.0, 0.0)

    add("gcs_laptop_map", "laptop_gcs", -7.76, -11.54, TABLE_TOP_Z, 0.07)
    add("gcs_field_monitor", "field_monitor", -7.08, -11.34, TABLE_TOP_Z, -0.09)
    add("gcs_radio_station", "radio_station", -6.66, -11.44, TABLE_TOP_Z, 0.16)

    add("gcs_laptop_diag", "laptop_diag", -5.88, -11.54, TABLE_TOP_Z, -0.06)
    add("gcs_rc_tx", "rc_transmitter", -5.24, -11.58, TABLE_TOP_Z, 0.10)
    add("gcs_walkie", "walkie_talkie", -4.84, -11.40, TABLE_TOP_Z, -0.25)
    add("gcs_clipboard", "clipboard", -4.66, -11.62, TABLE_TOP_Z, 0.22)

    add("gcs_chair_01", "camp_chair_navy", -7.82, -12.48, 0.0, 0.14)
    add("gcs_chair_02", "camp_chair_charcoal", -6.98, -12.56, 0.0, -0.18)
    add("gcs_chair_03", "camp_chair_navy", -5.88, -12.50, 0.0, 0.09)
    add("gcs_chair_04", "camp_chair_olive", -5.02, -12.60, 0.0, -0.24)

    add("gcs_case_x8", "pelican_large_black", -8.78, -12.72, 0.0, 0.16)
    add("gcs_case_open", "pelican_open_black", -8.62, -11.55, 0.0, -0.12)
    add("gcs_case_yellow", "pelican_medium_yellow", -4.02, -12.55, 0.0, -0.28)
    add("gcs_cable_coil_blk", "cable_coil_black", -8.20, -11.06, 0.0, 0.40)
    add("gcs_cable_coil_ylw", "cable_coil_yellow", -4.34, -11.06, 0.0, 0.20)
    add("gcs_extinguisher", "fire_extinguisher", -3.68, -10.95, 0.0, 0.30)

    # --- Jury & Timing Tables, Consoles, Timer, Clipboards, Chairs, Cases ---
    add("jury_table_west", "folding_table", 5.40, -11.50, 0.0, 0.0)
    add("jury_table_east", "folding_table", 7.40, -11.50, 0.0, 0.0)

    add("jury_laptop_01", "laptop_jury", 5.06, -11.54, TABLE_TOP_Z, -0.05)
    add("jury_timer_box", "timer_box", 5.72, -11.34, TABLE_TOP_Z, 0.0)
    add("jury_clipboard_01", "clipboard", 6.08, -11.62, TABLE_TOP_Z, -0.18)

    add("jury_laptop_02", "laptop_jury", 7.04, -11.54, TABLE_TOP_Z, 0.08)
    add("jury_megaphone", "megaphone", 7.62, -11.42, TABLE_TOP_Z, 1.25)
    add("jury_walkie", "walkie_talkie", 8.02, -11.40, TABLE_TOP_Z, 0.20)
    add("jury_clipboard_02", "clipboard", 8.04, -11.66, TABLE_TOP_Z, 0.12)

    add("jury_chair_01", "camp_chair_olive", 4.98, -12.52, 0.0, -0.14)
    add("jury_chair_02", "camp_chair_charcoal", 5.82, -12.58, 0.0, 0.12)
    add("jury_chair_03", "camp_chair_olive", 6.96, -12.50, 0.0, -0.08)
    add("jury_chair_04", "camp_chair_charcoal", 7.88, -12.56, 0.0, 0.22)

    add("jury_case_olive", "pelican_large_olive", 8.74, -12.66, 0.0, -0.18)
    add("jury_case_yellow", "pelican_medium_yellow", 4.08, -12.58, 0.0, 0.24)
    add("jury_water_jug", "water_jug", 8.62, -11.40, 0.0, 0.0)

    # --- Equipment / Battery Charging Canopy (West Wing) ---
    add("equip_table", "folding_table", -12.90, -11.55, 0.0, 0.0)
    add("equip_toolbox", "tool_box", -13.42, -11.52, TABLE_TOP_Z, 0.10)
    add("equip_lipo_01", "lipo_ammo_can", -12.78, -11.48, TABLE_TOP_Z, -0.06)
    add("equip_lipo_02", "lipo_ammo_can", -12.40, -11.52, TABLE_TOP_Z, 0.08)
    add("equip_coil", "cable_coil_black", -12.06, -11.55, TABLE_TOP_Z, 0.30)
    add("equip_case_01", "pelican_large_black", -13.55, -12.82, 0.0, 0.08)
    add("equip_case_02", "pelican_large_olive", -12.20, -12.82, 0.0, -0.14)
    add("equip_extinguisher", "fire_extinguisher", -11.62, -10.85, 0.0, -0.25)

    # --- First Aid & Hydration Canopy (East Wing) ---
    add("firstaid_table", "folding_table", 12.90, -11.55, 0.0, 0.0)
    add("firstaid_kit", "first_aid_kit", 12.48, -11.52, TABLE_TOP_Z, 0.08)
    add("firstaid_clipboard", "clipboard", 13.06, -11.58, TABLE_TOP_Z, -0.12)
    add("firstaid_walkie", "walkie_talkie", 13.52, -11.46, TABLE_TOP_Z, 0.15)
    add("hydration_cooler", "water_cooler", 12.22, -12.78, 0.0, 0.06)
    add("hydration_jug", "water_jug", 12.82, -12.76, 0.0, 0.0)
    add("firstaid_chair", "camp_chair_olive", 13.55, -12.66, 0.0, -0.28)

    # --- Telemetry / LoRa Antenna & Weather/Windsock Masts (clear of 12m opening!) ---
    add("antenna_mast", "antenna_mast_tripod", -10.10, -8.80, 0.0, 0.0)
    add("weather_mast", "weather_mast", 10.10, -8.80, 0.0, 0.0)

    # --- Power Station & Fuel (West-Rear, clear of canopies & flight line) ---
    add("power_generator", "field_generator", -15.80, -15.60, 0.0, 0.0)
    add("power_jerrycan", "fuel_jerrycan", -15.80, -16.45, 0.0, 0.20)
    add("power_cable_coil", "cable_coil_yellow", -14.95, -15.20, 0.0, 0.0)
    add("power_extinguisher", "fire_extinguisher", -14.85, -16.15, 0.0, 0.0)

    # --- Rear Cable Protector Ramps bridging power & comms along y = -14.70 ---
    for idx, rx in enumerate(range(-14, 13)):
        add(f"cable_ramp_{idx:02d}", "cable_ramp", float(rx) + 0.5, -14.70, 0.0, 0.0)

    # --- Flight-Line Setback Cones & A-Frame Hazard Signs (central 7.6 m clear!) ---
    for idx, cx in enumerate([-13.2, -9.4, -5.9, -3.8, 3.8, 5.9, 9.4, 13.2]):
        add(f"safety_cone_{idx:02d}", "safety_cone", cx, -7.60, 0.0, 0.0)

    add("aframe_sign_west", "aframe_sign", -7.45, -7.75, 0.0, 0.0)
    add("aframe_sign_east", "aframe_sign", 7.45, -7.75, 0.0, 0.0)

    return items


def add_staging(world: ET.Element, people: Sequence[Tuple[float, float, float]]) -> None:
    """Append launch mat, GCS/jury compound, and rescue mannequins to a Gazebo <world>.

    Args:
        world:  xml.etree.ElementTree.Element for the SDF <world>.
        people: sequence of (x, y, yaw_radians) tuples already randomized by the generator.
    """
    manifest = _load_manifest()
    props: Mapping[str, object] = manifest["props"]  # type: ignore[assignment]
    mannequins: Mapping[str, object] = manifest["mannequins"]  # type: ignore[assignment]

    _add_launch_pad(world)

    for model_name, asset_key, pose in _static_placements():
        spec = props[asset_key]  # type: ignore[index]
        _add_model(world, model_name, spec, pose)

    for idx, person in enumerate(people):
        px, py, pyaw = float(person[0]), float(person[1]), float(person[2])
        variant_key = PERSON_VARIANTS[idx % len(PERSON_VARIANTS)]
        spec = mannequins[variant_key]  # type: ignore[index]
        _add_model(world, f"rescue_mannequin_{idx + 1:02d}", spec, (px, py, 0.0, 0.0, 0.0, pyaw))
