"""Generate the NIDAR RescueSwarm 10 ha outdoor Gazebo Harmonic world SDF.

Usage:
    python -m sim.world.generate [--seed SEED] [--out PATH] [--rebuild-assets]

Generates offline procedural assets under sim/world/assets/, samples 10 survivor
poses via independent uniform rejection sampling (fresh OS entropy by default),
calls staging.add_staging(world, people) when sim/world/staging.py is present,
writes the SDF world file, and records ground truth separately in
sim/world/ground_truth.json.
"""

from __future__ import annotations

import argparse
import importlib
import json
import math
import random
import secrets
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

WORLD_DIR = Path(__file__).resolve().parent
if str(WORLD_DIR.parent.parent) not in sys.path:
    sys.path.insert(0, str(WORLD_DIR.parent.parent))

from sim.world.assets import (  # noqa: E402
    ARENA_NX,
    ARENA_NY,
    SURR_NX,
    SURR_NY,
    ensure_assets,
)

# Field bounds in local ENU metres (400m x 250m = 10 ha per tests/data/reference.kml)
FIELD_X_MIN, FIELD_X_MAX = -200.0, 200.0
FIELD_Y_MIN, FIELD_Y_MAX = -6.0, 244.0
FENCE_MARGIN_M = 3.0  # Keep sampled survivors >= 3m inside perimeter fence

# Reserved pad and GCS footprint (Helium owns sim/world/staging.py)
RESERVE_X_MIN, RESERVE_X_MAX = -18.0, 18.0
RESERVE_Y_MIN, RESERVE_Y_MAX = -25.0, 14.0

NUM_SURVIVORS = 10
PERSON_LIMB_REACH_M = 1.0  # Max supine limb extent from mannequin origin
OBSTACLE_CLEARANCE_M = 1.2  # Required clearance from mannequin limbs to obstacles
PERSON_CLEAR_RADIUS_M = PERSON_LIMB_REACH_M + OBSTACLE_CLEARANCE_M  # 2.2 m from obstacle edge
PERSON_MIN_SEP_M = 3.2  # 2 * limb reach + 1.2 m limb-to-limb clearance


@dataclass(frozen=True)
class ObstacleFootprint:
    name: str
    x: float
    y: float
    radius: float


def _el(parent: ET.Element, tag: str, text: str | None = None, **attrib: str) -> ET.Element:
    child = ET.SubElement(parent, tag, attrib)
    if text is not None:
        child.text = text
    return child


def _add_pbr_visual(
    link: ET.Element,
    name: str,
    mesh_uri: str,
    albedo_uri: str,
    *,
    normal_uri: str | None = None,
    roughness_uri: str | None = None,
    light_map_uri: str | None = None,
    light_map_uv_set: int = 1,
    roughness: float = 0.88,
    metalness: float = 0.0,
    double_sided: bool = False,
    cast_shadows: bool = True,
    scale: tuple[float, float, float] | None = None,
    pose: str | None = None,
) -> ET.Element:
    vis = _el(link, "visual", name=name)
    if pose is not None:
        _el(vis, "pose", pose)
    if not cast_shadows:
        _el(vis, "cast_shadows", "false")
    geom = _el(vis, "geometry")
    mesh = _el(geom, "mesh")
    _el(mesh, "uri", mesh_uri)
    if scale is not None:
        _el(mesh, "scale", f"{scale[0]:.4f} {scale[1]:.4f} {scale[2]:.4f}")
    mat = _el(vis, "material")
    _el(mat, "diffuse", "1 1 1 1")
    if double_sided:
        _el(mat, "double_sided", "true")
    pbr = _el(mat, "pbr")
    metal = _el(pbr, "metal")
    _el(metal, "albedo_map", albedo_uri)
    if normal_uri is not None:
        _el(metal, "normal_map", normal_uri)
    if roughness_uri is not None:
        _el(metal, "roughness_map", roughness_uri)
    else:
        _el(metal, "roughness", f"{roughness:.3f}")
    if light_map_uri is not None:
        lm = _el(metal, "light_map", light_map_uri)
        lm.set("uv_set", str(light_map_uv_set))
    _el(metal, "metalness", f"{metalness:.3f}")
    return vis


def _add_box_collision(
    link: ET.Element,
    name: str,
    cx: float,
    cy: float,
    cz: float,
    sx: float,
    sy: float,
    sz: float,
    yaw: float = 0.0,
) -> None:
    col = _el(link, "collision", name=name)
    _el(col, "pose", f"{cx:.3f} {cy:.3f} {cz:.3f} 0 0 {yaw:.4f}")
    geom = _el(col, "geometry")
    box = _el(geom, "box")
    _el(box, "size", f"{sx:.3f} {sy:.3f} {sz:.3f}")


def _add_cyl_collision(
    link: ET.Element,
    name: str,
    cx: float,
    cy: float,
    cz: float,
    radius: float,
    length: float,
) -> None:
    col = _el(link, "collision", name=name)
    _el(col, "pose", f"{cx:.3f} {cy:.3f} {cz:.3f} 0 0 0")
    geom = _el(col, "geometry")
    cyl = _el(geom, "cylinder")
    _el(cyl, "radius", f"{radius:.3f}")
    _el(cyl, "length", f"{length:.3f}")


def _in_reserved(x: float, y: float, margin: float = 0.0) -> bool:
    return (
        (RESERVE_X_MIN - margin) <= x <= (RESERVE_X_MAX + margin)
        and (RESERVE_Y_MIN - margin) <= y <= (RESERVE_Y_MAX + margin)
    )


def _layout_specs() -> dict[str, list]:
    """Deterministic world layout for structures, vegetation, and bale anchors."""
    # Sparse varied structures inside the 10 ha arena (well clear of staging, open sight lines)
    structures = [
        {"kind": "shed", "name": "field_shed_east", "x": 138.0, "y": 96.0, "yaw": 2.05, "radius": 4.8},
        {"kind": "container", "name": "storage_container_nw", "x": -126.0, "y": 148.0, "yaw": -0.42, "radius": 4.4},
        {"kind": "ruin", "name": "pump_ruin_sw", "x": -94.0, "y": 56.0, "yaw": 0.85, "radius": 3.8},
        {"kind": "tower", "name": "water_tower_ne", "x": 84.0, "y": 186.0, "yaw": 0.25, "radius": 2.5},
        {"kind": "hay_group", "name": "hay_cluster_nw", "x": -46.0, "y": 168.0, "yaw": 0.40, "radius": 3.4},
        {"kind": "hay_pair", "name": "hay_cluster_se", "x": 108.0, "y": 34.0, "yaw": -0.90, "radius": 2.8},
        {"kind": "mast", "name": "weather_mast_mid", "x": 48.0, "y": 118.0, "yaw": 0.0, "radius": 1.8},
    ]

    # Patchy interior trees (clustered loosely near edges & corners, keeping sight lines open, < 13m tall)
    interior_trees = [
        ("tree_a", -174.0, 214.0, 1.05, 0.4, 3.8),
        ("tree_b", -164.0, 224.0, 0.95, 1.8, 3.2),
        ("tree_c", -182.0, 198.0, 1.00, 2.7, 2.5),
        ("tree_b", 168.0, 216.0, 1.08, 0.9, 3.4),
        ("tree_a", 180.0, 202.0, 0.96, 2.1, 3.6),
        ("tree_c", 156.0, 224.0, 0.92, 4.2, 2.4),
        ("tree_a", -172.0, 16.0, 1.02, 1.2, 3.6),
        ("tree_c", -158.0, 8.0, 0.90, 3.5, 2.3),
        ("tree_b", 174.0, 18.0, 1.00, 5.1, 3.2),
        ("tree_a", 160.0, 8.0, 0.92, 0.7, 3.4),
        # 3 small field copses (2-3 trees each, wide open visibility everywhere else)
        ("tree_a", -78.0, 192.0, 0.98, 2.4, 3.6),
        ("tree_c", -70.0, 198.0, 0.95, 0.8, 2.4),
        ("tree_b", 58.0, 58.0, 0.94, 4.0, 3.1),
        ("tree_c", 66.0, 52.0, 0.88, 1.5, 2.3),
        ("tree_a", -24.0, 118.0, 0.92, 3.1, 3.5),
        ("tree_c", 148.0, 146.0, 0.96, 5.5, 2.5),
        ("tree_b", -148.0, 88.0, 1.02, 1.9, 3.2),
    ]

    # Low bushes & scrub (scattered near structures, trees, and corners)
    rng_v = random.Random(4242)
    interior_bushes: list[tuple[str, float, float, float, float, float]] = []
    bush_anchors = [
        (-168.0, 208.0), (-178.0, 222.0), (162.0, 210.0), (176.0, 222.0),
        (-166.0, 22.0), (166.0, 24.0), (-74.0, 186.0), (62.0, 62.0),
        (-98.0, 50.0), (144.0, 90.0), (-132.0, 142.0), (88.0, 180.0),
        (-188.0, 120.0), (188.0, 132.0), (-110.0, 232.0), (24.0, 228.0),
        (-42.0, 32.0), (44.0, 18.0), (-154.0, 94.0), (116.0, 166.0),
    ]
    for ax, ay in bush_anchors:
        for _ in range(2):
            bx = max(-195.0, min(195.0, ax + rng_v.uniform(-7.0, 7.0)))
            by = max(-2.0, min(240.0, ay + rng_v.uniform(-7.0, 7.0)))
            if _in_reserved(bx, by, margin=4.0):
                continue
            kind = "bush_a" if rng_v.random() < 0.55 else "bush_b"
            sc = rng_v.uniform(0.85, 1.25)
            interior_bushes.append((kind, bx, by, sc, rng_v.uniform(0, math.tau), 1.0 * sc))

    # Uneven sparse lit grass & thatch tufts near fence, tracks, structures, and field margins
    # Margin 5.6 m keeps max ~5.2 m clump spread completely clear of staging reserve and +-2.1 m around pad
    tuft_patches: list[tuple[str, float, float, float, float]] = [
        ("tuft_patch_mixed", 104.5, 28.8, 1.00, 0.35),
        ("tuft_patch_dry", 107.2, 31.2, 0.90, 1.10),
    ]
    for _ in range(92):
        tx = rng_v.uniform(-194.0, 194.0)
        ty = rng_v.uniform(-3.0, 241.0)
        if _in_reserved(tx, ty, margin=5.6):
            continue
        r = rng_v.random()
        kind = "tuft_patch_dry" if r < 0.30 else ("tuft_patch_mixed" if r < 0.72 else "tuft_patch_green")
        tuft_patches.append((kind, tx, ty, rng_v.uniform(0.85, 1.18), rng_v.uniform(0, math.tau)))

    return {
        "structures": structures,
        "interior_trees": interior_trees,
        "interior_bushes": interior_bushes,
        "tuft_patches": tuft_patches,
    }


def collect_obstacles(specs: dict[str, list]) -> list[ObstacleFootprint]:
    """Build bounding footprints for all physical obstacles inside the arena."""
    obs: list[ObstacleFootprint] = []
    for st in specs["structures"]:
        obs.append(ObstacleFootprint(st["name"], st["x"], st["y"], st["radius"]))
    for idx, (_kind, x, y, sc, _yaw, r) in enumerate(specs["interior_trees"]):
        obs.append(ObstacleFootprint(f"tree_{idx}", x, y, r * sc))
    for idx, (_kind, x, y, _sc, _yaw, r) in enumerate(specs["interior_bushes"]):
        obs.append(ObstacleFootprint(f"bush_{idx}", x, y, r))
    return obs


def sample_people(
    obstacles: list[ObstacleFootprint],
    count: int = NUM_SURVIVORS,
    seed: int | None = None,
) -> list[tuple[float, float, float]]:
    """Independent uniform rejection sampling of survivor poses inside the field."""
    rng = random.Random(seed) if seed is not None else secrets.SystemRandom()
    x_lo = FIELD_X_MIN + FENCE_MARGIN_M
    x_hi = FIELD_X_MAX - FENCE_MARGIN_M
    y_lo = FIELD_Y_MIN + FENCE_MARGIN_M
    y_hi = FIELD_Y_MAX - FENCE_MARGIN_M

    people: list[tuple[float, float, float]] = []
    attempts = 0
    max_attempts = 20000
    while len(people) < count and attempts < max_attempts:
        attempts += 1
        x = rng.uniform(x_lo, x_hi)
        y = rng.uniform(y_lo, y_hi)
        if _in_reserved(x, y, margin=PERSON_CLEAR_RADIUS_M):
            continue
        if any(math.hypot(x - o.x, y - o.y) < (o.radius + PERSON_CLEAR_RADIUS_M) for o in obstacles):
            continue
        if any(math.hypot(x - px, y - py) < PERSON_MIN_SEP_M for px, py, _ in people):
            continue
        yaw = rng.uniform(-math.pi, math.pi)
        people.append((round(x, 3), round(y, 3), round(yaw, 4)))

    if len(people) < count:
        raise RuntimeError(f"Only sampled {len(people)}/{count} valid survivor poses after {attempts} attempts")
    return people


def _add_structure_model(world: ET.Element, spec: dict, bales_mod=None) -> bool:
    kind = spec["kind"]
    if kind in ("hay_group", "hay_pair"):
        if bales_mod is None or not hasattr(bales_mod, "add_bale"):
            return False
        bx, by = float(spec["x"]), float(spec["y"])
        if kind == "hay_pair":
            bale_specs = [
                ("hay_se_01", bx, by, 0.15 + math.pi * 0.5, 0.72, 1.30),
                ("hay_se_02", bx + 1.65, by + 0.35, -0.35 + math.pi * 0.5, 0.72, 1.30),
            ]
        else:
            bale_specs = [
                ("hay_nw_01", bx, by, 0.15 + math.pi * 0.5, 0.72, 1.30),
                ("hay_nw_02", bx + 1.65, by + 0.35, -0.35 + math.pi * 0.5, 0.72, 1.30),
                ("hay_nw_03", bx + 0.65, by + 1.55, 1.10 + math.pi * 0.5, 0.72, 1.30),
            ]
        for bname, px, py, pyaw, brad, blen in bale_specs:
            bales_mod.add_bale(world, bname, px, py, 0.0, pyaw, brad, blen)
        return True

    model = _el(world, "model", name=spec["name"])
    _el(model, "static", "true")
    _el(model, "pose", f"{spec['x']:.3f} {spec['y']:.3f} 0 0 0 {spec['yaw']:.4f}")
    link = _el(model, "link", name="link")

    if kind == "shed":
        _add_pbr_visual(link, "slab", "assets/meshes/shed_conc.obj", "assets/cc0/brushed_concrete_2/albedo.jpg", normal_uri="assets/cc0/brushed_concrete_2/normal.jpg", roughness_uri="assets/cc0/brushed_concrete_2/roughness.jpg")
        _add_pbr_visual(link, "timber", "assets/meshes/shed_wood.obj", "assets/textures/wood_shed_albedo.jpg", normal_uri="assets/cc0/brown_planks_04/normal.jpg", roughness_uri="assets/cc0/brown_planks_04/roughness.jpg")
        _add_pbr_visual(link, "trim", "assets/meshes/shed_trim.obj", "assets/cc0/brown_planks_04/albedo.jpg", normal_uri="assets/cc0/brown_planks_04/normal.jpg", roughness_uri="assets/cc0/brown_planks_04/roughness.jpg")
        _add_pbr_visual(link, "roof", "assets/meshes/shed_roof.obj", "assets/cc0/rusty_corrugated_iron/albedo.jpg", normal_uri="assets/cc0/rusty_corrugated_iron/normal.jpg", roughness_uri="assets/cc0/rusty_corrugated_iron/roughness.jpg", metalness=0.45, double_sided=True)
        _add_box_collision(link, "col_slab", 0.0, 0.0, 0.06, 6.9, 4.7, 0.12)
        _add_box_collision(link, "col_back", 0.0, 1.92, 1.32, 6.1, 0.2, 2.5)
        _add_box_collision(link, "col_left", -3.02, 0.0, 1.44, 0.2, 3.9, 2.7)
        _add_box_collision(link, "col_right", 3.02, 0.0, 1.44, 0.2, 3.9, 2.7)
        _add_box_collision(link, "col_roof", 0.0, 0.0, 2.86, 7.0, 4.9, 0.15)
    elif kind == "container":
        _add_pbr_visual(link, "body", "assets/meshes/container_body.obj", "assets/cc0/rusty_corrugated_iron/albedo.jpg", normal_uri="assets/cc0/rusty_corrugated_iron/normal.jpg", roughness_uri="assets/cc0/rusty_corrugated_iron/roughness.jpg", metalness=0.45)
        _add_pbr_visual(link, "trim", "assets/meshes/container_trim.obj", "assets/textures/galv_albedo.png", roughness=0.52, metalness=0.65)
        _add_box_collision(link, "col_cont", 0.0, 0.0, 1.42, 6.06, 2.44, 2.75)
    elif kind == "ruin":
        _add_pbr_visual(link, "masonry", "assets/meshes/ruin_conc.obj", "assets/cc0/brushed_concrete_2/albedo.jpg", normal_uri="assets/cc0/brushed_concrete_2/normal.jpg", roughness_uri="assets/cc0/brushed_concrete_2/roughness.jpg")
        _add_pbr_visual(link, "rafters", "assets/meshes/ruin_wood.obj", "assets/textures/wood_shed_albedo.jpg", normal_uri="assets/cc0/brown_planks_04/normal.jpg", roughness_uri="assets/cc0/brown_planks_04/roughness.jpg")
        _add_box_collision(link, "col_north", 0.0, 1.7, 1.25, 4.4, 0.28, 2.2)
        _add_box_collision(link, "col_west", -2.08, 0.0, 1.15, 0.28, 3.6, 2.0)
        _add_box_collision(link, "col_east", 2.08, 0.5, 0.90, 0.28, 2.5, 1.5)
    elif kind == "tower":
        _add_pbr_visual(link, "frame", "assets/meshes/tower_steel.obj", "assets/textures/galv_albedo.png", roughness=0.50, metalness=0.70)
        _add_pbr_visual(link, "tank", "assets/meshes/tower_tank.obj", "assets/cc0/rusty_corrugated_iron/albedo.jpg", normal_uri="assets/cc0/rusty_corrugated_iron/normal.jpg", roughness_uri="assets/cc0/rusty_corrugated_iron/roughness.jpg", metalness=0.45)
        _add_box_collision(link, "col_frame", 0.0, 0.0, 1.35, 2.0, 2.0, 2.7)
        _add_cyl_collision(link, "col_tank", 0.0, 0.0, 3.52, 0.88, 1.65)
    elif kind == "mast":
        _add_pbr_visual(link, "pad", "assets/meshes/mast_base.obj", "assets/cc0/brushed_concrete_2/albedo.jpg", normal_uri="assets/cc0/brushed_concrete_2/normal.jpg", roughness_uri="assets/cc0/brushed_concrete_2/roughness.jpg")
        _add_pbr_visual(link, "pole", "assets/meshes/mast_steel.obj", "assets/textures/galv_albedo.png", roughness=0.45, metalness=0.75)
        _add_cyl_collision(link, "col_mast", 0.0, 0.0, 4.1, 0.22, 8.2)
    return True


def add_tree(world: ET.Element, name: str, kind: str, x: float, y: float, sc: float, yaw: float, lean: float = 0.0) -> None:
    """One tree. `lean` in radians: about 1.45 is a fallen tree."""
    tm = _el(world, "model", name=name)
    _el(tm, "static", "true")
    _el(tm, "pose", f"{x:.2f} {y:.2f} 0 {lean:g} 0 {yaw:.3f}")
    tl = _el(tm, "link", name="link")
    leaf_tex = "assets/textures/leaf_olive_albedo.png" if kind == "tree_b" else "assets/textures/leaf_broad_albedo.png"
    _add_pbr_visual(tl, "trunk", f"assets/meshes/{kind}_trunk.obj", "assets/cc0/eucalyptus_bark/albedo.jpg", normal_uri="assets/cc0/eucalyptus_bark/normal.jpg", roughness_uri="assets/cc0/eucalyptus_bark/roughness.jpg", scale=(sc, sc, sc))
    _add_pbr_visual(tl, "canopy", f"assets/meshes/{kind}_canopy.obj", leaf_tex, roughness=0.86, double_sided=True, scale=(sc, sc, sc))
    _add_cyl_collision(tl, "col_trunk", 0.0, 0.0, 2.5 * sc, 0.32 * sc, 5.0 * sc)


def build_world_sdf(
    world_dir: Path = WORLD_DIR,
    seed: int | None = None,
    rebuild_assets: bool = False,
    skip_staging: bool = False,
    fixed_people: list[tuple[float, float, float]] | None = None,
) -> tuple[ET.ElementTree, list[tuple[float, float, float]], bool, bool, bool]:
    """Assemble the complete SDF XML tree, integrating Helium staging, surroundings, and bales."""
    ensure_assets(world_dir, force=rebuild_assets)
    specs = _layout_specs()
    obstacles = collect_obstacles(specs)
    people = list(fixed_people) if fixed_people is not None else sample_people(obstacles, count=NUM_SURVIVORS, seed=seed)

    sdf = ET.Element("sdf", version="1.11")
    world = _el(sdf, "world", name="nidar_field")

    # Core Gazebo Harmonic physics & rendering systems
    phys = _el(world, "physics", name="1ms", type="ignored")
    _el(phys, "max_step_size", "0.004")
    _el(phys, "real_time_factor", "1.0")
    _el(world, "plugin", filename="gz-sim-physics-system", name="gz::sim::systems::Physics")
    sensors_pl = _el(world, "plugin", filename="gz-sim-sensors-system", name="gz::sim::systems::Sensors")
    _el(sensors_pl, "render_engine", "ogre2")
    _el(world, "plugin", filename="gz-sim-scene-broadcaster-system", name="gz::sim::systems::SceneBroadcaster")
    _el(world, "plugin", filename="gz-sim-user-commands-system", name="gz::sim::systems::UserCommands")

    # WGS84 origin matching sim/field_vit.kml (12.9693861, 79.1641500), VIT Vellore
    sph = _el(world, "spherical_coordinates")
    _el(sph, "surface_model", "EARTH_WGS84")
    _el(sph, "world_frame_orientation", "ENU")
    _el(sph, "latitude_deg", "12.9693861")
    _el(sph, "longitude_deg", "79.1641500")
    _el(sph, "elevation", "0.0")
    _el(sph, "heading_deg", "0.0")

    # Calibrated late-morning daylight: crisp 48 deg sun shadows, cool fill, blue-grey sky with soft clouds
    scene = _el(world, "scene")
    _el(scene, "ambient", "0.30 0.36 0.45 1")
    _el(scene, "background", "0.52 0.72 0.90 1")
    _el(scene, "shadows", "true")
    _el(scene, "grid", "false")
    _el(scene, "origin_visual", "false")
    sky = _el(scene, "sky")
    _el(sky, "time", "11.2")
    _el(sky, "sunrise", "5.8")
    _el(sky, "sunset", "19.0")
    clouds = _el(sky, "clouds")
    _el(clouds, "speed", "0.12")
    _el(clouds, "direction", "0.4")
    _el(clouds, "humidity", "0.22")
    _el(clouds, "mean_size", "0.40")
    _el(clouds, "ambient", "0.86 0.90 0.96 1")
    fog = _el(scene, "fog")
    _el(fog, "color", "0.74 0.82 0.90 1")
    _el(fog, "type", "linear")
    _el(fog, "start", "900")
    _el(fog, "end", "3600")

    # Single warm directional sun at ~48 deg elevation (arcsin(0.743) = 48.0 deg)
    sun = _el(world, "light", type="directional", name="sun")
    _el(sun, "cast_shadows", "true")
    _el(sun, "pose", "0 0 100 0 0 0")
    _el(sun, "diffuse", "1.0 0.96 0.89 1")
    _el(sun, "specular", "0.18 0.17 0.15 1")
    _el(sun, "intensity", "1.65")
    _el(sun, "direction", "-0.390 0.548 -0.743")

    # 1. Level arena ground (z=0.0, 88 continuous baked chunks with guard pixels & inset UVs)
    arena = _el(world, "model", name="arena_ground")
    _el(arena, "static", "true")
    arena_link = _el(arena, "link", name="link")
    col = _el(arena_link, "collision", name="ground_collision")
    geom = _el(col, "geometry")
    plane = _el(geom, "plane")
    _el(plane, "normal", "0 0 1")
    _el(plane, "size", "440 300")
    for iy in range(ARENA_NY):
        for ix in range(ARENA_NX):
            tag = f"arena_c{ix}_{iy}"
            _add_pbr_visual(
                arena_link,
                f"vis_{tag}",
                f"assets/meshes/{tag}.obj",
                f"assets/textures/{tag}_albedo.jpg",
                normal_uri=f"assets/textures/{tag}_normal.jpg",
                roughness_uri=f"assets/textures/{tag}_roughness.jpg",
                metalness=0.0,
            )

    # 2. Outer rolling surroundings terrain (16 continuous chunks matching arena border)
    surr = _el(world, "model", name="surroundings_terrain")
    _el(surr, "static", "true")
    surr_link = _el(surr, "link", name="link")
    for iy in range(SURR_NY):
        for ix in range(SURR_NX):
            tag = f"surr_c{ix}_{iy}"
            _add_pbr_visual(
                surr_link,
                f"vis_{tag}",
                f"assets/meshes/{tag}.obj",
                f"assets/textures/{tag}_albedo.jpg",
                normal_uri=f"assets/textures/{tag}_normal.jpg",
                roughness=0.92,
                metalness=0.0,
            )

    # 3. Perimeter Fence ([-200, 200] x [-6, 244]) with 12m opening at x=0, y=-6
    fence = _el(world, "model", name="perimeter_fence")
    _el(fence, "static", "true")
    fence_link = _el(fence, "link", name="link")
    _add_pbr_visual(fence_link, "posts", "assets/meshes/fence_posts.obj", "assets/textures/galv_albedo.png", roughness=0.52, metalness=0.65)
    _add_pbr_visual(fence_link, "rails", "assets/meshes/fence_rails.obj", "assets/textures/galv_albedo.png", roughness=0.48, metalness=0.72)
    _add_pbr_visual(fence_link, "chainlink", "assets/meshes/fence_mesh.obj", "assets/textures/fence_mesh_albedo.png", roughness=0.45, metalness=0.70, double_sided=True)
    _add_box_collision(fence_link, "col_sw", -103.0, -6.0, 0.92, 194.0, 0.12, 1.85)
    _add_box_collision(fence_link, "col_se", 103.0, -6.0, 0.92, 194.0, 0.12, 1.85)
    _add_box_collision(fence_link, "col_n", 0.0, 244.0, 0.92, 400.0, 0.12, 1.85)
    _add_box_collision(fence_link, "col_w", -200.0, 119.0, 0.92, 0.12, 250.0, 1.85)
    _add_box_collision(fence_link, "col_e", 200.0, 119.0, 0.92, 0.12, 250.0, 1.85)

    # 4. Varied Sparse Structures + Helium bales.add_bale integration
    bales_mod = None
    bales_integrated = False
    bales_path = world_dir / "bales.py"
    if not skip_staging and bales_path.exists():
        try:
            bales_mod = importlib.import_module("sim.world.bales")
        except ImportError:
            bales_mod = importlib.import_module("bales")
    for st in specs["structures"]:
        ok = _add_structure_model(world, st, bales_mod=bales_mod)
        if st["kind"] in ("hay_group", "hay_pair") and ok:
            bales_integrated = True

    # 5. Patchy Interior Trees & Shrubs + Grass Tuft Clusters
    for idx, (kind, tx, ty, sc, yaw, _r) in enumerate(specs["interior_trees"]):
        add_tree(world, f"arena_tree_{idx}", kind, tx, ty, sc, yaw)

    bushes_model = _el(world, "model", name="arena_bushes")
    _el(bushes_model, "static", "true")
    bushes_link = _el(bushes_model, "link", name="link")
    for idx, (kind, bx, by, sc, yaw, _r) in enumerate(specs["interior_bushes"]):
        _add_pbr_visual(
            bushes_link,
            f"bush_{idx}",
            f"assets/meshes/{kind}.obj",
            "assets/textures/bush_albedo.png",
            roughness=0.88,
            double_sided=True,
            scale=(sc, sc, sc),
            pose=f"{bx:.2f} {by:.2f} 0 0 0 {yaw:.3f}",
        )

    tufts_model = _el(world, "model", name="arena_grass_tufts")
    _el(tufts_model, "static", "true")
    tufts_link = _el(tufts_model, "link", name="link")
    for idx, (kind, tx, ty, sc, yaw) in enumerate(specs["tuft_patches"]):
        if "dry" in kind:
            tex = "assets/textures/tuft_dry_albedo.png"
        elif "mixed" in kind:
            tex = "assets/textures/tuft_mixed_albedo.png"
        else:
            tex = "assets/textures/tuft_green_albedo.png"
        _add_pbr_visual(
            tufts_link,
            f"tuft_{idx}",
            f"assets/meshes/{kind}.obj",
            tex,
            roughness=0.90,
            double_sided=True,
            cast_shadows=False,
            scale=(sc, sc, sc),
            pose=f"{tx:.2f} {ty:.2f} 0 0 0 {yaw:.3f}",
        )

    # 6. Integrate Helium surroundings.add_surroundings(world) if present
    surroundings_integrated = False
    surroundings_path = world_dir / "surroundings.py"
    if not skip_staging and surroundings_path.exists():
        try:
            surr_mod = importlib.import_module("sim.world.surroundings")
        except ImportError:
            surr_mod = importlib.import_module("surroundings")
        if hasattr(surr_mod, "add_surroundings"):
            surr_mod.add_surroundings(world)
            surroundings_integrated = True

    # 7. Integrate Helium staging.add_staging(world, people) if present
    staging_integrated = False
    staging_path = world_dir / "staging.py"
    if not skip_staging and staging_path.exists():
        try:
            staging_mod = importlib.import_module("sim.world.staging")
        except ImportError:
            staging_mod = importlib.import_module("staging")
        if hasattr(staging_mod, "add_staging"):
            staging_mod.add_staging(world, people)
            staging_integrated = True

    tree = ET.ElementTree(sdf)
    ET.indent(tree, space="  ")
    return tree, people, staging_integrated, surroundings_integrated, bales_integrated


def write_world(
    out_path: Path = WORLD_DIR / "world.sdf",
    truth_path: Path = WORLD_DIR / "ground_truth.json",
    seed: int | None = None,
    rebuild_assets: bool = False,
    skip_staging: bool = False,
    fixed_people: list[tuple[float, float, float]] | None = None,
) -> dict:
    """Generate and save world SDF and separate ground-truth JSON."""
    tree, people, staging_integrated, surroundings_integrated, bales_integrated = build_world_sdf(
        world_dir=out_path.parent,
        seed=seed,
        rebuild_assets=rebuild_assets,
        skip_staging=skip_staging,
        fixed_people=fixed_people,
    )
    out_path.parent.mkdir(parents=True, exist_ok=True)
    tree.write(out_path, encoding="utf-8", xml_declaration=True)

    truth_payload = {
        "note": "Simulation evaluation truth only. Never feed to drone/ or gcs/ applications.",
        "seed": seed,
        "staging_integrated": staging_integrated,
        "surroundings_integrated": surroundings_integrated,
        "bales_integrated": bales_integrated,
        "survivors": [
            {"id": idx + 1, "x": x, "y": y, "yaw_radians": yaw}
            for idx, (x, y, yaw) in enumerate(people)
        ],
    }
    truth_path.write_text(json.dumps(truth_payload, indent=2) + "\n", encoding="utf-8")
    return {
        "world_sdf": str(out_path),
        "ground_truth": str(truth_path),
        "staging_integrated": staging_integrated,
        "surroundings_integrated": surroundings_integrated,
        "bales_integrated": bales_integrated,
        "num_people": len(people),
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Generate NIDAR RescueSwarm Gazebo Harmonic world SDF")
    parser.add_argument("--seed", type=int, default=None, help="Optional PRNG seed for deterministic replay")
    parser.add_argument("--poses-json", type=Path, default=None, help="Optional truth JSON to replay exact survivor poses")
    parser.add_argument("--out", type=Path, default=WORLD_DIR / "world.sdf", help="Output SDF file path")
    parser.add_argument("--truth", type=Path, default=WORLD_DIR / "ground_truth.json", help="Output ground-truth JSON path")
    parser.add_argument("--rebuild-assets", action="store_true", help="Regenerate procedural textures and meshes")
    parser.add_argument("--no-staging", action="store_true", help="Skip staging.add_staging even if staging.py exists")
    args = parser.parse_args(argv)

    fixed_people = None
    if args.poses_json is not None:
        raw = json.loads(args.poses_json.read_text(encoding="utf-8"))
        fixed_people = [(float(s["x"]), float(s["y"]), float(s["yaw_radians"])) for s in raw["survivors"]]

    result = write_world(
        out_path=args.out,
        truth_path=args.truth,
        seed=args.seed,
        rebuild_assets=args.rebuild_assets,
        skip_staging=args.no_staging,
        fixed_people=fixed_people,
    )
    print(json.dumps(result, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
