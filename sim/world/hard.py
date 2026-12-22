"""The limit-test world: the same 10 ha field, a day after a cyclone.

    python -m sim.world.hard        writes hard.sdf, hard_truth.json and hard_assets/ (all ignored by git)

On top of the normal world: a flood channel, mud, a broken hamlet, an orchard, crops, animals and decoys, low evening sun
and gusty wind. The survivors wear ordinary dull clothes and lie in the places where a drone misses them.
Mud, water, tracks and long shadows are painted into the ground pictures, so they cost no rendering time.
"""

from __future__ import annotations

import json
import math
import xml.etree.ElementTree as ET

import cv2
import numpy as np

from sim.world.assets import ARENA_NX, ARENA_NY, ARENA_X0, ARENA_X1, ARENA_Y0, ARENA_Y1
from sim.world.generate import WORLD_DIR, _add_box_collision, _add_pbr_visual, _el, _layout_specs, add_tree, build_world_sdf
from sim.world.staging import _load_manifest
from sim.world.staging_assets.geom_lib import SubMesh, add_box, add_cylinder, add_ellipsoid, add_sheet_grid, rotation_matrix_xyz

OUT = WORLD_DIR / "hard_assets"
SUN = np.array([0.72, 0.42, -0.55])  # 33 degrees above the horizon
WIND_MPS = 6.0
PX = 10  # pixels per metre of the painted masks

# x, y, yaw, colour of the jacket, why it is hard
SURVIVORS = [
    (196.5, 240.5, 2.36, (0.36, 0.27, 0.18), "brown, in the far corner, 3.5 m from two fences"),
    (-3.0, 128.0, 0.40, (0.30, 0.24, 0.17), "covered in mud on the flood bank, on the seam between the two scouts"),
    (-60.0, 90.0, 0.00, (0.42, 0.43, 0.43), "grey, 6 m from the next person (merge distance is 5 m)"),
    (-54.0, 90.0, 3.14, (0.27, 0.31, 0.19), "olive, 6 m from the next person (merge distance is 5 m)"),
    (-160.0, 55.4, 1.57, (0.22, 0.34, 0.15), "green, between two rows of the crop"),
    (112.6, 152.0, 0.60, (0.12, 0.15, 0.27), "dark blue, at the edge of a tree crown in its shadow"),
    (-90.5, 193.0, -0.80, (0.48, 0.45, 0.40), "dusty, in the rubble of a collapsed house"),
    (60.0, 215.0, 1.57, (0.60, 0.17, 0.13), "red, legs under a blue tarpaulin"),
    (2.0, 17.5, -1.57, (0.78, 0.78, 0.74), "white, beside the pad and the waiting point of the X8"),
    (-196.5, -2.0, -0.79, (0.16, 0.17, 0.18), "black, in the near corner, 4 m from the fence"),
]
CHANNEL = [(-222, 178), (-150, 128), (-90, 122), (-40, 138), (20, 100), (80, 78), (150, 70), (222, 52)]
HOUSES = [  # x, y, yaw, length, width, state
    (-132, 204, 0.3, 8, 5, "tin"), (-114, 223, -0.2, 7, 5, "thatch"), (-98, 196, 0.9, 9, 6, "collapsed"),
    (-80, 219, 0.1, 7, 5, "tin"), (-58, 207, -0.5, 8, 5, "collapsed"), (-119, 184, 1.3, 7, 4.5, "thatch"),
]
CROPS = [(-192, -128, 30, 80), (22, 88, 16, 48)]  # x0, x1, y0, y1
ROW_M = 1.2
ORCHARD = [(x, y) for x in range(100, 161, 10) for y in range(132, 176, 10) if (x, y) not in {(150, 142), (140, 152)}]
FALLEN = [("tree_a", -30, 74, 0.7), ("tree_b", 104, 60, 2.6), ("tree_a", -150, 170, 4.0), ("tree_b", 30, 182, 5.3)]
TRACKS = [[(6, 14), (14, 60), (-20, 100), (-70, 170), (-95, 208)], [(14, 60), (90, 100), (132, 92)]]
COWS = [(-22, 196, 0.4, 0), (-15, 203, 2.0, 1), (-28, 207, 4.4, 1), (-12, 190, 5.5, 0), (176, 110, 1.1, 1), (168, 116, 3.0, 0)]
GOATS = [(98, 112, 0.2), (100, 115, 1.9), (103, 110, 4.0), (95, 116, 2.8), (-44, 48, 0.9), (-41, 51, 3.5)]
# Things that look like a person from above, and are none
DECOYS = [
    ("clothes laid out to dry", 40.0, 150.0, 0.5, (0.65, 0.15, 0.35)), ("clothes laid out to dry", -20.0, 58.0, 2.2, (0.20, 0.30, 0.62)),
    ("clothes laid out to dry", 124.0, 14.0, 4.0, (0.80, 0.78, 0.70)), ("fallen scarecrow", -176.0, 68.0, 1.1, (0.70, 0.45, 0.12)),
    ("standing scarecrow", 52.0, 31.0, 0.3, (0.62, 0.24, 0.12)),
]
TARPS = [(60.0, 213.6, 1.62, 3.0, 2.3, (0.07, 0.24, 0.62)), (-104, 206, 0.4, 4.0, 3.0, (0.85, 0.42, 0.08)),
         (-70, 200, 2.0, 5.0, 3.2, (0.07, 0.24, 0.62)), (24, 72, 1.0, 3.5, 2.5, (0.72, 0.72, 0.70))]


def noise(shape: tuple[int, int], rng: np.random.Generator, *cells_m: float) -> np.ndarray:
    """Smooth noise from -1 to 1 with patches of these sizes in metres."""
    total = np.zeros(shape, np.float32)
    for k, size in enumerate(cells_m):
        grid = rng.uniform(-1, 1, [max(2, int(n / PX / size)) for n in shape]).astype(np.float32)
        total += cv2.resize(grid, shape[::-1], interpolation=cv2.INTER_CUBIC) * 0.6**k
    return total / sum(0.6**k for k in range(len(cells_m)))


def pixels(points) -> np.ndarray:
    return np.round([[(x - ARENA_X0) * PX, (ARENA_Y1 - y) * PX] for x, y in points]).astype(np.int32)


def painted_masks(rng: np.random.Generator) -> dict[str, np.ndarray]:
    """How much water, mud, crop and shadow there is, from 0 to 1, for the whole field. North is up."""
    shape = (int((ARENA_Y1 - ARENA_Y0) * PX), int((ARENA_X1 - ARENA_X0) * PX))
    line = np.full(shape, 255, np.uint8)
    cv2.polylines(line, [pixels(CHANNEL)], False, 0, 1)
    away = cv2.distanceTransform(line, cv2.DIST_L2, 5) / PX
    rough = noise(shape, rng, 30, 12, 4, 1.2)
    puddles = noise(shape, rng, 22, 9, 3)
    water = np.maximum(np.clip((5.5 + 5 * rough - away) * 1.6, 0, 1), np.clip((puddles - 0.62) * 9, 0, 1))
    tracks = np.zeros(shape, np.uint8)
    for path in TRACKS:
        for side in (-0.8, 0.8):
            cv2.polylines(tracks, [pixels([(x + side, y) for x, y in path])], False, 255, 5)
    mud = np.clip((13 + 9 * rough - away) / 7, 0, 1)
    for x, y, *_ in HOUSES:
        spot = np.zeros(shape, np.uint8)
        cv2.circle(spot, tuple(map(int, pixels([(x, y)])[0])), 8 * PX, 255, -1)
        mud = np.maximum(mud, cv2.GaussianBlur(spot, (0, 0), 3 * PX) / 255 * (0.8 + 0.5 * rough))
    mud = np.clip(np.maximum(mud, cv2.GaussianBlur(tracks, (0, 0), 2.5) / 255 * 0.9) + (puddles - 0.45) * 1.2 * (puddles > 0.45), 0, 1)

    crop = np.zeros(shape, np.float32)
    ys = (ARENA_Y1 - (np.arange(shape[0]) + 0.5) / PX)[:, None] + 0.22 * noise(shape, rng, 9, 3)
    for x0, x1, y0, y1 in CROPS:
        (c0, r0), (c1, r1) = pixels([(x0, y1), (x1, y0)])
        crop[r0:r1, c0:c1] = np.clip(0.5 + 1.3 * np.cos(2 * np.pi * (ys[r0:r1, c0:c1] - y0) / ROW_M), 0, 1)
    crop *= np.clip(1.6 + 1.6 * noise(shape, rng, 8, 2, 0.6), 0, 1)

    shade = np.zeros(shape, np.uint8)
    drift = -SUN[:2] / SUN[2]  # metres that a shadow moves for each metre of height

    def block(x, y, yaw, length, width, height):
        c, s = math.cos(yaw), math.sin(yaw)
        base = [(x + u * c - v * s, y + u * s + v * c) for u in (-length / 2, length / 2) for v in (-width / 2, width / 2)]
        top = [(px + drift[0] * height, py + drift[1] * height) for px, py in base]
        cv2.fillConvexPoly(shade, cv2.convexHull(pixels(base + top)), 255)

    def crown(x, y, radius, height):
        cv2.line(shade, *map(lambda p: tuple(map(int, p)), pixels([(x, y), (x + drift[0] * height, y + drift[1] * height)])), 255, 4)
        for _ in range(26):
            a, r = rng.uniform(0, math.tau), radius * math.sqrt(rng.uniform(0, 0.8))
            h = height * rng.uniform(0.7, 1.1)
            spot = pixels([(x + r * math.cos(a) + drift[0] * h, y + r * math.sin(a) + drift[1] * h)])[0]
            cv2.circle(shade, tuple(map(int, spot)), int(radius * rng.uniform(0.15, 0.34) * PX), 255, -1)

    specs = _layout_specs()
    height = {"tree_a": 6.6, "tree_b": 8.2, "tree_c": 4.0}
    for kind, x, y, scale, _yaw, radius in specs["interior_trees"]:
        crown(x, y, radius * scale, height[kind] * scale)
    for x, y in ORCHARD:
        crown(x, y, 2.3, height["tree_c"])
    for _kind, x, y, scale, _yaw, _r in specs["interior_bushes"]:
        crown(x, y, 0.8 * scale, 0.8 * scale)
    for x, y, yaw, length, width, state in HOUSES:
        block(x, y, yaw, length, width, 1.2 if state == "collapsed" else 3.2)
    size = {"shed": (6.9, 4.7, 2.9), "container": (6, 2.4, 2.75), "ruin": (4.6, 3.8, 2.0), "tower": (2, 2, 4.3), "mast": (0.2, 0.2, 8)}
    for st in specs["structures"]:
        if st["kind"] in size:
            block(st["x"], st["y"], st["yaw"], *size[st["kind"]])
    for x, y, yaw, *_ in SURVIVORS:
        block(x, y, yaw, 0.5, 1.6, 0.3)
    for x, y, yaw, lying in COWS:
        block(x, y, yaw, 1.9, 0.6, 0.8 if lying else 1.4)
    for x, y, yaw in GOATS:
        block(x, y, yaw, 0.9, 0.3, 0.7)
    shade = cv2.GaussianBlur(shade, (0, 0), 1.6) / 255
    return {"water": water, "mud": mud * (1 - water), "crop": crop * (1 - water) * (1 - mud), "shade": shade, "ripple": rough}


def paint_ground(rng: np.random.Generator) -> None:
    masks = painted_masks(rng)
    mud_photo = cv2.imread(str(WORLD_DIR / "assets/cc0/brown_mud_dry/albedo.jpg"))
    mud_photo = cv2.resize(mud_photo, (512, 512), interpolation=cv2.INTER_AREA)
    cw, ch = (ARENA_X1 - ARENA_X0) / ARENA_NX, (ARENA_Y1 - ARENA_Y0) / ARENA_NY
    (OUT / "textures").mkdir(parents=True, exist_ok=True)
    for iy in range(ARENA_NY):
        for ix in range(ARENA_NX):
            name = f"arena_c{ix}_{iy}_albedo.jpg"
            ground = cv2.imread(str(WORLD_DIR / "assets/textures" / name)).astype(np.float32)
            n = len(ground)  # 1024 or 2048
            mud_tile = np.tile(mud_photo, (n // 512, n // 512, 1)).astype(np.float32) * 0.72
            # 4 of 1024 pixels on every side are outside the square (inset UVs)
            edge, inner = n * 4 / 1024, n * 1016 / 1024
            to_mask = np.float32([[cw * PX / inner, 0, (ix * cw - edge * cw / inner) * PX],
                                  [0, ch * PX / inner, ((ARENA_NY - 1 - iy) * ch - edge * ch / inner) * PX]])
            m = {k: cv2.warpAffine(v.astype(np.float32), to_mask, (n, n), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP,
                                   borderMode=cv2.BORDER_REPLICATE)[..., None] for k, v in masks.items()}
            grain = rng.normal(1, 0.05, (n, n, 1)).astype(np.float32)
            crop = np.float32([38, 88, 62]) * (0.8 + 0.4 * rng.random((n, n, 1), np.float32))
            water = np.float32([88, 108, 118]) * (1 + 0.22 * m["ripple"])
            ground = ground * (1 - 0.92 * m["mud"]) + mud_tile * grain * 0.92 * m["mud"]
            ground = ground * (1 - 0.8 * m["crop"]) + crop * 0.8 * m["crop"]
            ground = ground * (1 - 0.985 * m["water"]) + water * 0.985 * m["water"]
            ground *= 1 - 0.58 * m["shade"]
            cv2.imwrite(str(OUT / "textures" / name), np.clip(ground, 0, 255).astype(np.uint8), [cv2.IMWRITE_JPEG_QUALITY, 90])
            for kind, smooth in (("normal", (255, 128, 128)), ("roughness", (60, 60, 60))):  # water is flat and shiny
                file = name.replace("albedo", kind)
                old = cv2.imread(str(WORLD_DIR / "assets/textures" / file)).astype(np.float32)
                wet = cv2.resize(m["water"], old.shape[1::-1])[..., None]
                cv2.imwrite(str(OUT / "textures" / file), (old * (1 - wet) + np.float32(smooth) * wet).astype(np.uint8))


class Batch:
    """All things of one material in one mesh, so that hundreds of planks are one draw call."""

    def __init__(self, link: ET.Element):
        self.link, self.meshes = link, {}

    def __getitem__(self, material: str) -> SubMesh:
        return self.meshes.setdefault(material, SubMesh(material, smooth=False))

    def write(self) -> None:
        for name, mesh in self.meshes.items():
            mesh.write_obj(OUT / "meshes" / f"{name}.obj")
            uri = f"hard_assets/meshes/{name}.obj"
            if (WORLD_DIR / "assets/cc0" / name).is_dir():
                photo = f"assets/cc0/{name}"
                _add_pbr_visual(self.link, name, uri, f"{photo}/albedo.jpg", normal_uri=f"{photo}/normal.jpg", double_sided=True)
            else:
                visual = _el(self.link, "visual", name=name)
                _el(_el(_el(visual, "geometry"), "mesh"), "uri", uri)
                paint(visual, PAINTS[name])


PAINTS = {"cow_white": (0.72, 0.68, 0.60), "cow_brown": (0.35, 0.20, 0.11), "goat_black": (0.08, 0.07, 0.07), "wall_mud": (0.52, 0.40, 0.28),
          "wall_lime": (0.70, 0.68, 0.60), "car_white": (0.75, 0.76, 0.77), "glass": (0.05, 0.06, 0.07), "straw": (0.60, 0.48, 0.24)}


def paint(visual: ET.Element, colour) -> None:
    """One plain matt colour instead of the present material."""
    old = visual.find("material")
    if old is not None:
        visual.remove(old)
    material = _el(visual, "material")
    rgba = " ".join(f"{c:.3f}" for c in colour) + " 1"
    _el(material, "ambient", rgba)
    _el(material, "diffuse", rgba)
    _el(material, "double_sided", "true")
    metal = _el(_el(material, "pbr"), "metal")
    _el(metal, "roughness", "0.92")
    _el(metal, "metalness", "0")


def add_village(world: ET.Element, rng: np.random.Generator) -> None:
    model = _el(world, "model", name="storm_village")
    _el(model, "static", "true")
    link = _el(model, "link", name="link")
    batch = Batch(link)

    def at(x, y, yaw, local, tilt=(0.0, 0.0)):
        turn = rotation_matrix_xyz(0, 0, yaw)
        return np.array([x, y, 0]) + turn @ np.array(local, float), turn @ rotation_matrix_xyz(*tilt, 0)

    def scatter(material, x, y, radius, count, size, lift=0.0):
        for _ in range(count):
            a, r = rng.uniform(0, math.tau), radius * math.sqrt(rng.random())
            box = [s * rng.uniform(0.5, 1.3) for s in size]
            where = (x + r * math.cos(a), y + r * math.sin(a), box[2] / 2 + lift * rng.random())
            add_box(batch[material], box, where, rotation_matrix_xyz(rng.uniform(-0.25, 0.25), rng.uniform(-0.25, 0.25), rng.uniform(0, math.tau)), 0.6)

    for k, (x, y, yaw, length, width, state) in enumerate(HOUSES):
        broken = state == "collapsed"
        wall = "wall_lime" if state == "tin" else "wall_mud"
        for local, size in [((0, width / 2, 0), (length, 0.25)), ((0, -width / 2, 0), (length, 0.25)),
                            ((length / 2, 0, 0), (0.25, width)), ((-length / 2, 0, 0), (0.25, width))]:
            high = rng.uniform(0.3, 1.4) if broken else 2.4
            centre, turn = at(x, y, yaw, (local[0], local[1], high / 2))
            add_box(batch[wall], (*size, high), centre, turn)
        roof = "thatch_roof_angled" if state == "thatch" else "rusty_corrugated_iron"
        if broken:
            for u, v, z, tilt in [(-1.6, 0.4, 0.8, (0.35, 0.22)), (1.8, -0.7, 0.55, (-0.25, -0.18)), (3.6, 2.8, 0.25, (0.08, 0.05))]:
                centre, turn = at(x, y, yaw + rng.uniform(-0.3, 0.3), (u, v, z), tilt)
                add_box(batch[roof], (length * 0.42, width * 0.6, 0.05), centre, turn, 0.4)
            scatter("brushed_concrete_2", x, y, 5.5, 60, (0.45, 0.35, 0.22), 0.3)
            scatter("brown_planks_04", x, y, 6.5, 22, (1.9, 0.14, 0.07), 0.5)
        else:
            for side in (-1, 1):
                centre, turn = at(x, y, yaw, (0, side * width * 0.29, 2.95), (-side * 0.42, 0))
                add_box(batch[roof], (length + 0.9, width * 0.66, 0.12 if state == "thatch" else 0.04), centre, turn, 0.4)
            scatter("brown_planks_04", x + 6, y - 5, 3, 7, (1.6, 0.12, 0.06))
        _add_box_collision(link, f"house_{k}", x, y, 0.5 if broken else 1.6, length, width, 1.0 if broken else 3.2, yaw)

    # What the water carried along the channel, and straw rows of the crops
    for (x0, y0), (x1, y1) in zip(CHANNEL[1:-2], CHANNEL[2:-1]):
        for t in np.linspace(0, 1, 5):
            x, y = x0 + (x1 - x0) * t, y0 + (y1 - y0) * t + rng.choice([-9, 9])
            scatter("brown_planks_04", x, y, 3.5, 5, (1.8, 0.16, 0.08))
            scatter("rusty_corrugated_iron", x, y, 4, 1, (1.5, 0.9, 0.03))
            log = rng.uniform(0, math.tau)
            add_cylinder(batch["eucalyptus_bark"], (x, y, 0.16), (x + 1.8 * math.cos(log), y + 1.8 * math.sin(log), 0.14), 0.17, 0.12, 8)

    for x, y, yaw, lying in COWS:
        skin, z = batch["cow_brown" if lying else "cow_white"], 0.42 if lying else 1.0
        for radii, local in [((0.85, 0.34, 0.38), (0, 0, z)), ((0.34, 0.17, 0.2), (0.95, 0.05, z + 0.25)), ((0.26, 0.12, 0.13), (1.3, 0.12, z + 0.3))]:
            centre, turn = at(x, y, yaw, local)
            add_ellipsoid(skin, radii, centre, turn, 8, 12)
        for u in (-0.6, 0.6):
            for v in (-0.2, 0.2):
                foot, hip = at(x, y, yaw, (u, v * (2.6 if lying else 1), 0.06))[0], at(x, y, yaw, (u, v, z - 0.1))[0]
                add_cylinder(skin, foot, hip, 0.07, 0.1, 6)
    for k, (x, y, yaw) in enumerate(GOATS):
        skin = batch["goat_black" if k % 2 else "cow_brown"]
        for radii, local in [((0.42, 0.15, 0.18), (0, 0, 0.52)), ((0.16, 0.08, 0.1), (0.5, 0.03, 0.72))]:
            centre, turn = at(x, y, yaw, local)
            add_ellipsoid(skin, radii, centre, turn, 7, 10)
        for u, v in ((-0.3, -0.1), (-0.3, 0.1), (0.3, -0.1), (0.3, 0.1)):
            add_cylinder(skin, at(x, y, yaw, (u, v, 0))[0], at(x, y, yaw, (u, v, 0.5))[0], 0.03, 0.05, 6)

    for x, y, yaw in [(-74, 176, 1.9), (22, 112, 0.6)]:  # cars that the water moved
        for name, size, local in [("car_white", (4.1, 1.7, 0.65), (0, 0, 0.62)), ("glass", (2.2, 1.5, 0.5), (-0.2, 0, 1.15)),
                                  ("car_white", (1.6, 1.42, 0.06), (-0.25, 0, 1.42))]:
            centre, turn = at(x, y, yaw, local, (0.07, 0.0))
            add_box(batch[name], size, centre, turn, bevel=0.12)
        _add_box_collision(link, f"car_{x}", x, y, 0.8, 4.1, 1.7, 1.5, yaw)
    batch.write()

    for k, (x, y, yaw, length, width, colour) in enumerate(TARPS):
        u, v = np.meshgrid(np.linspace(-0.5, 0.5, 12), np.linspace(-0.5, 0.5, 12))
        folds = 0.26 + 0.07 * np.sin(9 * u + 3 * v) + 0.05 * rng.normal(size=u.shape)
        mesh = SubMesh("tarp")
        add_sheet_grid(mesh, np.stack([u * length, v * width, folds * (1.15 - 2 * np.maximum(abs(u), abs(v)))], -1), double_sided=True)
        mesh.write_obj(OUT / "meshes" / f"tarp_{k}.obj")
        visual = _el(link, "visual", name=f"tarp_{k}")
        _el(visual, "pose", f"{x} {y} 0.02 0 0 {yaw}")
        _el(_el(_el(visual, "geometry"), "mesh"), "uri", f"hard_assets/meshes/tarp_{k}.obj")
        paint(visual, colour)


def add_plants(world: ET.Element, rng: np.random.Generator) -> None:
    from sim.world.assets import ObjBuilder

    plants = ObjBuilder()
    wet = CHANNEL
    for x0, x1, y0, y1 in CROPS:
        for y in np.arange(y0, y1, ROW_M):
            for x in np.arange(x0, x1, 1.1):
                if rng.random() < 0.72 and not any(math.hypot(x - p[0], y - p[1]) < 12 for p in wet) \
                        and not any(math.hypot(x - s[0], y - s[1]) < 0.9 for s in SURVIVORS):
                    plants.add_crossed_card(x + rng.normal(0, 0.1), y + rng.normal(0, 0.06), 0, 0.75, rng.uniform(0.4, 0.75),
                                            rng.uniform(0, math.pi), rng.uniform(0.3, 0.8), up_normal=True)
    plants.write(OUT / "meshes" / "crop.obj")
    model = _el(world, "model", name="crops")
    _el(model, "static", "true")
    _add_pbr_visual(_el(model, "link", name="link"), "crop", "hard_assets/meshes/crop.obj", "assets/textures/bush_albedo.png", double_sided=True)
    for k, (x, y) in enumerate(ORCHARD):
        add_tree(world, f"orchard_{k}", "tree_c", x, y, rng.uniform(0.9, 1.1), rng.uniform(0, math.tau))
    for k, (kind, x, y, yaw) in enumerate(FALLEN):
        add_tree(world, f"fallen_{k}", kind, x, y, 0.9, yaw, lean=1.45)


def add_decoys(world: ET.Element) -> None:
    looks = _load_manifest()["mannequins"]
    for k, (kind, x, y, yaw, colour) in enumerate(DECOYS):
        parts = {v["name"]: v["mesh"] for v in looks[f"mannequin_{k % 3 * 3 + 1:02d}"]["visuals"]}
        model = _el(world, "model", name=f"decoy_{k}")
        _el(model, "static", "true")
        _el(model, "pose", f"{x} {y} 0 0 0 {yaw}")
        link = _el(model, "link", name="link")
        flat, standing = kind.startswith("clothes"), kind.startswith("standing")
        for part, tint, shift in (("garment", colour, 0.0), ("pants", (0.25, 0.27, 0.33), 0.45 if flat else 0.0)):
            visual = _el(link, "visual", name=part)
            _el(visual, "pose", f"0 {shift} {1.3 if standing else 0.02} {-1.5 if standing else 0} 0 0")
            mesh = _el(_el(visual, "geometry"), "mesh")
            _el(mesh, "uri", parts[part])
            _el(mesh, "scale", f"1 1 {0.12 if flat else 0.7}")
            paint(visual, tint)
        if not flat:
            straw = _el(link, "visual", name="head")
            _el(straw, "pose", "0 0 2.0 0 0 0" if standing else "0 -0.75 0.15 0 0 0")
            _el(_el(_el(straw, "geometry"), "sphere"), "radius", "0.14")
            paint(straw, PAINTS["straw"])


def set_weather(world: ET.Element) -> None:
    scene, sun = world.find("scene"), world.find("light[@name='sun']")
    scene.find("ambient").text = "0.33 0.34 0.38 1"
    scene.find("shadows").text = sun.find("cast_shadows").text = "false"  # painted into the ground instead
    scene.find("sky/time").text = "17.6"
    scene.find("sky/clouds/humidity").text = "0.7"
    sun.find("diffuse").text = "1.0 0.84 0.64 1"
    sun.find("direction").text = " ".join(f"{v:.3f}" for v in SUN)
    _el(_el(world, "wind"), "linear_velocity", f"{WIND_MPS * 0.8:.2f} {WIND_MPS * 0.6:.2f} 0")
    # Gusts of about +-40 % over 7 s. sim/drones.py lets it push the 0.01 kg camera link of every drone: scale x mass x wind is
    # 0.2 N for each m/s, about the drag of an Iris
    world.append(ET.fromstring("""<plugin filename="gz-sim-wind-effects-system" name="gz::sim::systems::WindEffects">
      <force_approximation_scaling_factor>20</force_approximation_scaling_factor>
      <horizontal><magnitude><time_for_rise>8</time_for_rise><sin><amplitude_percent>0.4</amplitude_percent><period>7</period></sin>
        <noise type="gaussian"><mean>0</mean><stddev>0.3</stddev></noise></magnitude>
        <direction><time_for_rise>20</time_for_rise><sin><amplitude>12</amplitude><period>23</period></sin>
        <noise type="gaussian"><mean>0</mean><stddev>0.03</stddev></noise></direction></horizontal>
      <vertical><noise type="gaussian"><mean>0</mean><stddev>0.03</stddev></noise></vertical></plugin>"""))


def main() -> None:
    rng = np.random.default_rng(2026)
    tree, *_ = build_world_sdf(fixed_people=[s[:3] for s in SURVIVORS])
    world = tree.getroot().find("world")
    paint_ground(rng)
    for visual in world.iterfind("model[@name='arena_ground']/link/visual"):
        for picture in ("albedo_map", "normal_map", "roughness_map"):
            uri = visual.find(f"material/pbr/metal/{picture}")
            uri.text = uri.text.replace("assets/", "hard_assets/", 1)
    for k, (*_, colour, _why) in enumerate(SURVIVORS, 1):
        paint(world.find(f"model[@name='rescue_mannequin_{k:02d}']/link/visual[@name='vis_garment']"), colour)
    add_village(world, rng)
    add_plants(world, rng)
    add_decoys(world)
    set_weather(world)
    ET.indent(tree, space="  ")
    tree.write(WORLD_DIR / "hard.sdf", encoding="utf-8", xml_declaration=True)
    (WORLD_DIR / "hard_truth.json").write_text(json.dumps({
        "note": "Simulation evaluation truth only. Never feed to drone/ or gcs/ applications.",
        "survivors": [{"id": k, "x": x, "y": y, "yaw_radians": yaw, "case": why} for k, (x, y, yaw, _c, why) in enumerate(SURVIVORS, 1)],
        "decoys": [{"kind": kind, "x": x, "y": y} for kind, x, y, *_ in DECOYS]
        + [{"kind": "cow", "x": c[0], "y": c[1]} for c in COWS] + [{"kind": "goat", "x": g[0], "y": g[1]} for g in GOATS]
        + [{"kind": "tarpaulin", "x": t[0], "y": t[1]} for t in TARPS[1:]],
    }, indent=2) + "\n", encoding="utf-8")
    print("Wrote", WORLD_DIR / "hard.sdf")


if __name__ == "__main__":
    main()
