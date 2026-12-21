"""Procedural anatomical human-sized rescue mannequin generator (10 unique poses).

Each mannequin consists of 5 clean single-material OBJ sub-meshes:
  - garment (continuous matte magenta fabric: torso + collar + shoulder caps + sleeves)
  - pants   (realistic non-magenta trousers: hips + thighs + calves + knee joints)
  - skin    (head with brow/nose/jaw shaping, neck, sculpted hands with thumb)
  - hair    (varied sculpted hair cap or dark knit beanie)
  - boots   (asymmetric heel/sole/toe-box boots)

After posing, every mannequin is grounded to exact min_z = 0.000 m.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Dict, List, Sequence, Tuple

import numpy as np

from geom_lib import SubMesh, add_box, add_cylinder, add_ellipsoid, add_loft, make_ellipse_ring, normalize, rotation_matrix_xyz


def _rot_vec(v: Sequence[float], mat3: np.ndarray) -> np.ndarray:
    return np.asarray(v, dtype=np.float64) @ mat3.T


def _segment_loft(
    mesh: SubMesh,
    p0: np.ndarray,
    p1: np.ndarray,
    profiles: Sequence[Tuple[float, float, float]],
    up_hint: np.ndarray | None = None,
    n_seg: int = 14,
    super_p: float = 2.0,
    cap_start: bool = True,
    cap_end: bool = True,
) -> None:
    """Loft an anatomical elliptical limb/torso segment along p0 -> p1.

    profiles: sequence of (t in [0,1], rx_side, ry_frontback)
    """
    axis = p1 - p0
    length = float(np.linalg.norm(axis))
    if length < 1e-5:
        return
    z_ax = axis / length
    if up_hint is None:
        ref = np.array([0.0, 1.0, 0.0]) if abs(z_ax[1]) < 0.85 else np.array([1.0, 0.0, 0.0])
    else:
        ref = normalize(np.asarray(up_hint, dtype=np.float64))
        if abs(float(np.dot(z_ax, ref))) > 0.94:
            ref = np.array([1.0, 0.0, 0.0]) if abs(z_ax[0]) < 0.8 else np.array([0.0, 0.0, 1.0])
    x_ax = normalize(np.cross(ref, z_ax))
    y_ax = normalize(np.cross(z_ax, x_ax))
    mat3 = np.column_stack([x_ax, y_ax, z_ax])

    rings = []
    v_coords = []
    for t, rx, ry in profiles:
        c = p0 + axis * t
        rings.append(make_ellipse_ring(c, rx, ry, n_seg=n_seg, mat3=mat3, super_p=super_p))
        v_coords.append(t)
    add_loft(mesh, rings, v_coords=v_coords, cap_start=cap_start, cap_end=cap_end)


def _add_joint_sphere(mesh: SubMesh, center: np.ndarray, r: float, mat3: np.ndarray | None = None, squeeze: Tuple[float, float, float] = (1.0, 1.0, 1.0)) -> None:
    add_ellipsoid(mesh, (r * squeeze[0], r * squeeze[1], r * squeeze[2]), center=center, mat3=mat3, n_lat=8, n_lon=12)


def _add_head_and_hair(
    skin_mesh: SubMesh,
    hair_mesh: SubMesh,
    neck_base: np.ndarray,
    torso_mat: np.ndarray,
    head_rot: Tuple[float, float, float],
    scale: float,
    beanie: bool,
) -> None:
    """Build sculpted head, neck, subtle nose/jaw, ears, and hair cap or knit beanie."""
    hm = torso_mat @ rotation_matrix_xyz(*head_rot)
    # Neck bridging into upper torso
    neck_top = neck_base + _rot_vec([0.0, 0.0, 0.105 * scale], hm)
    _segment_loft(
        skin_mesh,
        neck_base - _rot_vec([0.0, 0.0, 0.03 * scale], torso_mat),
        neck_top,
        [(0.0, 0.062 * scale, 0.058 * scale), (0.5, 0.054 * scale, 0.054 * scale), (1.0, 0.056 * scale, 0.057 * scale)],
        up_hint=_rot_vec([0.0, 1.0, 0.0], hm),
        n_seg=14,
    )
    head_c = neck_top + _rot_vec([0.0, 0.012 * scale, 0.095 * scale], hm)

    # Sculpted cranium -> cheekbone -> jaw profile along local Z
    rings = []
    # (z_off, y_shift, rx, ry)
    prof = [
        (-0.100, 0.028, 0.030, 0.036),   # chin tip
        (-0.072, 0.018, 0.056, 0.068),   # lower jaw
        (-0.032, 0.008, 0.070, 0.086),   # cheekbones / midface
        (0.012, 0.000, 0.078, 0.095),    # brow / temples
        (0.056, -0.004, 0.076, 0.094),   # upper cranium
        (0.092, -0.006, 0.058, 0.072),   # crown curve
        (0.112, -0.006, 0.028, 0.036),   # top dome
    ]
    for z_o, y_s, rx, ry in prof:
        c = head_c + _rot_vec([0.0, y_s * scale, z_o * scale], hm)
        rings.append(make_ellipse_ring(c, rx * scale, ry * scale, n_seg=18, mat3=hm))
    add_loft(skin_mesh, rings, cap_start=True, cap_end=True)

    # Subtle nose ridge & ears
    nose_c = head_c + _rot_vec([0.0, 0.092 * scale, -0.008 * scale], hm)
    add_ellipsoid(skin_mesh, (0.013 * scale, 0.022 * scale, 0.024 * scale), center=nose_c, mat3=hm, n_lat=6, n_lon=8)
    for sx in (-1.0, 1.0):
        ear_c = head_c + _rot_vec([sx * 0.079 * scale, -0.008 * scale, 0.004 * scale], hm)
        add_ellipsoid(skin_mesh, (0.012 * scale, 0.022 * scale, 0.030 * scale), center=ear_c, mat3=hm, n_lat=6, n_lon=8)

    # Hair cap or knit beanie
    if beanie:
        b_rings = []
        b_prof = [
            (0.018, -0.004, 0.082, 0.099),
            (0.036, -0.005, 0.083, 0.100),   # folded cuff rim
            (0.042, -0.005, 0.079, 0.096),
            (0.082, -0.007, 0.070, 0.085),
            (0.114, -0.008, 0.046, 0.056),
            (0.130, -0.008, 0.018, 0.022),
        ]
        for z_o, y_s, rx, ry in b_prof:
            c = head_c + _rot_vec([0.0, y_s * scale, z_o * scale], hm)
            b_rings.append(make_ellipse_ring(c, rx * scale, ry * scale, n_seg=18, mat3=hm))
        add_loft(hair_mesh, b_rings, cap_start=False, cap_end=True)
    else:
        h_rings = []
        h_prof = [
            (-0.028, -0.030, 0.076, 0.072),
            (0.014, -0.018, 0.082, 0.088),
            (0.054, -0.010, 0.082, 0.098),
            (0.092, -0.008, 0.064, 0.078),
            (0.116, -0.006, 0.030, 0.038),
        ]
        for z_o, y_s, rx, ry in h_prof:
            c = head_c + _rot_vec([0.0, y_s * scale, z_o * scale], hm)
            h_rings.append(make_ellipse_ring(c, rx * scale, ry * scale, n_seg=16, mat3=hm))
        add_loft(hair_mesh, h_rings, cap_start=True, cap_end=True)


def _add_hand(skin_mesh: SubMesh, wrist: np.ndarray, forearm_dir: np.ndarray, side: float, scale: float) -> None:
    d = normalize(forearm_dir)
    up = np.array([0.0, 0.0, 1.0]) if abs(d[2]) < 0.85 else np.array([0.0, 1.0, 0.0])
    x_ax = normalize(np.cross(up, d))
    y_ax = normalize(np.cross(d, x_ax))
    mat = np.column_stack([x_ax, y_ax, d])
    palm_c = wrist + d * (0.072 * scale)
    add_ellipsoid(skin_mesh, (0.040 * scale, 0.020 * scale, 0.074 * scale), center=palm_c, mat3=mat, n_lat=7, n_lon=10)
    thumb_c = wrist + d * (0.046 * scale) + x_ax * (side * 0.038 * scale)
    add_ellipsoid(skin_mesh, (0.016 * scale, 0.014 * scale, 0.032 * scale), center=thumb_c, mat3=mat, n_lat=5, n_lon=8)


def _add_boot(boots_mesh: SubMesh, ankle: np.ndarray, shin_dir: np.ndarray, foot_fwd: np.ndarray, scale: float) -> None:
    """Sculpt realistic asymmetric heel/sole/toe-box boot."""
    fwd = normalize(foot_fwd)
    up = np.array([0.0, 0.0, 1.0]) if abs(fwd[2]) < 0.85 else -normalize(shin_dir)
    right = normalize(np.cross(fwd, up))
    up = normalize(np.cross(right, fwd))
    mat = np.column_stack([right, fwd, up])

    # Ankle cuff collar
    c_top = ankle + up * (0.032 * scale)
    c_bot = ankle - up * (0.055 * scale)
    add_cylinder(boots_mesh, c_bot, c_top, 0.054 * scale, 0.056 * scale, n_seg=12)

    # Heel + arch + toe box loft along foot forward axis
    p_heel = ankle - up * (0.056 * scale) - fwd * (0.052 * scale)
    p_toe = ankle - up * (0.056 * scale) + fwd * (0.195 * scale)
    _segment_loft(
        boots_mesh,
        p_heel,
        p_toe,
        [
            (0.0, 0.044 * scale, 0.040 * scale),
            (0.22, 0.050 * scale, 0.048 * scale),
            (0.48, 0.048 * scale, 0.044 * scale),
            (0.76, 0.054 * scale, 0.038 * scale),
            (1.0, 0.040 * scale, 0.024 * scale),
        ],
        up_hint=up,
        n_seg=12,
        super_p=2.6,
    )


def _build_mannequin_pose(cfg: Dict[str, object]) -> Tuple[Dict[str, SubMesh], Dict[str, object]]:
    """Build one posed anatomical human mannequin from a joint-angle spec dict."""
    scale = float(cfg["scale"])
    # Standing base frame: +Z up (head), +Y forward (chest/face), +X right side.
    # Pose rotates torso from standing into lying/seated/recovery orientation!
    torso_rot = rotation_matrix_xyz(*cfg["torso_rot"])
    pelvis = np.array([0.0, 0.0, 0.0])

    garment = SubMesh("garment", smooth=True)
    pants = SubMesh("pants", smooth=True)
    skin = SubMesh("skin", smooth=True)
    hair = SubMesh("hair", smooth=True)
    boots = SubMesh("boots", smooth=True)

    # Torso spine line (pelvis -> chest top -> neck base)
    torso_len = 0.54 * scale
    neck_base = pelvis + _rot_vec([0.0, 0.0, torso_len], torso_rot)
    # Continuous magenta upper garment: generous hip hem down past pelvis edge + full ribcage + broad shoulders
    garment_p0 = pelvis - _rot_vec([0.0, 0.0, 0.055 * scale], torso_rot)
    garment_p1 = neck_base + _rot_vec([0.0, 0.0, 0.022 * scale], torso_rot)
    _segment_loft(
        garment,
        garment_p0,
        garment_p1,
        [
            (0.00, 0.198 * scale, 0.136 * scale),  # jacket/shirt bottom hem (clears pants hip completely)
            (0.18, 0.180 * scale, 0.124 * scale),  # waist taper
            (0.45, 0.190 * scale, 0.128 * scale),  # lower ribcage
            (0.72, 0.216 * scale, 0.138 * scale),  # chest / pectorals
            (0.88, 0.232 * scale, 0.124 * scale),  # broad deltoid shoulders
            (1.00, 0.112 * scale, 0.088 * scale),  # collar neckline
        ],
        up_hint=_rot_vec([0.0, 1.0, 0.0], torso_rot),
        n_seg=24,
        super_p=2.3,
    )
    # Subtle collar ring or hoodie fold around neck base
    collar_c = neck_base + _rot_vec([0.0, -0.005 * scale, 0.015 * scale], torso_rot)
    add_ellipsoid(garment, (0.095 * scale, 0.090 * scale, 0.036 * scale), center=collar_c, mat3=torso_rot, n_lat=8, n_lon=14)
    if cfg.get("garment_style") == "hoodie":
        hood_c = neck_base + _rot_vec([0.0, -0.075 * scale, 0.025 * scale], torso_rot)
        add_ellipsoid(garment, (0.115 * scale, 0.068 * scale, 0.075 * scale), center=hood_c, mat3=torso_rot, n_lat=8, n_lon=12)

    # Head + hair/beanie
    _add_head_and_hair(
        skin,
        hair,
        neck_base,
        torso_rot,
        cfg["head_rot"],
        scale,
        beanie=bool(cfg.get("beanie", False)),
    )

    # Both arms: continuous magenta sleeves from shoulder caps -> elbows -> wrists!
    for side_key, side_sign in [("l_arm", -1.0), ("r_arm", 1.0)]:
        ua_rot, fa_rot = cfg[side_key]
        shoulder = pelvis + _rot_vec([side_sign * 0.212 * scale, 0.0, 0.464 * scale], torso_rot)
        # Shoulder cap seamlessly overlaps torso deltoid
        _add_joint_sphere(garment, shoulder, 0.068 * scale, torso_rot, (1.02, 0.98, 1.04))

        ua_mat = torso_rot @ rotation_matrix_xyz(*ua_rot)
        ua_dir = _rot_vec([0.0, 0.0, -1.0], ua_mat)
        elbow = shoulder + ua_dir * (0.295 * scale)
        _segment_loft(
            garment,
            shoulder,
            elbow,
            [
                (0.0, 0.068 * scale, 0.066 * scale),
                (0.45, 0.062 * scale, 0.058 * scale),
                (1.0, 0.054 * scale, 0.052 * scale),
            ],
            n_seg=14,
        )
        _add_joint_sphere(garment, elbow, 0.054 * scale)

        fa_mat = ua_mat @ rotation_matrix_xyz(*fa_rot)
        fa_dir = _rot_vec([0.0, 0.0, -1.0], fa_mat)
        wrist = elbow + fa_dir * (0.265 * scale)
        _segment_loft(
            garment,
            elbow,
            wrist,
            [
                (0.0, 0.054 * scale, 0.052 * scale),
                (0.4, 0.050 * scale, 0.048 * scale),
                (1.0, 0.040 * scale, 0.036 * scale),
            ],
            n_seg=12,
        )
        _add_hand(skin, wrist, fa_dir, side_sign, scale)

    # Pants pelvis block (overlaps cleanly inside wider garment bottom hem -> zero poke-through)
    hip_p0 = pelvis - _rot_vec([0.0, 0.0, 0.165 * scale], torso_rot)
    hip_p1 = pelvis + _rot_vec([0.0, 0.0, 0.025 * scale], torso_rot)
    _segment_loft(
        pants,
        hip_p0,
        hip_p1,
        [
            (0.0, 0.176 * scale, 0.116 * scale),
            (0.5, 0.174 * scale, 0.114 * scale),
            (1.0, 0.162 * scale, 0.106 * scale),
        ],
        up_hint=_rot_vec([0.0, 1.0, 0.0], torso_rot),
        n_seg=20,
        super_p=2.3,
    )

    # Legs (thighs -> knees -> calves -> boots)
    for leg_key, side_sign in [("l_leg", -1.0), ("r_leg", 1.0)]:
        th_rot, sh_rot, foot_yaw = cfg[leg_key]
        hip = pelvis + _rot_vec([side_sign * 0.102 * scale, 0.0, -0.095 * scale], torso_rot)
        _add_joint_sphere(pants, hip, 0.094 * scale)

        th_mat = torso_rot @ rotation_matrix_xyz(*th_rot)
        th_dir = _rot_vec([0.0, 0.0, -1.0], th_mat)
        knee = hip + th_dir * (0.415 * scale)
        _segment_loft(
            pants,
            hip,
            knee,
            [
                (0.0, 0.096 * scale, 0.098 * scale),
                (0.45, 0.088 * scale, 0.090 * scale),
                (1.0, 0.072 * scale, 0.074 * scale),
            ],
            up_hint=_rot_vec([0.0, 1.0, 0.0], th_mat),
            n_seg=16,
        )
        _add_joint_sphere(pants, knee, 0.072 * scale)

        sh_mat = th_mat @ rotation_matrix_xyz(*sh_rot)
        sh_dir = _rot_vec([0.0, 0.0, -1.0], sh_mat)
        ankle = knee + sh_dir * (0.405 * scale)
        _segment_loft(
            pants,
            knee,
            ankle,
            [
                (0.0, 0.070 * scale, 0.072 * scale),
                (0.35, 0.068 * scale, 0.072 * scale),
                (1.0, 0.052 * scale, 0.054 * scale),
            ],
            up_hint=_rot_vec([0.0, 1.0, 0.0], sh_mat),
            n_seg=14,
        )
        foot_mat = sh_mat @ rotation_matrix_xyz(0.0, 0.0, foot_yaw)
        foot_fwd = _rot_vec([0.0, 1.0, 0.0], foot_mat)
        _add_boot(boots, ankle, sh_dir, foot_fwd, scale)

    # Ground entire mannequin so lowest point sits cleanly on z = 0.000
    parts = {"garment": garment, "pants": pants, "skin": skin, "hair": hair, "boots": boots}
    min_z = min(float(m.bounds()[0][2]) for m in parts.values())
    for m in parts.values():
        m.transform(offset=(0.0, 0.0, -min_z))

    # Compute overall bounds for collision primitive
    all_lo = np.min([m.bounds()[0] for m in parts.values()], axis=0)
    all_hi = np.max([m.bounds()[1] for m in parts.values()], axis=0)
    size = all_hi - all_lo
    center = 0.5 * (all_lo + all_hi)
    # Also compute garment-specific bounds (for aerial visibility check/metadata)
    g_lo, g_hi = garment.bounds()
    meta = {
        "bounds_min": [round(float(x), 4) for x in all_lo],
        "bounds_max": [round(float(x), 4) for x in all_hi],
        "collision_box": {
            "center": [round(float(x), 4) for x in center],
            "size": [round(float(max(x, 0.12)), 4) for x in size],
        },
        "garment_span_xy": [round(float(g_hi[0] - g_lo[0]), 3), round(float(g_hi[1] - g_lo[1]), 3)],
    }
    return parts, meta


# 10 distinct realistic survivor poses (ALL keep magenta garment continuous & unobstructed overhead!)
# Rotation math for hanging local limb axis [0, 0, -1]:
#   Rx(roll) @ [0, 0, -1]  = [0, +sin(roll), -cos(roll)]   -> +roll swings limb forward (+Y chest side)
#   Ry(pitch) @ [0, 0, -1] = [-sin(pitch), 0, -cos(pitch)] -> +pitch swings LEFT (-X), -pitch swings RIGHT (+X)
# Torso orientations:
#   torso_rot = (+1.57, 0, 0) -> supine (chest/face +Z skyward, head -Y, feet +Y)
#   torso_rot = (-1.57, 0, 0) -> prone  (back +Z skyward, head +Y, feet -Y)
#   torso_rot = (+0.68, 0, 0) -> seated reclined ~39° back (butt + thighs grounded, knees softly bent)
MANNEQUIN_SPECS: List[Dict[str, object]] = [
    {
        "name": "mannequin_01", "pose_desc": "supine sprawled", "scale": 1.00,
        "torso_rot": (1.57, 0.0, 0.0), "head_rot": (-0.05, 0.0, 0.36),
        "l_arm": ((0.06, 0.72, 0.0), (0.04, 0.28, 0.0)),      # left arm splayed out -X
        "r_arm": ((0.04, -0.58, 0.0), (0.05, -0.34, 0.0)),    # right arm resting out +X
        "l_leg": ((0.04, 0.16, 0.0), (-0.08, 0.0, 0.0), 0.26),   # left leg parted -X
        "r_leg": ((0.02, -0.22, 0.0), (-0.06, 0.0, 0.0), -0.30), # right leg parted +X
        "garment_mat": "magenta_jacket", "garment_style": "jacket",
        "pants_mat": "pants_olive", "skin_rgb": [0.76, 0.56, 0.44],
        "hair_rgb": [0.14, 0.10, 0.08], "boots_rgb": [0.30, 0.20, 0.13], "beanie": False,
    },
    {
        "name": "mannequin_02", "pose_desc": "recovery side-lying right", "scale": 0.97,
        "torso_rot": (1.56, -0.45, 0.0), "head_rot": (0.05, 0.24, -0.35),
        "l_arm": ((0.10, 0.86, 0.0), (0.06, 0.35, 0.0)),      # upper arm wide left
        "r_arm": ((0.12, -0.78, 0.0), (0.08, -0.40, 0.0)),    # lower arm angled out right
        "l_leg": ((0.22, 0.20, 0.0), (-0.42, 0.0, 0.0), 0.22),
        "r_leg": ((0.06, -0.14, 0.0), (-0.16, 0.0, 0.0), -0.20),
        "garment_mat": "magenta_fleece", "garment_style": "fleece",
        "pants_mat": "pants_denim", "skin_rgb": [0.64, 0.44, 0.32],
        "hair_rgb": [0.10, 0.08, 0.07], "boots_rgb": [0.22, 0.20, 0.19], "beanie": True,
    },
    {
        "name": "mannequin_03", "pose_desc": "prone head turned left", "scale": 1.02,
        "torso_rot": (-1.57, 0.0, 0.0), "head_rot": (0.0, 0.0, -0.82),
        "l_arm": ((-0.04, 0.96, 0.0), (-0.06, 0.42, 0.0)),    # left arm out -X
        "r_arm": ((-0.04, -0.48, 0.0), (-0.04, -0.28, 0.0)),  # right arm angled +X
        "l_leg": ((-0.04, 0.15, 0.0), (0.08, 0.0, 0.0), 0.35),
        "r_leg": ((-0.02, -0.18, 0.0), (0.06, 0.0, 0.0), -0.35),
        "garment_mat": "magenta_hoodie", "garment_style": "hoodie",
        "pants_mat": "pants_khaki", "skin_rgb": [0.82, 0.65, 0.52],
        "hair_rgb": [0.28, 0.19, 0.11], "boots_rgb": [0.28, 0.22, 0.16], "beanie": False,
    },
    {
        "name": "mannequin_04", "pose_desc": "seated reclined back", "scale": 0.96,
        "torso_rot": (0.68, 0.0, 0.0), "head_rot": (-0.18, 0.0, 0.16),
        "l_arm": ((-0.32, 0.58, 0.0), (0.08, 0.18, 0.0)),     # bracing down/back left
        "r_arm": ((-0.26, -0.64, 0.0), (0.10, -0.20, 0.0)),   # bracing down/back right
        "l_leg": ((1.10, 0.22, 0.0), (-0.36, 0.0, 0.0), 0.18),   # thigh grounded, knee gently up
        "r_leg": ((1.02, -0.24, 0.0), (-0.26, 0.0, 0.0), -0.22),
        "garment_mat": "magenta_windbreaker", "garment_style": "jacket",
        "pants_mat": "pants_charcoal", "skin_rgb": [0.56, 0.37, 0.26],
        "hair_rgb": [0.11, 0.09, 0.08], "boots_rgb": [0.40, 0.28, 0.17], "beanie": False,
    },
    {
        "name": "mannequin_05", "pose_desc": "side-lying left curved", "scale": 0.98,
        "torso_rot": (1.56, 0.44, 0.0), "head_rot": (0.05, -0.24, 0.32),
        "l_arm": ((0.06, 0.72, 0.0), (0.05, 0.26, 0.0)),
        "r_arm": ((0.10, -0.88, 0.0), (0.08, -0.40, 0.0)),
        "l_leg": ((0.12, 0.14, 0.0), (-0.24, 0.0, 0.0), 0.18),
        "r_leg": ((0.26, -0.20, 0.0), (-0.42, 0.0, 0.0), -0.24),
        "garment_mat": "magenta_jersey", "garment_style": "jersey",
        "pants_mat": "pants_navy", "skin_rgb": [0.72, 0.52, 0.39],
        "hair_rgb": [0.22, 0.16, 0.12], "boots_rgb": [0.18, 0.18, 0.19], "beanie": False,
    },
    {
        "name": "mannequin_06", "pose_desc": "supine arm signaling", "scale": 1.03,
        "torso_rot": (1.57, 0.0, 0.0), "head_rot": (-0.06, 0.0, -0.34),
        "l_arm": ((0.04, 1.92, 0.0), (0.04, 0.22, 0.0)),      # left arm raised overhead
        "r_arm": ((0.04, -0.86, 0.0), (0.06, -0.24, 0.0)),    # right arm wide out
        "l_leg": ((0.04, 0.22, 0.0), (-0.08, 0.0, 0.0), 0.28),
        "r_leg": ((0.02, -0.14, 0.0), (-0.06, 0.0, 0.0), -0.22),
        "garment_mat": "magenta_jacket", "garment_style": "jacket",
        "pants_mat": "pants_brown", "skin_rgb": [0.80, 0.62, 0.49],
        "hair_rgb": [0.34, 0.26, 0.18], "boots_rgb": [0.20, 0.17, 0.14], "beanie": True,
    },
    {
        "name": "mannequin_07", "pose_desc": "supine knees slightly bent", "scale": 0.95,
        "torso_rot": (1.56, 0.0, 0.0), "head_rot": (0.0, 0.0, 0.25),
        "l_arm": ((0.04, 0.56, 0.0), (0.04, 0.22, 0.0)),
        "r_arm": ((0.04, -0.52, 0.0), (0.04, -0.24, 0.0)),
        "l_leg": ((0.36, 0.18, 0.0), (-0.68, 0.0, 0.0), 0.15),
        "r_leg": ((0.28, -0.18, 0.0), (-0.54, 0.0, 0.0), -0.18),
        "garment_mat": "magenta_hoodie", "garment_style": "hoodie",
        "pants_mat": "pants_navy", "skin_rgb": [0.68, 0.48, 0.36],
        "hair_rgb": [0.12, 0.10, 0.09], "boots_rgb": [0.34, 0.22, 0.14], "beanie": False,
    },
    {
        "name": "mannequin_08", "pose_desc": "prone angled reaching", "scale": 1.01,
        "torso_rot": (-1.56, 0.22, 0.0), "head_rot": (0.05, -0.10, 0.72),
        "l_arm": ((-0.06, 0.64, 0.0), (-0.06, 0.36, 0.0)),
        "r_arm": ((-0.04, -1.52, 0.0), (-0.04, -0.28, 0.0)),  # reaching out right
        "l_leg": ((-0.04, 0.22, 0.0), (0.10, 0.0, 0.0), 0.30),
        "r_leg": ((-0.02, -0.14, 0.0), (0.06, 0.0, 0.0), -0.34),
        "garment_mat": "magenta_jersey", "garment_style": "jersey",
        "pants_mat": "pants_olive", "skin_rgb": [0.74, 0.54, 0.41],
        "hair_rgb": [0.16, 0.12, 0.09], "boots_rgb": [0.19, 0.18, 0.18], "beanie": False,
    },
    {
        "name": "mannequin_09", "pose_desc": "seated leaning left", "scale": 0.98,
        "torso_rot": (0.72, 0.14, 0.0), "head_rot": (-0.14, -0.08, -0.22),
        "l_arm": ((-0.28, 0.78, 0.0), (0.10, 0.22, 0.0)),
        "r_arm": ((-0.16, -1.04, 0.0), (0.08, -0.24, 0.0)),
        "l_leg": ((1.04, 0.26, 0.0), (-0.30, 0.0, 0.0), 0.24),
        "r_leg": ((0.96, -0.24, 0.0), (-0.20, 0.0, 0.0), -0.20),
        "garment_mat": "magenta_fleece", "garment_style": "fleece",
        "pants_mat": "pants_charcoal", "skin_rgb": [0.60, 0.41, 0.30],
        "hair_rgb": [0.13, 0.10, 0.09], "boots_rgb": [0.38, 0.27, 0.17], "beanie": True,
    },
    {
        "name": "mannequin_10", "pose_desc": "recovery side-lying left", "scale": 1.00,
        "torso_rot": (1.56, 0.32, 0.0), "head_rot": (0.04, -0.16, 0.30),
        "l_arm": ((0.06, 0.72, 0.0), (0.04, 0.24, 0.0)),
        "r_arm": ((0.08, -0.82, 0.0), (0.06, -0.34, 0.0)),
        "l_leg": ((0.06, 0.14, 0.0), (-0.14, 0.0, 0.0), 0.20),
        "r_leg": ((0.20, -0.24, 0.0), (-0.34, 0.0, 0.0), -0.24),
        "garment_mat": "magenta_windbreaker", "garment_style": "jacket",
        "pants_mat": "pants_denim", "skin_rgb": [0.78, 0.59, 0.46],
        "hair_rgb": [0.24, 0.17, 0.11], "boots_rgb": [0.30, 0.21, 0.14], "beanie": False,
    },
]


def generate_all_mannequins(mesh_dir: Path) -> Dict[str, object]:
    out: Dict[str, object] = {}
    for spec in MANNEQUIN_SPECS:
        name = str(spec["name"])
        parts, meta = _build_mannequin_pose(spec)
        visuals = []
        g_mat = str(spec["garment_mat"])
        p_mat = str(spec["pants_mat"])
        # Order: garment, pants, skin, hair, boots
        mat_defs = {
            "garment": {
                "albedo_map": f"staging_assets/textures/{g_mat}_albedo.png",
                "normal_map": f"staging_assets/textures/{g_mat}_normal.png",
                "roughness_map": f"staging_assets/textures/{g_mat}_roughness.png",
                "ambient": [0.92, 0.08, 0.96, 1.0],
                "diffuse": [1.0, 1.0, 1.0, 1.0],
                "specular": [0.06, 0.06, 0.06, 1.0],
                "roughness": 0.90,
                "metalness": 0.0,
                "emissive": [0.0, 0.0, 0.0, 1.0],  # strictly NON-emissive per prompt!
            },
            "pants": {
                "albedo_map": f"staging_assets/textures/{p_mat}_albedo.png",
                "normal_map": f"staging_assets/textures/{p_mat}_normal.png",
                "roughness_map": f"staging_assets/textures/{p_mat}_roughness.png",
                "ambient": [0.65, 0.65, 0.65, 1.0],
                "diffuse": [1.0, 1.0, 1.0, 1.0],
                "specular": [0.05, 0.05, 0.05, 1.0],
                "roughness": 0.90,
                "metalness": 0.0,
            },
            "skin": {
                "ambient": [*spec["skin_rgb"], 1.0],
                "diffuse": [*spec["skin_rgb"], 1.0],
                "specular": [0.10, 0.09, 0.08, 1.0],
                "roughness": 0.68,
                "metalness": 0.0,
            },
            "hair": {
                "ambient": [*spec["hair_rgb"], 1.0],
                "diffuse": [*spec["hair_rgb"], 1.0],
                "specular": [0.08, 0.08, 0.08, 1.0],
                "roughness": 0.85,
                "metalness": 0.0,
            },
            "boots": {
                "ambient": [*spec["boots_rgb"], 1.0],
                "diffuse": [*spec["boots_rgb"], 1.0],
                "specular": [0.14, 0.13, 0.12, 1.0],
                "roughness": 0.62,
                "metalness": 0.05,
            },
        }
        for part_name, sm in parts.items():
            fname = f"{name}_{part_name}.obj"
            stats = sm.write_obj(mesh_dir / fname)
            visuals.append({
                "name": part_name,
                "mesh": f"staging_assets/meshes/{fname}",
                "material": mat_defs[part_name],
                "stats": stats,
            })

        out[name] = {
            "pose_desc": spec["pose_desc"],
            "visuals": visuals,
            "collision": [meta["collision_box"]],
            "bounds_min": meta["bounds_min"],
            "bounds_max": meta["bounds_max"],
            "garment_span_xy": meta["garment_span_xy"],
        }
    return out
