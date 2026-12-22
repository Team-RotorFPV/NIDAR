# NIDAR RescueSwarm Outdoor Gazebo World (`sim/world/`)

Offline Gazebo Harmonic (v8 / SDF 1.11 / `ogre2`) simulation world for the 10 ha NIDAR RescueSwarm arena.

## Coordinate Frame & Dimensions

- **Local frame**: East (+X), North (+Y), Up (+Z), in metres.
- **Spherical origin**: `12.9693861, 79.1641500`, VIT Vellore (WGS84 ENU, matching `sim/field_vit.kml`).
- **Arena bounds**: `x in [-200, 200]` (400 m) × `y in [-6, 244]` (250 m) = `100,000 m²` (10 ha), level surface `z = 0.0`.
- **Perimeter fence**: 1.85 m galvanized post-and-chainlink fence around the boundary with a **12 m wide southern entrance** at `x in [-6, +6], y = -6`.
- **Staging reserve**: `x in [-18, +18], y in [-25, +14]` is reserved for Helium's launch/landing pad and GCS (`sim/world/staging.py` and `sim/world/staging_assets/`).

## Files

- `assets.py` — Offline CC0 photo-derived PBR terrain chunk baker (`assets/cc0/` -> 88 arena chunks `40 m` scale with 4–8 px guard margins and inset UVs + 16 surroundings chunks), weathered structure meshes, and upward-normal RGB-dilated lit grass tufts. The mannequins wear magenta to distinguish them from the terrain.
- `ASSETS_LICENSE.md` / `assets/cc0/sources.json` — Source URLs, authors, and CC0 1.0 licenses for all downloaded Poly Haven photo-scanned PBR packs.
- `generate.py` — World SDF builder (`world.sdf`), survivor sampler (`ground_truth.json`), optional `--seed` / `--poses-json` replay, and integration hooks for `staging.add_staging(world, people)`, `surroundings.add_surroundings(world)`, and `bales.add_bale(...)`.
- `validate.py` — Runs `gz sdf -k`, verifies offline asset URIs (including `emissive_map`), checks all world & CC0 albedo textures and non-mannequin materials for magenta safety, checks the 12 m south fence opening and `±2.1 m` pad clearance, and validates survivor bounds and `>= 1.2 m` limb-to-obstacle clearances.
- `preview.py` — Captures static paused headless Gazebo Harmonic (`ogre2`) preview PNGs into `previews_v3/`.

## Usage (WSL Ubuntu 24.04 + Gazebo Harmonic)

Generate world with fresh OS entropy (default) or deterministic `--seed`:

```bash
~/nidar-sim/env/bin/python -m sim.world.generate
~/nidar-sim/env/bin/python -m sim.world.generate --seed 42
```

Validate generated SDF and constraints:

```bash
~/nidar-sim/env/bin/python -m sim.world.validate
```

Render static preview PNGs (no flight, no aircraft):

```bash
~/nidar-sim/env/bin/python -m sim.world.preview
```

## Survivor Truth & Staging Interface

- `generate.py` samples 10 survivor poses `(x, y, yaw_radians)` via independent uniform rejection sampling (`secrets.SystemRandom()` by default; optional `--seed` for replay), rejecting only the reserved staging zone, physical obstacle footprints, and `< 2.0 m` physical body overlap.
- Ground truth is written separately to `sim/world/ground_truth.json` and must **never** be read by `drone/` or `gcs/`.
- If `sim/world/staging.py` exists, `generate.py` calls `staging.add_staging(world, people)` where `world` is the `xml.etree.ElementTree.Element` `<world>` node and `people` is the list of 10 `(x, y, yaw_radians)` tuples.

## The limit-test world

    python -m sim.world.hard

writes `hard.sdf`, `hard_truth.json` and `hard_assets/` (not in git, about 40 s). `sim\start.ps1 -Hard` does it the first time. Delete
`hard_truth.json` after a change in `hard.py`.

It is the normal field a day after a cyclone: a flood channel, mud, a hamlet with collapsed houses, an orchard, crops, fallen trees,
washed-away cars, low evening sun. The ten survivors wear dull clothes instead of magenta. Each one is hard in its own way
(`SURVIVORS` in `hard.py`). Decoys look like people from above: clothes laid out to dry, scarecrows, cows, goats, tarpaulins.
Water, mud, tracks and long shadows are painted into the ground pictures, so they cost no rendering time. The ground stays level, because the
drones measure height from the launch point. Nothing in this world moves.
