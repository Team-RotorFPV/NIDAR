"""Offline asset build entry point for NIDAR staging_assets/.

Run with any Python that has numpy, Pillow, and scipy installed:
    python generate_assets.py

Outputs:
    textures/*.png
    meshes/*.obj
    manifest.json
"""

from __future__ import annotations

import json
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from gen_mannequins import generate_all_mannequins
from gen_props import MAT_SIZE_M, MAT_TOP_Z, generate_all_props
from gen_textures import generate_all_textures


def main() -> None:
    t0 = time.perf_counter()
    tex_dir = HERE / "textures"
    mesh_dir = HERE / "meshes"
    tex_dir.mkdir(parents=True, exist_ok=True)
    mesh_dir.mkdir(parents=True, exist_ok=True)

    print("1/3 Generating PBR textures (with non-mannequin magenta guard)...")
    generate_all_textures(tex_dir)
    print(f"    -> {len(list(tex_dir.glob('*.png')))} PNG textures written.")

    print("2/3 Generating 10 unique anatomical rescue mannequins...")
    mannequins = generate_all_mannequins(mesh_dir)
    print(f"    -> {len(mannequins)} mannequins generated.")

    print("3/3 Generating launch mat, canopies, GCS, jury, and safety props...")
    props = generate_all_props(mesh_dir)
    print(f"    -> {len(props)} prop models generated.")

    manifest = {
        "schema_version": 1,
        "mat_size_m": MAT_SIZE_M,
        "mat_top_z": MAT_TOP_Z,
        "asset_root_rel": "staging_assets",
        "mannequins": mannequins,
        "props": props,
    }
    manifest_path = HERE / "manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2), encoding="utf-8")

    total_tris = 0
    for grp in (mannequins, props):
        for entry in grp.values():
            for v in entry["visuals"]:
                total_tris += int(v["stats"]["tris"])
    total_objs = len(list(mesh_dir.glob("*.obj")))
    dt = time.perf_counter() - t0
    print(f"Done in {dt:.1f}s: {total_objs} OBJ files, {total_tris:,} total triangles, manifest={manifest_path.name}")


if __name__ == "__main__":
    main()
