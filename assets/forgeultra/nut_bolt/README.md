# Nut/bolt custom assets

This directory contains the retained custom nut/bolt pairs for Forge threading.
The available local asset variants are:

- `m24`
- `m30`
- `m36`

This is the complete active inventory; older M10 and other experimental sizes
are no longer retained in this directory.

Each variant contains its raw nut/bolt USDs and the generated physics-ready
`*_sdf.usd` pair. The generated wrappers retain the raw source as an inactive,
relative reference and use native-metre baked meshes for rendering and SDF
collision.

All retained USDs bind the same task-facing visual convention: bolts use the
black `BoltBlack` Preview Surface and nuts use the pearl-white
`NutPearlWhite` Preview Surface. Re-apply those materials after regenerating
the physics-ready assets:

```bash
PYTHONPATH=. conda run --no-capture-output -n env_isaaclab_510 \
  python assets/nut_bolt/author_visual_materials.py
```

The current raw and physics-ready USDs have been checked for direct material
bindings, so the colors do not depend on scene-level overrides.

The collision budget follows the optimized Factory M16 pair: at most 15,000
triangles per nut and 26,000 per bolt. The dense M24/M30/M36 CAD exports are
quadric-decimated.

Inspect or rebuild the retained assets from the repository root:

```bash
python forge_ultra/scripts/prep_nut_bolt_usd.py \
  --inspect_dir assets/nut_bolt --summary --headless

python forge_ultra/scripts/prep_nut_bolt_usd.py \
  --inspect_dir assets/nut_bolt \
  --rebuild_simplified_family --mass 0.05 --sdf_resolution 256 --headless
```
