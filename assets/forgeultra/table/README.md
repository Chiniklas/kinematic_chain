# Standard walnut table

`walnut_table.usd` is the shared one-metre square Forge table. Its top surface
is at local `z=0`, its legs reach `z=-1.05 m`, and all five meshes have static
collision plus the standard table physics material (`mu_s=0.8`, `mu_d=0.6`).

The walnut appearance is owned by the USD. `WalnutTableMaterial` binds the
portable local `textures/walnut_albedo.png` through a `UsdUVTexture`, so neither
task code nor NVIDIA Nucleus is needed to reproduce the training appearance.
The pickup, threading, combined TG2 task, and robot-free vision scene use this
asset by default. The plain procedural table remains an explicit appearance
ablation/fallback.

The FR3 workcell's `lab_bench_60x80.usd` uses this same walnut material on its
3 cm tabletop while retaining its measured 60 x 80 cm geometry and round metal
legs.

The robot-free vision scene spawns its floor separately at `z=-1.05 m`; the
table USD itself does not include a floor, although its legs reach that height.

Regenerate the USD after changing its geometry, material, or texture:

```bash
PYTHONPATH=. conda run --no-capture-output -n env_isaaclab_510 \
  python assets/table/author_walnut_table.py
```

The albedo was generated with the built-in image-generation tool as a seamless,
orthographic American black walnut diffuse texture with even neutral lighting,
horizontal grain, and no objects, edges, shadows, highlights, text, or marks.
It was then mirror-tiled to a power-of-two 1024 x 1024 image, giving identical
opposite edges for deterministic seamless repetition.
