# m24/ — M24 nut/bolt pair for grip and PhysX threading

`M24_nut_sdf.usd` and `M24_bolt35_sdf.usd` are **physics-ready, generated** assets
(do not hand-edit). Their active `geom_baked` meshes use PhysX SDF colliders at
resolution 256. The raw CAD exports contain 335,148 nut triangles and 305,828
bolt triangles; the generated collision meshes are reduced to 15,000 and 26,000
triangles respectively, matching the Factory M16 complexity budget. Simplification
changes volume by less than 0.02%.

Measured dimensions (m): nut across-flats `0.036`, across-corners `0.04105`,
height `0.01732`; bolt threaded shank `0.035` above a `0.01732` head. The free
nut has an articulation root on `nut`; the fixed bolt is world-anchored by
`root_joint`.

## Why

The Factory M16 (0.024 across-flats) is too small for a stable 4-finger SHARPA grip:
in a frozen-arm static hold the middle+ring pads only **graze** (0 N normal *and*
net contact force while `in_contact=1`), and the loaded thumb+index **slip ~15 mm**
with the friction cone violated by ~45 N.
A ~36 mm nut gives four pads room to seat and more moment arm to turn.

## Collider under Newton (important)

The baked mesh lives at `/Asset/nut/geom_baked/...`, which does **NOT** match
`_newton_sdf_patch`'s `factory_(nut|bolt)_loose/collisions` suffix — so under the Newton
backend the nut is **convex-hulled** (`approximate_meshes`), not hydroelastic-SDF. For a
grip/turn demo that is what we want: the hex OUTER faces are exact (convex hull of a hex =
the hex, so the noisy M10 thread detail in the bore is discarded), the bore is filled (no
threading), and there is **no** non-unit-scale hydroelastic error (the geometry is baked at
native scale, unit transform). Newton threading would require teaching the patch to preserve
the `geom_baked` SDF colliders; the matching bolt already exists.

This limitation applies to Newton. The Isaac Sim 5.1 / Isaac Lab 2.3.2 TG2 pipeline
uses PhysX, where the bored SDF nut and matching M24 bolt are available for threading.

## Task / gym id

- Task cfg: `ForgeKukaPinchThreadHandGaitM24Cfg` (forge_kuka_env_cfg.py) →
  `task = ForgeKukaNutThreadM24Deterministic()` (forge_kuka_tasks_cfg.py, `held_asset_cfg = NutM24()`).
- Gym id: `Isaac-Forge-NutThread-KukaPinchThreadHandGaitM24-v0`.
- **Pre-grasp is NOT authored for this nut yet.** `HANDGAIT_HAND_POSTURE` + the grasp-frame
  offsets are inherited from the M16 HandGait cfg and are wrong for 36 mm — re-author them
  (and the final nut placement) interactively via `scripts/tune_pregrasp.py` before the
  4-contact grip is real.

The TG2 PhysX task belongs to the threading family:

- Training task: `threading:Isaac-Forge-Tg2-Threading-M24-v0`.
- Config entry point: `ForgeTg2ThreadingM24Cfg`.
- Thread pitch: `0.003` m (M24 coarse).
- Helix start: `0.00866` m above the bolt tip (half the measured nut height).

## Regenerate

    cd <repo root>
    pip install fast-simplification

    <isaaclab-env>/bin/python forge_ultra/scripts/prep_nut_bolt_usd.py \
      --inspect_dir assets/nut_bolt \
      --rebuild_simplified_family --mass 0.05 --sdf_resolution 256 \
      --device cuda:0 --headless

The generated USDs retain portable relative source references on a **deactivated**
`geom`; the simplified baked meshes carry the active visual and collision geometry.
