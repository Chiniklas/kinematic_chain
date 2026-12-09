# Mecha1 / Mecha2 comparison

`comparison.png` and `.svg` compare original nominal Mecha1 against the current
V8 index geometry at its straight start, at the same millimetre scale. Mecha1 is
rotated 180 degrees for display. Both mechanisms use the same A–H node labels;
the original names are retained only in the mapping table. Body colors are
matched by connectivity.

`grounding_comparison.gif` uses V8 dimensions on BOTH sides to isolate the change
of fixed body. It does not simulate the original Mecha1 dimensions. The left
holds AB fixed and lets ADE move; the right holds ADE fixed and lets AB move.
The seven-joint, six-body core has one planar DOF in either case. The H reference
is not counted as an eighth core revolute joint; HR4 and the human finger are
external to that core count.

Original-to-current mapping:

| Original | Current |
|---|---|
| Base (R01,P0) | AB |
| Link 1 (R01,R12,A1) | ADE |
| Link 2 (R12,B2,R23) | CDG |
| Link 3 (R23,C3,T3) | FGH |
| Rod P0–B2 | BC |
| Rod A1–C3 | EF |

The graph equivalence is checked against every body membership and joint
incidence in the current definition. Reframing preserves all linkage distances
and fixes both AB points, checked to below 1e-8 mm; see `grounding_check.yaml`.
The geometries and the original source images are separate evidence. Matching
connectivity does not establish a historical design decision or identical
motion/force transmission.

Regenerate with the project environment active:

```bash
python tools/compare_mechanisms.py
```
