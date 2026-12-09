# Mecha1 V3 — common palm-normal AB and hovered A

First trial approved by the designer on 2026-12-09; settings are not measured
mounting dimensions. Nothing changes in the human anatomy reference.

- All four fingers: MCP=[0,0], A=[0,10], B=[0,30] mm in the sagittal frame.
- AB=20 mm, normal to the palm, stationary during motion and identical on all fingers.
- Three moving triangles ADE/DCG/GFH and two passive constant-length rods BC/EF.
- Mechanical spans AD/DG/GH = measured proximal/middle/distal lengths + separate
  optimized offsets, each within [-5,+5] mm. Small offsets are mildly preferred.
- Human joint-flexion targets and the index/little curl caps are unchanged.

| Finger | AD (mm) | DG (mm) | GH (mm) | Max joint tracking error |
|---|---:|---:|---:|---:|
| index | 40.79 | 30.00 | 20.00 | 1.15° |
| middle | 54.00 | 29.62 | 22.00 | 2.55° |
| ring | 39.00 | 31.00 | 21.00 | 1.47° |
| little | 39.00 | 25.52 | 18.00 | 0.60° |

All four designs passed 1,001-pose exact-closure replay with nonnegative,
monotonic joint flexion, rigid member lengths, positive assembly margins,
three distinct triangles (altitude ≥6 mm, minimum angle ≥15°), and ≥2 mm
nonadjacent mechanical-span clearance, with numerical tolerance 1e-5.

## Review

- `analysis/mounting.png`: straight mounting, palm normal and hover.
- `analysis/mounting.csv`: A/B coordinates and common AB for all fingers.
- `analysis/span_comparison.csv`: human length, mechanical length and offset.
- `analysis/motion.gif`: all four fingers with a separate dashed human reference.
- `analysis/joint_flexion.png`: actual mechanical flexion versus human targets.
- Per-finger `input/` and `output/`: frozen settings, inputs and all eight starts.

The original nominal source and V1/V2 remain historical records. The common viewer
selects the latest accepted design and displays the human reference independently.
This trial tracks joint angles; it does not establish matching joint-center paths,
cuff compatibility, full hand/link clearance, actuator loading or a global optimum.
