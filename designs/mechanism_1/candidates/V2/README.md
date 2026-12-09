# Mecha1 V2 — adjustable base and three clear triangles

AB is stationary during each motion; its length and orientation were optimized.
ADE/DCG/GFH are rigid triangular finger bodies, connected by constant BC/EF rods.
E was searched on both sides of AD; selection uses accepted joint tracking error.

All four designs passed 1,001-pose validation with monotonic MCP/PIP/DIP flexion,
fixed anatomical spans, positive closure margins and ≥2 mm nonadjacent bone clearance.
Each triangle has ≥6 mm altitude and ≥15° minimum interior angle (numerical tolerance 1e-5).

| Finger | AB length (mm) | E side | Min triangle angle | Max tracking error |
|---|---:|---|---:|---:|
| index | 10.80 | above | 15.00° | 2.20° |
| middle | 18.65 | above | 15.00° | 4.12° |
| ring | 13.52 | above | 15.00° | 0.77° |
| little | 5.00 | above | 15.00° | 0.82° |

V1 is preserved with its original fixed-base synthesis. The unchanged nominal
source remains selectable using `--profile original`. The viewer selects the newest
accepted candidate for the chosen finger.

See `analysis/motion.gif`, `analysis/assemblies.png` and `analysis/joint_flexion.png`.
Per-finger frozen inputs and all eight starts are recorded in `input/` and `output/`.
These are sampled planar kinematic results, not force, packaging or global-optimum certification.
