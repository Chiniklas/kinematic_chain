# Mecha1 requirements — dorsal HI synthesis

Updated from the designer's instructions on 2026-12-09.

## Fixed conditions

- Mecha1 retains fixed AB and moving ADE/DCG/GFH, connected by passive BC and EF.
- Every finger uses the same AB=20 mm, normal to the palm. In each sagittal
  frame the human MCP=[0,0], A=[0,10], and B=[0,30] mm. These mounting values
  are user-approved trial settings; unknown absolute root Y values stay unknown.
- Add a rigid **HI=10 mm** connector, with revolute joints at both H and I.
  I is at the midpoint of the human distal phalanx's upper/dorsal surface,
  using the same surface convention as Mecha2's R4 attachment.
- The human finger starts straight, with zero MCP/PIP/DIP flexion. HI starts
  exactly surface-normal, so H initially equals I+[0,10] mm.
- The prescribed hand path reaches the measured flexion maxima times the curl
  cap: index .845, middle 1, ring 1, little .705. Human anatomy is unchanged.
- ADE q is a generalized input coordinate. Motor M, MN/NP, input power and
  torque transmission are excluded from this optimization and its active view.

## Free mechanical design and bounds

The mechanism does **not** have to match the human MCP/PIP/DIP angles. Its
initial articulation is free, including an arched assembly above a straight
hand. The mechanical input is clockwise ADE rotation relative to that initial
pose. There is no mechanical-versus-human joint-angle tracking constraint.

Let Lp/Lm/Ld be the full measured proximal/middle/distal phalanx lengths:

| Variable | Bound |
|---|---|
| AD / DG / GH | Lp / Lm / Ld plus separate offsets in [-5,+5] mm |
| C coordinates relative to D, in the DCG body frame | x,y each in [-2Lp,+2Lp] |
| E coordinates relative to A, in the ADE body frame | x in [-Lp,2.5Lp], y in [-2Lp,+2Lp] |
| F coordinates relative to G, in the GFH body frame | x,y each in [-2Ld,+2Ld] |
| Absolute AD heading, clockwise | [-65,110] degrees |
| Absolute DG heading, clockwise | [-80,230] degrees |
| Absolute GH heading, clockwise | [-80,260] degrees |
| ADE input travel relative to initial pose | [0,110] degrees, strictly monotonic |
| Every rigid triangle | altitude >=6 mm, every interior angle >=15 degrees |

Offsets alter mechanical dimensions only. GH still references the full distal
measurement; the free starting articulation puts H above the distal midpoint.
All synthesized dimensions remain constant during motion. Numerical pose
variables enforce rigid ADE/DCG/GFH plus constant BC/EF; dense acceptance uses
the separate exact circle-closure evaluator on one continuous assembly branch.

## Optimization objective

With t the human distal-surface tangent and u=(H-I)/10, minimize the worst
absolute tangential component |u dot t| across the prescribed hand travel.
Equivalently, minimize the maximum deviation of HI from the surface normal.
HI length is fixed, never an optimization variable. Full hand travel and
clearance are hard requirements; matching mechanical articulation is not.

The solver fits loop closure and interference, then runs constrained minimax
SLSQP. It compares independent starts; previous solver states can be supplied
as frozen numerical warm starts. Rejected starts are retained in the output.

## Interference model and acceptance

- Model palm/proximal/middle/distal flesh as capsules using the measured hand
  dimensions. They extend from the dorsal reference toward the palmar side.
- Check every core member (including AB) as a 2 mm radius capsule and the filled
  ADE/DCG/GFH plates with a 2 mm edge inflation. Edges alone do not suffice.
- Model HI with a 1.5 mm radius. Match Mecha2's explicit contact exemption:
  the final 4 mm of HI at I is excluded against the hand capsules. No plate
  interior or A-mount exemption is used. Interference outside that contact
  region must be avoided.
- Target at least 0.5 mm clearance on the 31-pose fitting grid. Require at least
  0.25 mm clearance on the independent 1,001-pose exact-HI replay.
- Require HI closure error <1e-5 mm, valid core closures with positive branch
  margins, constant rigid dimensions, positive dorsal-side attachment and
  strictly monotonic input through the complete hand path.
- Check 2 mm clearance between the nonadjacent first and third mechanical
  spans. Core projected rod/plate crossings require separated assembly layers.
  This sagittal model does not certify bearing volumes, plate layer spacing,
  lateral hardware, cross-finger 3D packing or calibrated contact forces.

These are broad design bounds, not a compactness objective or a global-optimum
claim. A collision-free result within this model can still need packaging work.

## Records and visualization

Use the common `run_optimization.sh --design mecha1 --version Vn` entry point.
Configuration stays under `src/co-optimization/config/mechanism1/`.
Store frozen inputs and numerical outputs per finger, with one version-level
analysis directory and a GIF by default. Keep original/V1/V2/V3 records intact.

The interactive view must draw solid hand capsules, shaded ADE/DCG/GFH,
passive BC/EF and the actual fixed HI rod, with revolute H and I. Show separate
hand and mechanical angles and current clearance. Dragging I/H or using the
ADE slider must solve passive hand progress from HI closure, not stretch HI.
