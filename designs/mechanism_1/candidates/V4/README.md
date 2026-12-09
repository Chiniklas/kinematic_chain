# Mecha1 V4 — fixed dorsal HI and full hand travel

Bounded constrained synthesis. Human anatomy is unchanged; mechanical joint
angles and starting articulation are free. The human hand starts straight and
reaches every specified curl limit along its prescribed synergy.

- Shared A=[0,10], B=[0,30] mm; AB=20 mm, normal to the palm.
- HI=10 mm, with revolute H and I. I is the upper distal midpoint.
- HI initially surface-normal; BC/EF and all three triangular bodies remain rigid.
- Mechanical AD/DG/GH stay within ±5 mm of the full human phalanx lengths.
- C/E/F are bounded by anatomy-scaled coordinate boxes; triangle altitude ≥6 mm
  and minimum interior angle ≥15°. See `../../requirements.md` for all bounds.
- Minimax objective: worst HI deviation from the distal surface normal.
- Finite-width palm/finger capsules, inflated filled plates, and finite-radius
  rods are checked. The final 4 mm of HI at I is the explicit Mecha2-style
  contact exemption against the hand capsules. No plate-interior or A exemption.
- Rear motor drive, input power and force prediction are excluded.

| Finger | Dense poses | Minimum hand clearance | Worst HI normal deviation | Max HI closure error |
|---|---:|---:|---:|---:|
| index | 1001 | 0.500 mm | 0.884° | 1.20e-11 mm |
| middle | 1001 | 0.500 mm | 17.898° | 3.87e-12 mm |
| ring | 1001 | 0.500 mm | 1.272° | 4.97e-11 mm |
| little | 1001 | 2.499 mm | 0.938° | 9.20e-13 mm |

All four passed exact A–H circle replay and fixed-HI closure over 1,001 poses,
with monotonic input, positive assembly margins and at least 0.25 mm clearance.
The fitting clearance target was 0.5 mm on 31 poses. Independent starts,
automatic warm starts, rejected runs and frozen inputs are retained per finger.

`analysis/motion.gif` combines all fingers. `interface_checks.png` and
`summary.csv` show HI closure, normal alignment and hand clearance.
`workspace.csv` includes A–H, I, hand progress and separate hand/mechanism angles.

The interactive viewer selects V4 and solves passive hand progress from HI
closure. Drag I/H or use the ADE input slider. There is no rear motor overlay.

This is sampled sagittal hand/link interference validation, not a continuous
or full 3D assembly guarantee. Core rod/plate crossings require separated
layers; bearings, layer spacing and cross-finger packing remain to be specified.
Broad design bounds do not impose compactness, and no global optimum is claimed.
