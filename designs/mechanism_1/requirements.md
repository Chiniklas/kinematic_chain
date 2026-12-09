# Mecha1 requirements — passive side-mounted hand

Updated from the designer's instructions on 2026-12-09.

## Fixed conditions

- Fixed AB; moving ADE / DCG / GFH; passive push rods BC / EF.
- Common mounting for all four fingers: MCP=[0,0], A=[0,10], B=[0,30] mm.
  AB=20 mm is perpendicular to the palm. Test the original position first;
  only introduce a minimal shared forward shift if palm clearance requires it;
  unknown absolute anatomical root Y coordinates remain unknown.
- H is a revolute pin directly on the distal/last phalanx, exactly 10 mm back
  from the fingertip along that phalanx,
  viewed from the side at its joint centerline. No HI rod or I joint.
- The human hand is passive. MCP/PIP/DIP flexion starts at zero and ends at
  measured maxima multiplied by curl caps: index .845, middle/ring 1, little .705.
  Every joint is bounded by [0, its capped maximum] throughout travel.
  No upward bending/hyperextension or reopening during the closing sweep.
- No fixed DIP/PIP ratio is assumed. The solver chooses a compatible monotonic
  hand path; the single H pin leaves one passive hand freedom. Stiffness,
  contact and equilibrium are unspecified, so uniqueness is not claimed.
- Side mounting permits sagittal projected overlap with the fingers, while
  palm interference is forbidden.
  Lateral spacers, bearings and actual 3D assembly clearances are unspecified.
- ADE rotation is the generalized input. Rear motor M, MN/NP, input power
  and force transmission are excluded for now.

## Free design variables and bounds

Let Lp/Lm/Ld be the full measured proximal/middle/distal phalanx lengths.
Local triangle coordinates rotate with their corresponding serial span.

| Variable | Bound |
|---|---|
| AD / DG / GH | Lp / Lm / Ld plus separate offsets in [-5,+5] mm |
| C relative to D, DCG body frame | x in [-Lm,+Lm], y in [-20,+20] mm |
| E relative to A, ADE body frame | x in [0,Lp], y in [6,20] mm |
| F relative to G, GFH body frame | x in [-Ld,+Ld], y in [-20,+20] mm |
| AD clockwise heading | [0,110] degrees, initially zero |
| DG clockwise heading | [-100,250] degrees; initial heading free |
| GH clockwise heading | [-100,280] degrees; initial heading free |
| ADE input travel | [0,110] degrees, strictly increasing |
| Every rigid triangle | altitude >=6 mm, every interior angle >=15 degrees |

E stays on the upper side of AD in the ADE body frame. Mechanical angles need not match anatomical
angles. GH is bounded around the full distal length even though H attaches at
a point 10 mm from its tip. All synthesized dimensions remain constant through motion.

## Objective and solver

Minimize the sum of squared normalized C/E/F local coordinates, with weak
smooth-path and span-offset penalties. Hand-path preference is a numerical
selector, not an actuator or imposed anatomical coupling. Pin coincidence,
loop closure, hand limits, full end travel and triangle quality are hard
acceptance conditions; compactness is optimized within them.

Compare four automatic starts using 31 collocation poses. First fit feasibility,
then polish hard constraints and compactness with constrained SLSQP. Frozen
numerical warm starts can be supplied. Retain all trial reports and failures.
Changing trial outcomes must not silently relax anatomical or geometric bounds.

## Independent acceptance

- Replay the mechanism with exact circle closure over 1,001 poses on a continuous
  assembly branch. Require each circle-intersection height to remain at least 1 mm from
  loop dead centre, plus rigid-length error <1e-7 mm.
- Solve bounded sequential passive hand IK for those independently replayed H
  positions. Require H-to-hand-attachment error <1e-5 mm throughout the sweep.
- Check every hand joint against zero and its capped upper bound, check both
  end poses, and reject decreases in flexion. Require each joint's sampled
  increment <2 degrees to reject jumps on this validation grid.
- Enforce triangle quality, monotonic input and a vertical initial H velocity
  compatible with a straight, fully extended hand.
- Check the conservative sagittal bounding rectangle of the existing rounded
  3D palm: 90 mm long and 25 mm deep, below its dorsal surface y=0. Its local
  front x coordinate is minus the measured finger-root X offset. Check it against every core member including AB with 2 mm member radius and
  against filled ADE/DCG/GFH plates with 2 mm edge inflation. Require 0.5 mm
  clearance on the fitting grid and at least 0.25 mm on dense replay. No palm contact exemption is applied. The box conservatively includes the
  rounded corners. Depth and layer dimensions remain model assumptions.
- Re-solve pin closure on different display grids. Never draw a stretched pin,
  silently clip an impossible hand pose or substitute a prescribed hand actuator.

This establishes a sampled compatible path. It does not certify continuous
motion between samples, a unique passive equilibrium, lateral hardware
clearance, load capacity or reliable force feedback.

## Records and visualization

Use the common `run_optimization.sh --design mecha1 --version Vn` workflow.
Keep configuration under `src/co-optimization/config/mechanism1/`, per-finger
frozen inputs/outputs and one version-level analysis with a GIF by default.
Preserve original and V1–V5 records unchanged.

Draw shaded ADE/DCG/GFH, BC/EF, the passive hand and the direct H revolute pin.
Show hand and mechanism angles separately, anatomical limits and pin error.
The ADE slider and H dragging must select valid closed poses. No HI/I or rear
motor overlay is shown for this side-mounted trial.
