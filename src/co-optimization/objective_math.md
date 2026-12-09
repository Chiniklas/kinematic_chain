# Mechanism optimization objectives

The shared optimizer solves each finger independently, using design-specific
attachment geometry and a common A–H linkage core.

## Initial condition and variables

For Mecha2/3, all three anatomical flexion angles and finger spread start at zero. The initial
H–R4 rod is surface-normal. AD, installed phase, mount tilt and mount clearance
are fixed for Mecha2/3. Nine initial geometry parameters determine the eleven adjustable
core dimensions. The motor angles at the remaining collocation poses are also
optimized. Rod length is fixed, not a design variable.

For Mechanism 2, H and R4 are revolute, HR4 = 10 mm, and R4 is the dorsal distal
midpoint. Mechanism 3 uses its own palmar interface and fixed rod length from
`designs/mechanism_3/mechanism.yaml`.

Mecha1 now uses the same fixed dorsal connector conditions, called HI. AB is
fixed; ADE rotates about A. Its starting mechanical articulation, C/E/F pivots,
AD/DG/GH offsets within ±5 mm of full anatomical lengths, and input schedule
are optimization variables. The hand starts straight; HI=10 mm starts normal
at the upper distal midpoint I. There is no mechanical angle-tracking objective.
See `designs/mechanism_1/requirements.md` for all bounds and collision assumptions.

Mecha1 fits three body orientations per collocation pose and enforces BC/EF/HI
length equalities, assembly-branch signs and clearance inequalities. SLSQP
minimizes the same maximum rod/tangent component below. Acceptance independently
replays exact A–H circle closure and fixed-HI hand coupling over 1,001 poses.
Motor transmission and force/power calculations are excluded for this round.

## Anatomical path

Let normalized progress be `s ∈ [0,1]`, curl cap `c_f`, measured joint maxima
`a_j,max`, and segment lengths `l_j`. The finger path is

```text
a_j(s) = s c_f a_j,max
theta_j(s) = -sum_(i=1..j) a_i(s)
P_j(s) = [0,-mount_clearance] + sum_(i=1..j) l_i [cos(theta_i),sin(theta_i)].
```

Caps are index 0.845, middle 1, ring 1, little 0.705. For dorsal attachment,
`R4(s) = (P_DIP(s) + P_tip(s))/2`. The palmar adapter offsets that point by the
distal thickness toward the lower surface.

## Objective and hard constraints

At pose k, let `v_k = (H(q_k)-R4(s_k))/||H(q_k)-R4(s_k)||` and let `t_k` be the
distal surface tangent. Minimize an auxiliary bound z:

```text
minimize z
subject to -z ≤ v_k · t_k ≤ z for every collocation pose k.
```

This minimizes the worst absolute tangential component of the rod direction,
equivalently the worst angular deviation from the intended surface normal while
the rod stays on the intended side. Reported angle error is
`asin(|v_k · t_k|)`.

Other constraints enforce fixed rod closure, monotonically increasing motor
angles, valid circle-intersection assemblies, dimension bounds, intended-side
attachment and sampled hand–mechanism clearance. FGH and CDG are rigid plates
for collision checks. Deliberate mount/contact neighborhoods are exempted.

SciPy least squares first fits an assembly and clearance, then SLSQP solves the
constrained minimax problem. Defaults use three starts and 41 collocation poses,
with a 0.35 mm collocation clearance target. Candidate selection and acceptance
also use a denser 1,001-pose replay with exact fixed-rod closure. Dense acceptance
requires nonpenetration; it is not continuous-between-samples certification.
Mechanism 3 additionally checks its specified normal-alignment tolerance.

## Force interpretation

For a confirmed ideal pin-ended rod, motor virtual work gives
`F_rod / torque = 1 / |v · dH/dq|`, using metres and radians. Projection onto the
distal normal/tangent gives the reported normalized force gains. This is not a
calibrated fingertip-contact force prediction. Unspecified hardware joint types
produce no force prediction. Friction, compliance, backlash and actuator limits
are outside this model.
