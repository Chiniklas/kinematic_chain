# Mecha1 requirements

Updated from the designer's instructions on 2026-12-09.

## Mechanism and finger chain

- AB is the ground body. A and B remain stationary throughout each motion,
  but AB length and orientation are design variables: B can move during synthesis.
  The historical AB geometry is a reference, not a required mounting layout.
- ADE is one rigid input body, driven by the motor about A.
- ADE, DCG and GFH are the proximal, middle and distal finger bodies.
- The anatomical chain is A → D → G → H: A is MCP, D is PIP, G is DIP,
  and H is the fingertip reference.
- E, C and F are auxiliary pivots rigidly attached to their respective bodies.
  They are not additional anatomical joints.
- BC and EF are constant-length passive rods. Both closed loops must remain
  assembled on the same continuous branch. Rod crossings are not extra joints.

## Required motion

The initial finger is straight: AD, DG and GH are horizontal and collinear,
pointing from the base toward the fingertip. All three anatomical flexions start
at zero. Positive flexion is clockwise, downward from this open pose.

Driving ADE must produce coordinated downward flexion at A, D and G. All three
joint flexions must stay nonnegative and increase monotonically; the middle and
distal bodies must not counter-bend or reopen. A dipping fingertip alone does not
meet this requirement. Fingertip height need not remain monotonic during a deep
curl; the joint flexion directions define correct bending.

## Optimization objective

Optimize human-like joint motion of this finger chain. The objective is tracking
the measured MCP/PIP/DIP flexion references, with monotonic downward flexion and
valid loop closure. Mecha1 does not use the former HR4 alignment objective.

Use the per-finger anatomy in `designs/hand.yaml`. AD, DG and GH are fixed to the
proximal, middle and distal phalanx lengths. The default reference at normalized
curl progress s is `joint_angle(s) = s × curl_cap × measured_joint_maximum`.
The input angle at A sets s. This linear joint synergy is a declared first
reference model, editable when measured motion trajectories become available.

| Finger | Curl cap | MCP end | PIP end | DIP end |
|---|---:|---:|---:|---:|
| Index | 0.845 | 38.87° | 56.615° | 22.815° |
| Middle | 1 | 37° | 79° | 27° |
| Ring | 1 | 39° | 52° | 50° |
| Little | 0.705 | 45.825° | 31.02° | 23.97° |

Each finger has eight independent design variables: Bx/By, local Cx/Cy relative
to D, Ex/Ey relative to A, and local Fx/Fy relative to G. AB length and orientation
may change between designs; the default AB length search range is 5–60 mm.
E may lie above or below AD. The original E-above-AD placement is not required.
C and F are also free to change sides. The search starts with both E placements.

Require three visibly distinct, shaded rigid triangles ADE, DCG and GFH,
connected by exactly the two passive rods BC and EF. Default shape constraints
are at least 6 mm altitude from each anatomical span and at least 15° at every
triangle corner. These configurable synthesis limits prevent thin or collapsed
triangles; they are not anatomical measurements. Rod lengths are derived from
the straight pose and held constant over motion. Anatomical spans must not be
altered to improve the score.

## Acceptance and reporting

- Start straight; hold the optimized AB stationary; keep all rigid-body distances constant.
- Validate all three joint angles over at least 1,001 poses.
- Require no hyperextension or reopening, no assembly-branch changes, and
  positive circle-intersection margins throughout the commanded range.
- Default maximum joint-reference error is 5°. Report the actual maximum and
  RMS errors and all terminal angles.
- Check the nonadjacent first and third anatomical segments for a default
  2 mm centreline clearance. This is a planar kinematic check, not a plate,
  bearing or out-of-plane packaging certification.
- Store frozen inputs and numerical outputs per finger, with one overall
  analysis directory and a motion GIF by default.

## Visualization

Use A–H labels consistently. Make the three finger bodies ADE / DCG / GFH and
their anatomical spans AD / DG / GH clearly distinguishable. Draw AB as a ground
bar/support, so it cannot be confused with a fourth finger triangle. Show actual MCP,
PIP and DIP flexion values. The default demonstration must move from horizontal
to downward curl and allow dragging, a curl slider, play/pause and reset.

Preserve the original nominal geometry as a selectable reference. If that
geometry cannot produce the required motion, label the limitation explicitly;
do not reverse axes or fake independent joint rotations to conceal it.
Use `tests/visualize_mechanism.py` with a mechanism selector for Mecha1/2/3.
