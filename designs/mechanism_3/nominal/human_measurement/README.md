# Human measurement analysis

Generated locally with MuJoCo from `assets/human_hand.xml`. The right-hand model uses rounded palm and phalanx blocks, matching the planar abstraction in 3D. No dimensions are estimated from the rendered figure.

## Measurement-table inconsistency

- **Little finger:** root X -3 mm + signed AD offset -50 mm = **-53 mm**, but the table records **-47 mm** (difference +6 mm). Source values are preserved; resolve the sign/total convention before using this value for mounting.

## Recorded dimensions

| Digit | Finger | Proximal (mm) | Middle (mm) | Distal (mm) | Total (mm) | Root X (mm) | Straight tip X (mm) |
|---|---|---:|---:|---:|---:|---:|---:|
| 1 | Thumb | 30 | — | 30 | 60 | pending | pending |
| 2 | Index | 40 | 25 | 25 | 90 | +0 | 90 |
| 3 | Middle | 49 | 27 | 27 | 103 | +6 | 109 |
| 4 | Ring | 44 | 26 | 26 | 96 | +2 | 98 |
| 5 | Little | 34 | 23 | 23 | 80 | -3 | 77 |

Finger length order: middle (103 mm) > ring (96 mm) > index (90 mm) > little (80 mm). The longest/shortest ratio is 1.288. All four middle and distal phalanges have equal recorded lengths within each finger.

Straight tip X is root X plus the sum of phalanx lengths, assuming all finger segments point along +X. It is a reference extension pose, not a measured operating pose or a workspace boundary. The thumb total starts at its own MCP and excludes the CMC/metacarpal.

## Mounting offsets

| Finger | Root X (mm) | AD group | Signed AD offset (mm) | Recorded table X (mm) | Calculated X (mm) | Recorded minus calculated (mm) |
|---|---:|---|---:|---:|---:|---:|
| Index | +0 | short | +0 | +0 | +0 | +0 |
| Middle | +6 | long | -50 | -44 | -44 | +0 |
| Ring | +2 | short | +0 | +2 | +2 | +0 |
| Little | -3 | long | -50 | -47 | -53 | +6 |

The measurement table defines `X total = finger-base X offset + signed AD mounting offset`. These offsets belong to mounting bookkeeping; they do not change anatomical phalanx lengths. The archived optimizer stores the long-mount increment as a positive magnitude, while this table uses a negative signed offset. Both the root offsets and offset magnitudes match the archive. Absolute motor-pivot positions require the mechanism's mount geometry and coordinate transform; the table total is not an absolute motor-pivot coordinate.

## Other parameters in the hand model

`designs/measurements/hand.yaml` also contains a planar palm block of 90 × 25 mm and proximal/middle/distal block widths of 20/15/10 mm. These are existing model parameters, not additional measurements established by this report or a measured whole-hand breadth. Extrusion depths follow these model parameters; transverse breadths are illustrative.

| Finger | MCP reference flexion (deg) | PIP (deg) | DIP (deg) | Source angle uncertainty (deg) |
|---|---:|---:|---:|---:|
| Index | 46 | 67 | 27 | ±5 |
| Middle | 37 | 79 | 27 | ±5 |
| Ring | 39 | 52 | 50 | ±5 |
| Little | 65 | 44 | 34 | ±5 |

These are the configured curled-reference angles. The objective files describe manual polyline estimates from drawings, ignoring perspective and line thickness, with handwritten centimetre lengths converted to millimetres. They are not certified anatomical motion limits. No measurement uncertainty for the segment lengths is specified.

## Missing measurements and implications

- Root Y coordinates for all four fingers are pending; thumb global X/Y and CMC orientation are also pending. Lateral finger spacing and thumb position in the 3D figure are illustrative. A complete multi-finger hand placement cannot be reconstructed yet.
- Z coordinates, out-of-plane joint axes, finger abduction/adduction and mounting tolerances are not specified by this index. The 3D model uses illustrative breadths and placements for these missing dimensions; they are isolated in `assets/human_hand_layout.yaml` and do not overwrite measured anatomy.
- The anatomy can size the existing planar finger chains. It does not by itself establish HI alignment, mechanism closure, collision clearance or force transmission. Mechanism 3's inherited seed is not validated by this measurement report.

## Consistency checks and sources

The generator validates phalanx sums and reports X-offset arithmetic discrepancies, compares the four finger lengths against both `designs/measurements/hand.yaml` and the per-finger objective YAMLs, compares reference angles against those objectives, and compares thumb lengths against the shared hand definition and root/mount offsets against archived records. It stops on disagreement between length/angle inputs or archived offsets, records the table-total discrepancy separately, and leaves missing coordinates unassigned.

- `designs/measurements/FINGER_DIMENSIONS.txt`: human-readable length and signed-offset index.
- `designs/measurements/hand.yaml`: Mechanism 3 anatomy and reference flexion parameters.
- `designs/measurements/<finger>.yaml`: length and reference-angle inputs and measurement method.
- `designs/mechanism_2/candidates/_archive/four_finger_offsets_2026_11_17/summary.json`: root offsets and mount-offset magnitudes.
- `designs/measurements/hand.yaml` / `thumb`: user-specified 60/30/30 mm thumb link lengths and retained skin depths.

## Model and visualization

- `assets/human_hand.xml`: self-contained MJCF, metres, 20 hinge coordinates with two thumb couplings (18 independent DOFs), fixed palm. Hand-frame +X points to fingertips, +Y toward the thumb, +Z dorsally; the model is presented upright in world +Z.
- `assets/human_hand_layout.yaml`: illustrative transverse layout, breadths, thumb pose and cameras; anatomical lengths remain in existing source files.
- `src/analysis/human_hand.py`: shared XML builder, pose/length checks and MuJoCo rendering.
- `tests/visualize_human_hand.py`: visualization entry point.

From the repository root with the project environment active:

```bash
# Interactive MuJoCo viewer; Space toggles a reference curl, R resets.
python tests/visualize_human_hand.py
# Rebuild the XML, check geometry, and save the pictured report without opening a window.
MUJOCO_GL=egl python tests/visualize_human_hand.py --render
# Compile and check distances without a renderer.
python tests/visualize_human_hand.py --check
```

The builder reads the current measurement index and shared hand YAML before writing the XML. Every hinge is kinematic: the eleven zero-gain channels are UI-only controls, with no physical forces or calibrated inertia. The thumb reads hinge limits, flexion coupling and link directions from `assets/inspire_hand/right_hand.xml`: one longitudinal opposition/rotation hinge and three flexion hinges coupled 1:1:0.8, giving two independent thumb controls. Its flexion plane is calibrated parallel to the palm at 0 degrees open and perpendicular at 90 degrees opposed/closed. The `thumb_rotation_deg` slider displays this palm-relative angle directly (0–90), overriding the robot mounting roll and rotation stops. The flexion hinges retain the reference 0–0.5, 0–0.5 and 0–0.4 rad limits. Slider input and manual joint edits are clamped to these bounds. The user-specified thumb links are 60/30/30 mm (metacarpal/proximal/distal), stored in `designs/measurements/hand.yaml`; base placement remains illustrative. The thumb base attaches directly on the palmar side of the palm; there is no separate socket or spacer. Its illustrative base position is (−66, −12.5, −35) mm in the hand frame, selected to allow separate index and middle fingertip opposition poses while retaining phalanx clearance. There are exactly three moving thumb links: metacarpal, proximal and distal. Opposition and base flexion share the metacarpal root, removing the reference mounting link and its offset. The metacarpal skin extends 5 mm behind that shared pivot to meet the palm; adjacent skin overlaps there, while the two phalanges stay clear. Flexion limits and coupling ratios come from the reference. Its mounting roll and tiny frame skew are removed; the thumb bone offsets are projected into a common zero-angle flexion plane. This is a human-size adaptation with a palm-relative angle convention, not identical robot geometry. Joint limits are reference pose ranges, not certified human motion limits. A sampled sweep checks the moving thumb against the main palm; contact physics and interactions with the other fingers are not calibrated. Missing transverse measurements are represented only by named illustrative layout parameters. Joint-to-joint lengths are checked in open, half-curl and full reference-curl poses.

The local viewer and offscreen renderer use the [official MuJoCo Python API](https://mujoco.readthedocs.io/en/3.3.7/python.html). The right sidebar Control section has four finger-curl sliders, four independent finger-spread sliders in degrees (illustrative −20 to +20 degree ranges), separate thumb rotation and flexion sliders, and a joint-indicator visibility slider; the Joint section lists twenty hinge coordinates with two thumb couplings. Index and little curl controls are capped at 0.845 and 0.705 respectively; animation and scripted poses obey those caps. Manual joint edits persist. Larger charcoal spheres and thin hinge-axis lines are XML geoms attached directly to each joint body at its true pivot. They rotate with the hand and use normal depth occlusion; their positions never depend on the camera. Space toggles a reference animation and R resets. Keys 1 and 2 load the saved index and middle fingertip opposition poses from `assets/human_hand_layout.yaml`; the distal skin surfaces meet within 0.01 mm in the geometric check. These are geometric pose checks, without contact dynamics. The PNG and SVG show back and palm views of a right hand; `thumb_rotation.png` shows 0/45/90-degree opposition with flexion held open; the CSV preserves the original measurements and explicitly flags the little-finger X-total discrepancy above.
