"""Generate the nominal human measurement report from existing project records."""
from __future__ import annotations

import csv
import json
from pathlib import Path
import re

import numpy as np
import yaml

FINGERS = ("index", "middle", "ring", "little")
SEGMENTS = ("proximal", "middle", "distal")
COLORS = {"proximal": "#f4bd96", "middle": "#f8d4b8", "distal": "#fbe7d6"}
INK = "#26364a"

MODEL_USAGE = """## Model and visualization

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
"""


def load_measurements(root: Path):
    """Read the English measurement index; reject disagreement with model inputs."""
    text = (root / "designs/measurements/FINGER_DIMENSIONS.txt").read_text()
    hand = yaml.safe_load((root / "designs/measurements/hand.yaml").read_text())
    records, offsets = {}, {}
    section = None
    headings = {"X Offsets and AD Mounting": "offsets",
                "Human Thumb Phalanx": "thumb", "Human Finger Phalanx": "fingers"}
    for line in text.splitlines():
        for heading, name in headings.items():
            if line.startswith(heading) or line.startswith("Mecha2 " + heading):
                section = name
        match = re.match(r"^([1-5])\s+(Thumb|Index|Middle|Ring|Little)\s+(.+)$", line)
        if not match:
            continue
        digit, finger, content = match.groups()
        finger = finger.lower()
        fields = content.split()
        if section == "offsets":
            x, group, word, mount, total = fields[:5]
            if word != "mount" or group not in {"Short", "Long"} or "Pending" not in fields[5:]:
                raise ValueError(f"Unsupported coordinate record: {line}")
            offsets[finger] = {"root_x_mm": float(x), "root_y_mm": None,
                              "mount_group": group.lower(), "mount_offset_x_mm": float(mount),
                              "mount_reference_x_mm": float(total)}
        elif section in {"thumb", "fingers"}:
            segments = ("proximal", "distal") if section == "thumb" else SEGMENTS
            values = [float(value) for value in fields]
            if len(values) != len(segments) + 1 or any(value <= 0 for value in values):
                raise ValueError(f"Invalid phalanx lengths: {line}")
            lengths = dict(zip(segments, values[:-1]))
            if not np.isclose(sum(lengths.values()), values[-1]):
                raise ValueError(f"Phalanx sum disagrees with total for {finger}")
            records[finger] = {"digit": int(digit), "finger": finger,
                              "lengths_mm": lengths, "total_mm": values[-1]}
    if set(records) != {"thumb", *FINGERS} or set(offsets) != set(FINGERS):
        raise ValueError("The measurement index must contain all five length rows and four offset rows")
    archive = root / "designs/mechanism_2/candidates/_archive"
    saved_offsets = json.loads((archive / "four_finger_offsets_2026_11_17/summary.json").read_text())
    for finger in FINGERS:
        record = records[finger]
        record.update(offsets[finger])
        record["calculated_mount_reference_x_mm"] = record["root_x_mm"] + record["mount_offset_x_mm"]
        record["mount_reference_error_mm"] = record["mount_reference_x_mm"] - record["calculated_mount_reference_x_mm"]
        model = hand["fingers"][finger]
        objective = yaml.safe_load((root / f"designs/measurements/{finger}.yaml").read_text())
        if record["lengths_mm"] != model["phalanx_lengths_mm"] or record["lengths_mm"] != objective["phalanx_lengths_mm"]:
            raise ValueError(f"Phalanx lengths disagree between the index, hand YAML and objective for {finger}")
        for joint, angle in model["joint_flexion_max_deg"].items():
            if angle != objective["joint_flexion_ranges_deg"][joint]["max"]:
                raise ValueError(f"Reference flexion angles disagree for {finger}/{joint}")
        saved = saved_offsets["results"][finger]
        if record["root_x_mm"] != saved["finger_root_forward_offset_mm"] or abs(record["mount_offset_x_mm"]) != saved["motor_mount_offset_mm"]:
            raise ValueError(f"Offsets disagree with the archived record for {finger}")
        record["straight_tip_x_mm"] = record["root_x_mm"] + record["total_mm"]
        record["joint_flexion_max_deg"] = model["joint_flexion_max_deg"]
        record["angle_uncertainty_deg"] = objective["measurement"]["angular_uncertainty_deg"]
    thumb = hand["thumb"]["phalanx_lengths_mm"]
    if any(records["thumb"]["lengths_mm"][key] != thumb[key] for key in ("proximal", "distal")):
        raise ValueError("Thumb lengths disagree with the shared hand definition")
    return [records[name] for name in ("thumb", *FINGERS)], hand


def write_analysis(output: Path, records, hand):
    by_name = {record["finger"]: record for record in records}
    lines = ["# Human measurement analysis", "",
             "Generated locally with MuJoCo from `assets/human_hand.xml`. The right-hand model uses rounded palm and phalanx blocks, matching the planar abstraction in 3D. No dimensions are estimated from the rendered figure.", "",
             "## Measurement-table inconsistency", ""]
    errors = [record for record in records if not np.isclose(record.get("mount_reference_error_mm", 0), 0)]
    if errors:
        for row in errors:
            lines.append(f"- **{row['finger'].title()} finger:** root X {row['root_x_mm']:+g} mm + signed AD offset {row['mount_offset_x_mm']:+g} mm = **{row['calculated_mount_reference_x_mm']:+g} mm**, but the table records **{row['mount_reference_x_mm']:+g} mm** (difference {row['mount_reference_error_mm']:+g} mm). Source values are preserved; resolve the sign/total convention before using this value for mounting.")
    else:
        lines.append("All table X totals agree with root X plus the signed AD offset.")
    lines += ["", "## Recorded dimensions", "",
             "| Digit | Finger | Proximal (mm) | Middle (mm) | Distal (mm) | Total (mm) | Root X (mm) | Straight tip X (mm) |",
             "|---|---|---:|---:|---:|---:|---:|---:|"]
    for record in records:
        lengths = record["lengths_mm"]
        middle = f"{lengths['middle']:g}" if "middle" in lengths else "—"
        root_x = f"{record['root_x_mm']:+g}" if "root_x_mm" in record else "pending"
        tip_x = f"{record['straight_tip_x_mm']:g}" if "straight_tip_x_mm" in record else "pending"
        lines.append(f"| {record['digit']} | {record['finger'].title()} | {lengths['proximal']:g} | {middle} | {lengths['distal']:g} | {record['total_mm']:g} | {root_x} | {tip_x} |")
    ordered = sorted((by_name[name] for name in FINGERS), key=lambda row: row["total_mm"], reverse=True)
    ranking = " > ".join(f"{row['finger']} ({row['total_mm']:g} mm)" for row in ordered)
    ratio = ordered[0]["total_mm"] / ordered[-1]["total_mm"]
    lines += ["", f"Finger length order: {ranking}. The longest/shortest ratio is {ratio:.3f}. All four middle and distal phalanges have equal recorded lengths within each finger.", "",
              "Straight tip X is root X plus the sum of phalanx lengths, assuming all finger segments point along +X. It is a reference extension pose, not a measured operating pose or a workspace boundary. The thumb total starts at its own MCP and excludes the CMC/metacarpal.", "",
              "## Mounting offsets", "",
              "| Finger | Root X (mm) | AD group | Signed AD offset (mm) | Recorded table X (mm) | Calculated X (mm) | Recorded minus calculated (mm) |",
              "|---|---:|---|---:|---:|---:|---:|"]
    for name in FINGERS:
        row = by_name[name]
        lines.append(f"| {name.title()} | {row['root_x_mm']:+g} | {row['mount_group']} | {row['mount_offset_x_mm']:+g} | {row['mount_reference_x_mm']:+g} | {row['calculated_mount_reference_x_mm']:+g} | {row['mount_reference_error_mm']:+g} |")
    lines += ["", "The measurement table defines `X total = finger-base X offset + signed AD mounting offset`. These offsets belong to mounting bookkeeping; they do not change anatomical phalanx lengths. The archived optimizer stores the long-mount increment as a positive magnitude, while this table uses a negative signed offset. Both the root offsets and offset magnitudes match the archive. Absolute motor-pivot positions require the mechanism's mount geometry and coordinate transform; the table total is not an absolute motor-pivot coordinate.", "",
              "## Other parameters in the hand model", "",
              f"`designs/measurements/hand.yaml` also contains a planar palm block of {hand['palm']['length_mm']:g} × {hand['palm']['width_mm']:g} mm and proximal/middle/distal block widths of " + "/".join(f"{hand['phalanx_widths_mm'][key]:g}" for key in SEGMENTS) + " mm. These are existing model parameters, not additional measurements established by this report or a measured whole-hand breadth. Extrusion depths follow these model parameters; transverse breadths are illustrative.", "",
              "| Finger | MCP reference flexion (deg) | PIP (deg) | DIP (deg) | Source angle uncertainty (deg) |",
              "|---|---:|---:|---:|---:|"]
    for name in FINGERS:
        row = by_name[name]
        angles = row["joint_flexion_max_deg"]
        lines.append(f"| {name.title()} | {angles['mcp']:g} | {angles['pip']:g} | {angles['dip']:g} | ±{row['angle_uncertainty_deg']:g} |")
    lines += ["", "These are the configured curled-reference angles. The objective files describe manual polyline estimates from drawings, ignoring perspective and line thickness, with handwritten centimetre lengths converted to millimetres. They are not certified anatomical motion limits. No measurement uncertainty for the segment lengths is specified.", "",
              "## Missing measurements and implications", "",
              "- Root Y coordinates for all four fingers are pending; thumb global X/Y and CMC orientation are also pending. Lateral finger spacing and thumb position in the 3D figure are illustrative. A complete multi-finger hand placement cannot be reconstructed yet.",
              "- Z coordinates, out-of-plane joint axes, finger abduction/adduction and mounting tolerances are not specified by this index. The 3D model uses illustrative breadths and placements for these missing dimensions; they are isolated in `assets/human_hand_layout.yaml` and do not overwrite measured anatomy.",
              "- The anatomy can size the existing planar finger chains. It does not by itself establish HI alignment, mechanism closure, collision clearance or force transmission. Mechanism 3's inherited seed is not validated by this measurement report.", "",
              "## Consistency checks and sources", "",
              "The generator validates phalanx sums and reports X-offset arithmetic discrepancies, compares the four finger lengths against both `designs/measurements/hand.yaml` and the per-finger objective YAMLs, compares reference angles against those objectives, and compares thumb lengths against the shared hand definition and root/mount offsets against archived records. It stops on disagreement between length/angle inputs or archived offsets, records the table-total discrepancy separately, and leaves missing coordinates unassigned.", "",
              "- `designs/measurements/FINGER_DIMENSIONS.txt`: human-readable length and signed-offset index.",
              "- `designs/measurements/hand.yaml`: Mechanism 3 anatomy and reference flexion parameters.",
              "- `designs/measurements/<finger>.yaml`: length and reference-angle inputs and measurement method.",
              "- `designs/mechanism_2/candidates/_archive/four_finger_offsets_2026_11_17/summary.json`: root offsets and mount-offset magnitudes.",
              "- `designs/measurements/hand.yaml` / `thumb`: user-specified 60/30/30 mm thumb link lengths and retained skin depths.", "",
              ]
    (output / "README.md").write_text("\n".join(lines) + "\n" + MODEL_USAGE)


def write_measurement_csv(output: Path, records):
    fields = ["digit", "finger", "proximal_mm", "middle_mm", "distal_mm", "total_mm",
              "root_x_mm", "root_y_mm", "mount_group", "mount_offset_x_mm", "mount_reference_x_mm",
              "calculated_mount_reference_x_mm", "mount_reference_error_mm", "straight_tip_x_mm"]
    with (output / "measurements.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, lineterminator="\n")
        writer.writeheader()
        for record in records:
            row = {key: record.get(key) for key in fields}
            row.update({f"{segment}_mm": record["lengths_mm"].get(segment) for segment in SEGMENTS})
            writer.writerow(row)
