"""Generate TactiVector's four optimized finger rows in its existing Onshape CSV schema.

The CAD reference CSV supplies the physical bore sizes and the measured motor mate
coordinate conventions. The candidate supplies the geometry and the q=0 pose.
Rows outside the four-finger optimization (including the thumb) are preserved.
"""
import argparse
import cmath
import csv
import math
import os
import tempfile
from pathlib import Path

import yaml


FINGERS = ("index", "middle", "ring", "little")
LINKS = ("ab", "bc", "cd", "cg", "ef", "fg", "gh", "ad", "ae", "de", "dg", "fh")


def load_yaml(path):
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def angle(vector):
    return math.degrees(cmath.phase(vector))


def finger_parameters(directory, ref):
    graph = load_yaml(directory / "mechanism.yaml")
    params = load_yaml(directory / "output" / "parameters.yaml")
    if params["units"] != "mm" or graph["mechanism"]["dimension_units"] != "mm":
        raise ValueError(f"{directory.name}: expected millimetres")
    points = {n["id"]: complex(*n["initial_position_mm"]) for n in graph["nodes"]
              if n["id"] in "abcdefgh" and len(n["id"]) == 1}
    values = {}
    for pair in LINKS:
        length = abs(points[pair[1]] - points[pair[0]])
        expected = params["link_lengths_mm"]["L_" + pair]
        if length <= 0 or not math.isclose(length, expected, abs_tol=0.00001):
            raise ValueError(f"{directory.name}: {pair.upper()} disagrees with output/parameters.yaml")
        values[pair.upper() + "_mm"] = length
    for label, sequence in (("CDG", "dcg"), ("FGH", "fgh")):
        i, j, k = (points[c] for c in sequence)
        values[label + "_Angle_deg"] = angle((k - j) / (i - j))
    for label in "de":
        position = points[label] - points["a"]
        values[label.upper() + "_x_mm"] = position.real
        values[label.upper() + "_y_mm"] = position.imag
    q_min, q_max = params["motor_input_range_deg"]
    actuator = next(a for a in graph["actuators"] if a["id"] == "input_q")
    if q_min != 0 or q_max <= 0 or actuator["positive_direction"] != "clockwise":
        raise ValueError(f"{directory.name}: expected a clockwise stroke starting at q=0")
    # Recover handedness from the measured Onshape mate at q=0. The signed
    # angle is an encoder coordinate, independent of which limit is numerically lower.
    old_zero = float(ref["InputAngle_deg"])
    lo, hi = (float(ref[k]) for k in ("Onshape_A_Min_deg", "Onshape_A_Max_deg"))
    if hi <= lo:
        raise ValueError(f"{directory.name}: invalid reference mate limits")
    if math.isclose(old_zero, lo, abs_tol=0.002):
        direction = 1
    elif math.isclose(old_zero, hi, abs_tol=0.002):
        direction = -1
    else:
        raise ValueError(f"{directory.name}: reference zero must be a measured stroke endpoint")
    tilt = params["mount"]["ad_tilt_deg"]
    if not math.isclose(tilt, float(ref["AD_Tilt_deg"]), abs_tol=0.002):
        raise ValueError(f"{directory.name}: recalibrate the CAD mate for the changed carrier tilt")
    crank_angle = angle(points["b"] - points["a"])
    delta = math.remainder(crank_angle - float(ref["AB_AbsoluteAngle_deg"]), 360)
    zero = old_zero - direction * delta
    end = zero + direction * q_max
    values.update(InputAngle_deg=zero, AB_AbsoluteAngle_deg=crank_angle,
                  AD_Tilt_deg=tilt, Motor_q_min_deg=q_min, Motor_q_max_deg=q_max,
                  Onshape_A_Min_deg=min(zero, end), Onshape_A_Max_deg=max(zero, end))
    # The finger model records the dorsal contour in the MCP frame. P is on
    # the opposite (palmar) face, under the midpoint of the distal phalanx.
    hand = graph["human_hand_model"]
    joints = {j["id"]: complex(*j["position_mm"]) for j in hand["joints"]}
    distal = next(p for p in hand["phalanges"] if p["id"] == "distal_phalanx")
    along = joints["hand_tip"] - joints["hand_dip"]
    r4 = (points["d"] - 1j * params["mount"]["dorsal_clearance_mm"]
          + joints["hand_distal_contact"] - joints["hand_mcp"])
    pad = r4 - 1j * along / abs(along) * distal["width_mm"]
    rod = r4 - points["h"]
    if not math.isclose(abs(rod), params["link_lengths_mm"]["L_tip_rod"], abs_tol=0.001):
        raise ValueError(f"{directory.name}: rod length at anatomical zero disagrees with optimizer")
    values["H_Zero_From_GH_deg"] = angle((pad - points["h"]) / (points["h"] - points["g"]))
    values["H_to_P_mm"] = abs(pad - points["h"])
    if not all(math.isfinite(v) for v in values.values()):
        raise ValueError(f"{directory.name}: non-finite geometry or pose")
    return {key: f"{v:.6f}" for key, v in values.items()}


def export(candidate, reference, output):
    with reference.open(newline="", encoding="utf-8-sig") as src:
        reader = csv.DictReader(src)
        fields = list(dict.fromkeys([*reader.fieldnames, "H_Zero_From_GH_deg", "H_to_P_mm"]))
        rows = [r for r in reader if any(r.values())]
    for finger in FINGERS:
        selected = [r for r in rows if r["finger"] == finger]
        if len(selected) != 1:
            raise ValueError(f"Expected exactly one {finger} row in reference CSV")
        selected[0].update(finger_parameters(candidate / finger, selected[0]))
    with tempfile.NamedTemporaryFile(mode="w", dir=output.parent, delete=False,
                                     newline="", encoding="utf-8") as tmp:
        tmp_path = Path(tmp.name)
        try:
            writer = csv.DictWriter(tmp, fieldnames=fields)
            writer.writeheader()
            writer.writerows(rows)
            tmp.flush()
            os.replace(tmp_path, output)
        finally:
            tmp_path.unlink(missing_ok=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("candidate", type=Path, help="candidate directory, e.g. designs/mechanism_2/candidates/V9")
    parser.add_argument("--cad-reference", type=Path, required=True, help="existing TactiVector CSV with calibrated mate endpoints")
    parser.add_argument("--output", type=Path, required=True, help="destination CSV")
    args = parser.parse_args()
    export(args.candidate, args.cad_reference, args.output)
