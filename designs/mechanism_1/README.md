# Mecha1 — dorsal HI hand coupling

The active design has **AB fixed**, with moving **ADE / DCG / GFH** and passive
rods **BC / EF**. A fixed **HI=10 mm** rod joins revolute H to revolute I at the
human distal phalanx's upper midpoint. See [requirements.md](requirements.md).

The hand must travel from straight to its specified curl limit. Mechanical
joint angles and initial articulation are free, so the mechanism can arch above
the straight hand. The objective minimizes HI's worst normal-alignment error,
subject to exact coupling and finite-size hand clearance. It does not match
mechanical MCP/PIP/DIP angles to the hand. Input power and the rear motor drive
are excluded from this round.

AB=20 mm and A=10 mm above each MCP remain shared by all four fingers. Mechanical
AD/DG/GH stay within ±5 mm of the full human phalanx measurements. All three
triangles retain 6 mm minimum altitude and 15° minimum interior angles.

## Run and inspect

```bash
./run_optimization.sh --design mecha1 --version V5
python tests/visualize_mechanism.py --mechanism mecha1 --browser
python src/analysis/run.py designs/mechanism_1/candidates/V4
```

Configuration is `src/co-optimization/config/mechanism1/optimization.yaml`.
The common viewer selects the newest accepted candidate for each finger.
Use the selector to switch fingers/mechanisms. Drag I/H or a linkage joint,
use the ADE input slider, or play the motion. The hand position is solved from
fixed HI closure on the selected passive branch. Separate readouts show hand
flexion, mechanical articulation and hand clearance.

The version's single `analysis/` contains the overall motion GIF, hand/assembly
plots, interface closure and clearance checks, and all sample coordinates.
Per-finger `input/` and `output/` retain settings, numerical starts and results.

## Scope and history

Capsule/filled-plate checks cover sagittal hand/link interference outside the
declared 4 mm contact region at I, with 0.5 mm fitting and 0.25 mm dense
acceptance clearances. Bearings, layered core rod/plate crossings, and full 3D
packing still need assembly dimensions. There is no calibrated force prediction.

The original definition and sources remain unchanged; `--profile original`
selects the original reference. V1/V2/V3 retain historical joint-tracking trials.
The rear-drive visualization is retained in `rear_drive.yaml` and is suppressed
for HI candidates. It has not been included in this optimization.
