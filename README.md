# Force-feedback glove mechanism design

This project studies finger linkages for force feedback and kinematic compatibility
with dexterous robot hands. Current analysis establishes geometric compatibility;
it does not establish a calibrated fingertip force or impedance model.

## Definitions and retained designs

- `designs/hand.yaml`: shared anatomical dimensions for Mechanism 3.
- `designs/mechanism_2/nominal/mechanism.yaml`: legacy long-mount baseline.
- `designs/mechanism_2/per_finger/<finger>/mechanism.yaml`: V7 starting geometries.
- `designs/mechanism_2/candidates/V8/<finger>/`: current fixed-10-mm optimized candidates; V7 remains the historical reference.
- `designs/mechanism_3/mechanism.yaml`: inherited core with R4 on the distal palmar
  surface and required normal HI alignment. H is unchanged; the seed is infeasible.

Each generated or retained candidate follows one contract:

```text
candidate/
  input/
    configuration.yaml   # Frozen configuration and provenance
    mechanism.yaml       # Starting geometry, when available
  mechanism.yaml         # Resulting mechanism definition and recorded motion
  output/
    parameters.yaml      # Resulting dimensions, mounting and motion range
    link_lengths.csv     # Every resulting link length
    result.yaml          # Optimizer/validation results and acceptance
    history.csv          # Iteration history, when available
  analysis/
    abstraction/         # Mechanism/combined drawings, tables, optional animation
    workspace/           # Motion plots, samples and constraint summary
    torque/              # Gravity report or explicit not-evaluated status
```

Historical input gaps are recorded explicitly. Native thumb models retain their
original parameter format and archived validation; they are not evaluated using the
three-phalanx finger model. Torque is not inferred when a load model is absent.
Raw inputs, JSON, logs, CAD and reproduction scripts remain under
`designs/mechanism_2/candidates/_archive/` for provenance, outside the active workflow.
See [the candidate index](designs/mechanism_2/candidates/README.md).

## Environment

```bash
conda env create -f environment.yml
conda activate kinematic-chain
```

## One analysis entry point

```bash
./run_analysis.sh designs/mechanism_2/per_finger/index/mechanism.yaml
./run_analysis.sh designs/mechanism_2/candidates/V7/index/mechanism.yaml
./run_analysis.sh designs/mechanism_3/mechanism.yaml
```

The Python implementation is `src/analysis/run.py`. It shares the geometry solvers
and renderer; it writes the same abstraction/workspace/torque groups for every
supported definition. Default output is `analysis/` beside a definition. Mechanism
3 configures its baseline output as `nominal/analysis/` in its definition YAML.
Use `--output-dir DIR` for one definition, `--finger NAME` to narrow its targets,
or pass several files/a directory tree.

The simplified right-hand 3D model is `assets/human_hand.xml`. The visualization
entry point lives in `tests/`; it builds the XML from the recorded lengths and
keeps unmeasured transverse placement in `assets/human_hand_layout.yaml`.

```bash
python tests/visualize_human_hand.py             # Interactive MuJoCo viewer
python tests/visualize_human_hand.py --render    # Save the 3D demonstration
python tests/visualize_human_hand.py --check     # Verify segment lengths, no window
```

Rendered views and the measurement analysis are saved under
`designs/mechanism_3/nominal/human_measurement/`.

The human viewer opens its right sidebar: **Control** contains independent finger
curl and sideways spread sliders and joint-marker visibility; **Joint** edits individual hinges.
The thumb follows the extracted Inspire MJCF: longitudinal base rotation/opposition
and three flexion hinges coupled 1:1:0.8 (two independent thumb DOFs).
The thumb has three moving links; opposition and base flexion share its palm
attachment, with no additional mounting link. Each other finger has independent
MCP sideways motion (illustrative −20° to +20°) in addition to its three flexion hinges.
The thumb rotation slider uses degrees relative to the palm plane: **0° open
(parallel)** to **90° closed/opposed (perpendicular)**. Both sliders and manual
edits respect the joint ranges. Thumb link lengths are 60/30/30 mm from palm to tip.
Index and little curl controls stop at 0.845 and 0.705 respectively.
Press **1** for index opposition or **2** for middle opposition in the human viewer. Larger charcoal spheres sit at the actual joint pivots, with thin hinge
axes attached to the same bodies. They use normal depth occlusion and do not move with the camera. Back/palm views use a consistent
right-hand convention; positive flexion bends toward the palm. Manual edits persist.

Additional hand entries:

```bash
python tests/visualize_leap_hand.py              # 16-actuator LEAP Hand
python tests/visualize_leap_hand.py --check      # Stepped control validation
python tests/visualize_inspire_hand.py           # Existing extracted 6-control MJCF
python tests/visualize_tiangong_upperbody.py      # Existing upper-body MJCF
```

`assets/leap_hand/` contains pinned upstream Menagerie files and their MIT license;
its `analysis/` records the control tests. The Inspire hand is extracted directly
from the existing `tiangong_infra_ws` half-body XML, without USD/URDF conversion:

- `assets/inspire_hand/right_hand.xml`: six independent hand controls; source
  transforms, gains, ranges and mimic couplings retained.
- `assets/tiangong_upperbody/upperbody.xml`: the supplied upper body (head and
  right arm articulated, left arm static), with only its mesh lookup path changed.
- `assets/tiangong2pro/meshes/`: shared verified STL payloads;
  `assets/tiangong2pro/source.json` records source revision and hashes.

Both entries accept `--check`, `--render` and `--smoke-seconds`. They load the MJCF
files directly and never rebuild from USD. The stopped draft USD converter has
been removed from the active source tree. `assets/forgeultra/` remains a separate
historical source bundle, not the active Inspire visualization asset.

## Optimize a mechanism design

Activate the `kinematic-chain` environment, then use the shared entry point:

```bash
./run_optimization.sh --design mechanism2 --version V8
./run_optimization.sh --design mechanism2 --finger index --version V8 --resume
./run_optimization.sh --design mechanism3 --finger middle --version V1
```

The main implementation is `src/co-optimization/optimizer.py`; interface adapters
are in `src/co-optimization/design_adapters.py`. Both supplied designs share the
A–H six-bar core. Their attachment surface, fixed rod length, required alignment
tolerance and eligibility for axial-force analysis belong to the design adapter.
A different linkage topology needs its own kinematic adapter.

Configurations are grouped by design:

- `src/co-optimization/config/mechanism2/optimization.yaml`: fixed 10 mm HR4,
  dorsal distal-midpoint R4, revolute H and R4, and straight/normal initialization.
- `src/co-optimization/config/mechanism3/optimization.yaml`: palmar R4 and fixed
  rod/alignment requirements read from `designs/mechanism_3/mechanism.yaml`.
  Its pending hardware joint definitions prevent an unsupported force prediction.

Every finger is optimized independently. The engine first fits an assembly,
then minimizes the maximum rod/tangent component with fixed-length closure,
monotonic motor motion, length bounds and hand-clearance constraints. Nine
initial coordinate parameters derive the eleven adjustable core dimensions;
the straight, normal starting attachment eliminates two free parameters.
AD, mount tilt, installed crank phase and mount clearance stay fixed.
The index curl cap is 0.845; little is 0.705; middle/ring are 1.0.

Three deterministic starts are compared using 41 collocation poses and an
independent 1,001-pose exact-closure replay. Acceptance requires the complete
motion and clearances to pass. Samples do not certify every continuous pose,
real cuff mechanics, actuator torque limits or cross-finger 3D clearance.

Outputs use `designs/mechanism_2/candidates/V8/<finger>/` and the input/output/
analysis contract above. Use `--output-dir` to choose another destination.
Existing records require explicit `--resume` before replacement.
Per-finger `analysis/torque/force_transmission.csv` reports ideal normalized cuff
force gains for confirmed pin-ended rods; it does not infer a real motor load.
The old Adam runner remains available through `run_optimization_legacy.sh` for
historical reproduction. Its profiles and target drawings are grouped under
`src/co-optimization/config/mechanism2/`.

Rebuild retained records without rerunning optimization:

```bash
python tools/normalize_candidate_versions.py --version V7
```

The historical source catalog is `tools/candidate_versions.yaml`; this command uses
the same candidate writer and analysis pipeline as new runs.

Optional animation:

```bash
python src/animate_design.py designs/mechanism_2/candidates/V7/index --finger index
```

## Validation

```bash
PYTHONDONTWRITEBYTECODE=1 MPLBACKEND=Agg python -m unittest discover -s tests -v
```

[handover.md](handover.md) preserves the historical modeling rationale; this README
and the candidate index define the current file layout.
