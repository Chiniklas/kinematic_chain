# Kinematic-chain project handover

The supported optimization workflow is `run_optimization.sh`, backed by
`src/co-optimization/optimizer.py` and design-specific interface adapters in
`src/co-optimization/design_adapters.py`. Use the root README for commands and
the current output layout. The earlier optimization workflow has been removed.

## Design and anatomy

- Mechanism 1 now lives in `designs/mechanism_1/`: fixed AB, ADE driven about A,
  same A–H connectivity. `tests/visualize_mechanism.py --mechanism mecha1` provides a slider,
  draggable moving joints, playback, reset and standalone HTML export. Its
  optimization adapter tracks human-like MCP/PIP/DIP downward flexion.

- Mechanism 2: one-input A–H six-bar, loops A–B–C–D–A and D–G–F–E–D.
  ADE is ground; CDG and FGH are rigid ternary bodies. H–R4 is fixed at 10 mm,
  with revolute joints at both ends and R4 on the upper distal midpoint.
- Mechanism 3: the same core, with the palmar attachment, rod length and alignment
  requirement from `designs/mechanism_3/mechanism.yaml`. Hardware joint
  definitions are pending, so its force model is unavailable.
- `designs/measurements/hand.yaml` is the current anatomy input. `designs/measurements/`
  retains the finger drawings and measurement estimates. `designs/measurements/FINGER_DIMENSIONS.txt`
  records lengths and root/mount offsets; unknown measurements remain pending.
- The human thumb has exactly three links, 60/30/30 mm. Four long fingers have
  independent spread controls; index/little curl caps are 0.845/0.705.

## Optimization and analysis

Four independent per-finger designs start from straight fingers and surface-normal
rods. AD, installed phase, mount tilt and clearance remain fixed. The solver
fits feasible assemblies, then minimizes worst rod misalignment under fixed
closure, monotonic input, link-bound and sampled clearance constraints. Defaults
compare three starts, optimize at 41 poses and validate at 1,001 poses.

V8 is the retained Mechanism 2 result. Inputs and numerical outputs are stored
per finger; plots, tables and the default motion GIF are combined under
`designs/mechanism_2/candidates/V8/analysis/`. FGH is shaded as a triangle.

Run checks with the project environment active:

```bash
python -m unittest discover -s tests -v
./run_analysis.sh designs/mechanism_2/candidates/V8
```

Clearance is sampled and planar. Normalized force gains assume an ideal pin-ended
rod. Friction, compliance, backlash, actuator limits and cross-finger 3D packaging
are not calibrated by this analysis.

## Design history and preservation

`docs/design_history/README.md` traces the original joint-mimicking finger concept
and its transition to Mechanism 2. Original notes and CAD images were recovered
from Git history without restoring an obsolete executable workflow.

`designs/mechanism_2/candidates/_archive/` preserves historical design evidence.
`tools/normalize_candidate_versions.py` rebuilds retained V1–V7 reports from those
records using the shared solver, without performing optimization. Archived scripts
are historical sources, not supported entry points.
