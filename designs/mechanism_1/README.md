# Mechanism 1

The original design now lives here, with the same A–H labels used by Mechanism 2.
`mechanism.yaml` is the nominal definition; `nominal_geometry.yaml` preserves the
original dimensions from commit `5cfa699`. Original CAD views, notes and the old
project README are preserved under `sources/` as historical material.

AB is the fixed base. ADE is the moving input body, driven about A. The other
members are BC, CDG, EF and FGH. The six-body, seven-revolute-joint core has two
closed loops and one planar DOF. H is the output reference on FGH.

## Manipulate the original mechanism

Activate the `kinematic-chain` environment, then run:

```bash
python tests/visualize_mechanism1.py
```

The script opens an interactive plot when a graphical Matplotlib backend is
available and otherwise serves the browser manipulator locally. Use `--browser`
to choose the browser explicitly.

Drag any moving joint (including H), scrub the motor-angle slider, or use Play,
Reset and the step buttons. Space toggles playback, R resets, and the arrow keys
step the input. All manipulation follows the same one-DOF loop solution; A and
B cannot be dragged. The original nominal dimensions admit a connected range
from -90 degrees to +16.25 degrees in the default requested window. Positive
angles are clockwise. The viewer stops before loop closure is lost.

```bash
python tests/visualize_mechanism1.py --check
python tests/visualize_mechanism1.py --html
python tests/visualize_mechanism1.py --render
```

`--html` writes `analysis/interactive.html`, a standalone browser viewer with
the same slider, drag and playback controls. `--render` also generates a preview,
motion GIF and invariant checks. This viewer uses the original geometry from
the supplied diagram, with no added HR4 rod.

## Optimize Mecha1 with the selected HR4 interface

```bash
./run_optimization.sh --design mecha1 --version V1
# Select one finger:
./run_optimization.sh --design mechanism1 --finger index --version V1
```

The grouped configuration is
`src/co-optimization/config/mechanism1/optimization.yaml`. As requested, the
objective is the same fixed 10 mm dorsal HR4 interface used for Mecha2:
straight finger and surface-normal rod initially, followed by worst-case
alignment minimization with closure, monotonic input and sampled clearance
constraints. This is separate from the historical joint-mimicking objective.

AB coordinates and length remain fixed. AD and the other moving-body dimensions
may change; motor angles prescribe ADE rotation about A. ADE is included as a
moving plate in collision checks. D is moving and receives no ground-mount
exemption. The intentional mounting neighborhood is around A.

The shared hand definition supplies per-finger anatomy and curl caps. The
Mecha2 per-finger input files supply the shared hand-context schema; their core
geometry and placement references are replaced by Mecha1's own definition.
Results go under `candidates/<version>/<finger>/{input,output}/`, with one shared
`candidates/<version>/analysis/` and a default GIF for accepted motion.
Rejected motions are recorded explicitly and do not produce force predictions.
