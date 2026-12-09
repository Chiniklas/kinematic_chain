# Mecha1 — human-like finger linkage

See [requirements.md](requirements.md) for the current design and optimization
contract. AB is fixed. ADE is driven about A. The three finger bodies are
**ADE / DCG / GFH**, with anatomical spans **AD / DG / GH** and flexion joints
**A / D / G = MCP / PIP / DIP**.

The objective is coordinated, monotonic downward flexion from a horizontal,
straight pose. Mecha1's previous HR4 objective has been replaced by direct joint
motion tracking. Mecha2/3 retain their own rod-interface objectives.

## Manipulate and compare mechanisms

Activate `kinematic-chain`, then run:

```bash
python tests/visualize_mechanism.py --mechanism mecha1 --browser
python tests/visualize_mechanism.py --mechanism mecha2 --browser
python tests/visualize_mechanism.py --mechanism mecha3 --browser
```

`--design` is an alias for `--mechanism`. The browser has a mechanism selector,
draggable moving joints, input slider, play/pause, reset and step controls.
Mecha1 shows MCP/PIP/DIP angles and highlights the three anatomical spans.
Choose a finger with `--finger index|middle|ring|little`. Without `--browser`,
the script uses a native interactive plot when a graphical backend is available.

```bash
python tests/visualize_mechanism.py --mechanism mecha1 --check
python tests/visualize_mechanism.py --mechanism mecha1 --render
```

Viewer exports go under `interactive/`. The default Mecha1 view uses the accepted
V1 joint-motion design. `--profile original` selects the unchanged nominal
reference, whose counter-bending behavior does not satisfy the requirements.
The original definition is `mechanism.yaml`; its parameters and source CAD remain
in `nominal_geometry.yaml` and `sources/`. The optimized pivots are stored in the
candidate definitions; the source geometry is preserved.

## Optimize Mecha1

```bash
./run_optimization.sh --design mecha1 --version V2
```

Configuration is grouped under
`src/co-optimization/config/mechanism1/optimization.yaml`. The optimizer fixes
AB and anatomical AD/DG/GH lengths, adjusts auxiliary pivots C/E/F, and compares
the actual joint flexion to the per-finger human reference. It checks monotonic
flexion, joint limits, loop closure, branch margins and nonadjacent bone clearance.

V1 contains four independently synthesized finger motions, each validated at
1,001 poses. Frozen inputs and numerical records remain per finger; all plots,+tables and the default GIF are combined under `candidates/V1/analysis/`.
These are sampled planar kinematic results, with no force or load prediction.
