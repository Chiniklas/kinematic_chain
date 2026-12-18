# Retained candidates

[V9](V9/README.md) fits a nominal human fingertip trajectory to the registered InspireHand model. V8 is the fixed-10-mm, minimum-normal-deviation baseline for the four long fingers. V7 remains the preceding geometry reference. New versions combine all finger analysis under one version-level `analysis/`,
including `motion.gif` by default. Every version contains
one candidate directory per finger; no wrapper YAML or preview-only candidate is
used as the supported definition.

```text
V7/
  manifest.yaml
  index/
    input/
    mechanism.yaml
    output/
      parameters.yaml
      link_lengths.csv
      result.yaml
    analysis/
      abstraction/
      workspace/
      torque/
  middle/
  ring/
  little/
```

`input/configuration.yaml` records original inputs and their availability.
`mechanism.yaml` is the resulting definition; `output/` exports dimensions and
recorded solver/validation results. `analysis/` contains locally generated plots
and numerical reports. A missing historical input or torque result is explicitly
marked unavailable, not reconstructed from a final design and presented as input.
Native thumb definitions preserve their original parameter model and archived
validation instead of being forced into the long-finger evaluator.

| Version | Date | Fingers | Change | Status |
|---|---|---|---|---|
| V1 | 2026-08-25 | index | Initial feasible candidate | historical |
| V2 | 2026-09-06 | index | Tilted short mount | historical |
| V3 | 2026-09-08 | middle | Extended mount | historical |
| V4 | 2026-11-09 | thumb | Direct attachment | historical |
| V5 | 2026-11-16 | ring, little | Length and starting-phase search | historical |
| V6 | 2026-11-16 | thumb | Straight output, relocated pivots | historical |
| V7 | 2026-11-17 | index, middle, ring, little | Individual finger-root offsets | previous |
| V8 | 2026-12-09 | index, middle, ring, little | Fixed 10 mm dorsal rod, straight/normal start, minimax alignment | baseline |
| V9 | 2026-12-18 | index, middle, ring, little | Anatomical inverse posture and fixed-mount six-bar synthesis for scaled robot tip curves | current |

V8 fixes H–R4 at 10 mm and preserves both revolute joints. Its input snapshots, selected dimensions, rejected trials and acceptance are under `V8/<finger>/`; the combined dense analysis, force-gain reports and default GIF are under `V8/analysis/`. See `V8/README.md` for results and the main optimizer command.

V7 retains its historical H–R4 output rod. Its selected link lengths, rod lengths and phases
match the active per-finger optimizer profiles. Archived numerical records remain
unaltered in `_archive/`; the retained records reference their exact sources.

Rebuild archived versions V1–V7 from the repository root:

```bash
python tools/normalize_candidate_versions.py
```

Use `--version V7` to rebuild only one version. Both retained and newly optimized
candidates use `src/candidate_io.py` and `src/analysis/run.py`.

Reproduce V8 with `./run_optimization.sh --design mechanism2 --version V8 --resume --iterations 200`. The archived-version normalizer does not overwrite these newly optimized records.
