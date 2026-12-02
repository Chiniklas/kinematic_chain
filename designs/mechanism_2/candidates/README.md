# Retained candidates

V7 is the current starting point for the four long fingers. Every version contains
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
| V7 | 2026-11-17 | index, middle, ring, little | Individual finger-root offsets | current |

V7 retains the H–R4 output rod. Its selected link lengths, rod lengths and phases
match the active per-finger optimizer profiles. Archived numerical records remain
unaltered in `_archive/`; the retained records reference their exact sources.

Rebuild all versions from the repository root:

```bash
python tools/normalize_candidate_versions.py
```

Use `--version V7` to rebuild only one version. Both retained and newly optimized
candidates use `src/candidate_io.py` and `src/analysis/run.py`.
