# Supporting tools

The optimization entry point is `./run_optimization.sh`. It selects the
Mechanism 2 or Mechanism 3 adapter and runs the shared constrained optimizer.
Configuration and commands are documented in the root README.

## Analyze a design version

```bash
./run_analysis.sh designs/mechanism_2/candidates/V8
```

Writes one combined `analysis/` directory, including `motion.gif` by default.
For a single historical definition, pass its `mechanism.yaml` instead.

## Rebuild historical candidate reports

```bash
python tools/normalize_candidate_versions.py --version V5
```

This materializes recorded designs using `candidate_versions.yaml`, the shared
distance-constraint solver and the candidate writer. It does not rerun historical
optimizers or modify `_archive/`. Missing historical inputs remain explicitly
unavailable. The historical design rationale is in `docs/design_history/`.

## Compare motion GIFs

```bash
python tools/stack_gifs.py --out runs/compare.gif \
  --gif designs/mechanism_2/candidates/V8/analysis/motion.gif --label V8 \
  --gif designs/mechanism_2/candidates/V9/analysis/motion.gif --label V9
```

Frames are paired by index and centred without rescaling. Use matching frame
counts and panel layouts when making comparisons.
