# Force-feedback glove mechanism design

This project studies finger linkages for force feedback and kinematic compatibility
with dexterous robot hands. Current analysis establishes geometric compatibility;
it does not establish a calibrated fingertip force or impedance model.

## Definitions and retained designs

- `designs/hand.yaml`: shared anatomical dimensions for Mechanism 3.
- `designs/mechanism_2/nominal/mechanism.yaml`: legacy long-mount baseline.
- `designs/mechanism_2/per_finger/<finger>/mechanism.yaml`: V7 starting geometries.
- `designs/mechanism_2/candidates/V7/<finger>/`: current retained candidates.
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

## Continue optimization from V7

```bash
./run_optimization.sh --design index --finger index
for finger in index middle ring little; do
  ./run_optimization.sh --design "$finger" --finger "$finger"
done
```

Runs write independent `fingers/<finger>/candidate_0001/` records using the contract
above. TensorBoard event streams remain in their parent finger directories.
The default `long_ad` profile is the older baseline. Optimization profiles still
model Mechanism 2, not the new Mechanism 3 interface.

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
