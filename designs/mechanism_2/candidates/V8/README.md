# V8 — fixed 10 mm four-finger optimization

Four independent Mechanism 2 designs. Initial finger flexion and spread are zero; H–R4 starts normal to the upper distal surface. H and R4 are revolute joints. AD, installed phase, mount tilt and mount clearance are retained per finger.

The shared optimizer is `src/co-optimization/optimizer.py`; its design interfaces are `src/co-optimization/design_adapters.py`. Configurations are grouped under `config/mechanism2/` and `config/mechanism3/`.

## Validation

| Finger | Curl cap | Motor travel (deg) | Max normal error (deg) | Min clearance (mm) | Rod closure error (mm) |
|---|---:|---:|---:|---:|---:|
| Index | 0.845 | 0–37.782 | 0.9787 | 0.3500 | 6.75e-09 |
| Middle | 1 | 0–56.845 | 2.7004 | 0.3500 | 3.48e-09 |
| Ring | 1 | 0–43.713 | 2.1912 | 0.3500 | 2.77e-08 |
| Little | 0.705 | 0–43.181 | 0.0943 | 2.5000 | 1.21e-08 |

Each selected candidate passed 1,001 samples, fixed-rod closure, intended attachment side, length bounds and monotonic motion. Maximum normal error is evaluated on the dense replay, beyond the 41 optimization poses.

Three deterministic starts were compared; the best geometrically feasible result was retained. This is a local constrained search, not a proof of global optimality. Solver stopping status and rejected trials remain in each result record.

Normalized task progress is 0–1. Actual anatomical curl is task progress multiplied by the per-finger curl cap.

## Reproduce

Activate `kinematic-chain`, then run:

```bash
./run_optimization.sh --design mechanism2 --version V8 --resume --iterations 200
```

The used configuration is frozen under each finger’s `input/optimization.yaml`. `input/configuration.yaml` records reference files and source hashes; input anatomy and actual initial geometry are frozen separately.

## Overall analysis files

- `analysis/motion.gif`: default animated four-finger motion with shaded triangular FGH output bodies.
- `analysis/overview.png`: direction error and signed clearance for all fingers.
- `analysis/assemblies.png`: initial and final assemblies together.
- `analysis/workspace.csv`: all fingers, A–H and anatomical joint coordinates, closure, clearance and force-gain data.
- `analysis/force_transmission.csv` / `.png`: combined ideal normalized cuff force gain (N/N·m).
- `analysis/link_lengths.csv`: all finger core dimensions and the fixed 10 mm rods.
- `analysis/summary.csv` / `.yaml`: overall results.
- `<finger>/input/`, `mechanism.yaml`, `output/`: frozen inputs and numerical candidate records; analysis is stored once at version level.

Regenerate these views without optimization:

```bash
./run_analysis.sh designs/mechanism_2/candidates/V8
```

The force calculation assumes a massless pin-ended rod and quasi-static motion. Friction, backlash, skin/cuff compliance, hardware tolerance and actual actuator load limits are not calibrated. Collision checks cover each planar hand–mechanism assembly, with explicit mounting/contact exemptions; cross-finger 3D packaging and continuous-between-samples clearance are not certified.

Mechanism 3 uses its own palmar interface and required alignment tolerance from its definition. Its unresolved hardware joints prevent a force prediction. The adapter/CLI check intentionally rejects an infeasible short run rather than reusing Mechanism 2’s assumptions.
