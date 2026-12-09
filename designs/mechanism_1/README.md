# Mecha1 — side-mounted direct H pin

AB is fixed; ADE is driven about A. Shaded ADE / DCG / GFH are the three
finger bodies, joined by passive BC / EF rods. H is now pinned directly to the
distal phalanx, exactly 10 mm back from the fingertip, with a revolute joint. There is no HI connector.
See [requirements.md](requirements.md) for the numerical bounds.

The human hand is passive. Its MCP/PIP/DIP flexion stays between zero and the
measured maxima times the curl caps, without hyperextension or reopening.
The solver finds a compatible path from straight to those limits; it does not
prescribe a fixed DIP/PIP ratio. One passive hand freedom remains, so this is
kinematic compatibility rather than a prediction of the unique pose under load.

A=[0,10] and B=[0,30] mm remain common to all four fingers. AD/DG/GH stay
within ±5 mm of the full human phalanx lengths. Bounded C/E/F offsets and
a compactness objective prevent the previous very tall upper-surface assembly.
E is constrained above AD, and finite rods and filled plates must clear the palm.
Side mounting permits projected overlap with the fingers. Lateral layer spacing
and bearing dimensions still need an assembly design. Rear motor/input power
are excluded from this trial.

## Run and inspect

```bash
./run_optimization.sh --design mecha1 --version V7
python tests/visualize_mechanism.py --mechanism mecha1 --browser
python src/analysis/run.py designs/mechanism_1/candidates/V6
```

Configuration: `src/co-optimization/config/mechanism1/optimization.yaml`.
The common viewer selects the newest accepted version per finger. Drag H or
a moving joint, use the ADE slider, or play the motion. Separate readouts show
the passive hand angles and mechanical articulation. The pin must close on
every displayed pose rather than stretching an interpolated attachment.

Each version has one combined `analysis/` with a default motion GIF, hand-angle
and assembly plots, pin/limit checks and sampled coordinates. Per-finger inputs
freeze geometry bounds, anatomy, starts and source hashes; outputs retain
accepted and rejected numerical trials. No global optimum is claimed.

## History

The original definition and sources are preserved (`--profile original`).
V1–V3 retain joint-tracking trials. V4 retains the upper-surface HI experiment,
checkpointed as `b6a0868` because its packaging seemed unreliable. V5 retains the distal-midpoint side-mount trial. V6 tests the original AB position with E above AD and H 10 mm from the tip.
Palm clearance uses the actual hand model frame and measured root offsets;
the previous overextended centred capsule is not used. The historical rear-drive setup is
retained but suppressed for both attachment trials.
