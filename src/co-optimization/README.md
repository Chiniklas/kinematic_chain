# Shared mechanism optimization

Use `./run_optimization.sh` from the repository root. It runs `optimizer.py` with
the selected design adapter from `design_adapters.py`:

```bash
./run_optimization.sh --design mechanism1 --version V4
./run_optimization.sh --design mechanism2 --version V9 --resume
./run_optimization.sh --design mechanism3 --finger index --version V1
```

Activate the `kinematic-chain` environment first. Settings live in
`config/mechanism1/optimization.yaml`, `config/mechanism2/optimization.yaml` and
`config/mechanism3/optimization.yaml`. Mecha1 holds AB fixed, rotates ADE about A,
and synthesizes a fixed 10 mm dorsal HI coupling over the complete hand path.
Its mechanical articulation is free; finite-size hand interference is constrained.
Mecha2/3 retain their own grounded/driven bodies and rod interfaces.
The solver uses SciPy least squares followed by constrained SLSQP. Each finger
has its own geometry and motor schedule; no variables are shared across fingers.

`src/candidate_io.py` writes frozen inputs and numerical outputs. The shared
`src/analysis/run.py` generates one version-level analysis with a default motion
GIF. See `objective_math.md` for the current model and constraints, and the root
README for the output contract. Historical design records are retained separately;
they do not provide an alternative optimization entry point.
