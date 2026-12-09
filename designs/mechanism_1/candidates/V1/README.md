# V1 — Mecha1 human-like downward curl

AB remains fixed. ADE / DCG / GFH form the proximal / middle / distal finger.
The fixed anatomical spans are AD / DG / GH; C, E and F are optimized auxiliary
pivots. This version uses direct human joint-flexion tracking, as specified in
`../../requirements.md`. It has no HR4 connector or force objective.

| Finger | Maximum tracking error | End MCP / PIP / DIP |
|---|---:|---|
| Index | 0.950° | 38.87° / 56.616° / 22.816° |
| Middle | 1.883° | 37.00° / 79.001° / 26.971° |
| Ring | 0.744° | 39.00° / 52.001° / 50.001° |
| Little | 0.436° | 45.825° / 31.021° / 23.971° |

All four passed the configured 5° tracking tolerance, monotonic downward flexion,
fixed-base and dimension checks over 1,001 poses. This is a local multi-start
synthesis, not a proof of global optimality. Default numerical cap-overshoot
acceptance tolerance is 0.02°; the observed maximum was approximately 0.001°.

- `analysis/joint_flexion.png`: actual versus target MCP/PIP/DIP angles.
- `analysis/assemblies.png`: full-curl poses with the three finger bodies labeled.
- `analysis/motion.gif`: straight-to-downward motion for all four fingers.
- `analysis/workspace.csv`: all angles and A–H coordinates together.
- `<finger>/input/` and `output/`: frozen inputs, parameters and trial records.

The original nominal source is preserved separately at `../../mechanism.yaml`.
Its counter-bending motion is a reference, not this accepted motion.

```bash
python tests/visualize_mechanism.py --mechanism mecha1 --browser
./run_analysis.sh designs/mechanism_1/candidates/V1
```
