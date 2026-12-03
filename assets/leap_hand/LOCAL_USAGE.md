# Local LEAP Hand viewer and validation

Unmodified upstream MJCF/meshes from [DeepMind Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/71f066ad0be9cd271f7ed58c030243ef157af9f4/leap_hand).
`source.json` pins the revision and hashes; upstream MIT license remains in `LICENSE`.
The model has 16 actual position actuators and 16 joints, with the original physics.

```bash
python tests/visualize_leap_hand.py
python tests/visualize_leap_hand.py --check
python tests/visualize_leap_hand.py --render
# Optional left-hand version:
python tests/visualize_leap_hand.py --side left --check
```

The native right sidebar Control panel exposes all position targets; Joint provides
direct joint edits, which are copied to their actuator targets so they persist.
Space toggles a reference curl, R resets. Controls are simulated locally; no hardware is accessed.
The check steps each actuator at +/-0.15 rad around neutral for one simulated second
under the original gravity, verifies finite states, response direction and <0.045 rad
tracking error, and records the results under `analysis/`. This is a small-signal
control smoke test, not full-range contact or grasp validation.
