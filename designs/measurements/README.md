# Anatomical measurement sources

These four drawings and YAML records preserve the original manual finger-length
and flexion-angle estimates, pixel landmarks and measurement uncertainty. They
are shared anatomical reference data, rather than optimizer configuration.

The current optimization reads the consolidated anatomy in `designs/measurements/hand.yaml`.
The human-measurement builder checks that the original estimates agree with that
definition and [`FINGER_DIMENSIONS.txt`](FINGER_DIMENSIONS.txt). Design-specific optimization settings live
under `src/co-optimization/config/mechanism1/`, `mechanism2/` and `mechanism3/`.

`hand.yaml` is the canonical shared hand definition; `FINGER_DIMENSIONS.txt`
is its human-readable length and mounting-offset index. The former
`designs/hand.yaml` path is a symlink for historical frozen configurations.
