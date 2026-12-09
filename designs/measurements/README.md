# Anatomical measurement sources

These four drawings and YAML records preserve the original manual finger-length
and flexion-angle estimates, pixel landmarks and measurement uncertainty. They
are shared anatomical reference data, rather than optimizer configuration.

The current optimization reads the consolidated anatomy in `designs/hand.yaml`.
The human-measurement builder checks that the original estimates agree with that
definition and `FINGER_DIMENSIONS.txt`. Design-specific optimization settings live
under `src/co-optimization/config/mechanism2/` and `mechanism3/`.
