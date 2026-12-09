# Repository maintenance rules

- Treat `designs/measurements/FINGER_DIMENSIONS.txt` as the human-readable index of the 1–5 finger anatomical phalanx lengths and the recorded 2–5 finger root coordinates.
- Whenever a change modifies the thumb proximal/distal length, any index/middle/ring/little phalanx length, or any recorded finger root X/Y coordinate, update `designs/measurements/FINGER_DIMENSIONS.txt` in the same change.
- Whenever a change modifies a 2–5 finger long/short AD assignment or motor-mount offset, update the AD offset column and recompute `X total = finger-root X offset + AD mount offset` in `designs/measurements/FINGER_DIMENSIONS.txt`.
- Keep unknown assembly-derived Y coordinates marked as pending; do not infer them as zero.
- Do not confuse anatomical phalanx lengths with exoskeleton linkage lengths such as AB, BC, CD, or GH.
- Keep the supported candidate records under the selected design’s `designs/mechanism_<n>/candidates/V*/` in the format documented by `designs/mechanism_2/candidates/README.md`.
- Treat `designs/mechanism_2/candidates/_archive/` as provenance and reproduction material. Do not delete archived JSON, logs, CAD, or scripts when updating the standardized versions.
- After changing an archived candidate used by a version, run `python3 tools/normalize_candidate_versions.py` and commit the regenerated YAML/PNG/GIF files in the same change.

- New optimized versions keep per-finger `input/`, `mechanism.yaml`, and `output/`, with one version-level `analysis/` combining all fingers. Generate `analysis/motion.gif` by default. Historical candidate layouts remain available for provenance. Use the shared writer and analysis CLI; do not reintroduce preview-only wrappers or `artifacts/`.
