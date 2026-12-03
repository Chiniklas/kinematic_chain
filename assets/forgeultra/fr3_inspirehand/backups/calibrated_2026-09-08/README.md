# Calibrated hand asset backup (2026-09-08)

This directory preserves the calibrated `fr3_inspirehand` hand asset that was
the repository default at commit `52e9e9e` before migration to the official
Tiangong2Pro right-hand URDF and meshes.

Contents:

- `inspirehand_right.urdf`: calibrated standalone hand source.
- `meshes/`: the calibrated asset's hand meshes.
- `inspirehand_right/`: its converted Isaac Sim hand USD and layers.
- `fr3_inspirehand.usd`: the composed FR3 + calibrated-hand USD.
- `urdf/inspirehand_right/`: a layout-compatible copy used by the composed
  USD's original relative reference.
- `fr3_no_hand.usd` and `configuration/fr3_robot_schema.usd`: the unchanged
  FR3 arm payload copied here so this backup can be opened directly.

Use `fr3_inspirehand.usd` as the standalone replay asset. The additional
layout-compatible copies preserve the relative paths authored in the saved
USD layers; the top-level hand sources remain as convenient provenance copies.

For training or replay, set `FR3_INSPIREHAND_ASSET_PROFILE=calibrated` before
launching Python. This selects both this USD and the matching pre-migration
software mimic graph, action ranges, effort limits, and velocity limits. If the
variable is omitted, the official Tiangong2Pro hand remains the default.
