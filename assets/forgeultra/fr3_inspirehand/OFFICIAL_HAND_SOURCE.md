# Official Tiangong2Pro hand source

The default hand geometry and mechanical description were extracted on
2026-09-08 from the locally pulled official package:

`<projects>/forgeUltra/reference/tiangong2pro_urdf/urdf/tiangong2.0_pro_with_hands.urdf`

Source URDF SHA-256:
`a688bb504e67d4f61c359a84aa3fd1b7ba4676a7f641a5f525ef3021b40c84ca`.

The package README identifies this as the standard Tiangong 2.0 Pro URDF and
records hand-mount and parameter updates through 2026-01-27. No standalone
license or notice file was present in the pulled package.

`build_fr3_inspirehand.py` extracts the subtree rooted at `R_base_link`, vendors
the 13 referenced official right-hand STL files byte-for-byte, and renames only
links and joints to retain forgeUltra's existing policy/checkpoint interface.
Five fixed, non-colliding tip frames are added because the task code uses them
to define its grasp frame; they are not part of the official URDF.
