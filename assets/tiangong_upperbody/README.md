# Tiangong upper body — existing MJCF

`upperbody.xml` is copied from the local `tiangong_infra_ws` half-body XML.
Only `compiler.meshdir` changes to use the shared sibling mesh directory.
The supplied model has an articulated head and right arm, six right-hand controls,
and a static left arm. No torso, joints or controllers were reconstructed.

Source path, revision, XML hash and mesh hashes: `../tiangong2pro/source.json`.
The original source repository is unchanged. Upstream notice: `SOURCE_NOTICE.txt`.

Viewer: `python tests/visualize_tiangong_upperbody.py`
