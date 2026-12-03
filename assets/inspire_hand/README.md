# Inspire right hand — extracted MJCF

`right_hand.xml` is the hand subtree of the existing Tiangong half-body MJCF,
not a USD or URDF conversion. It retains the supplied twelve physical hinge
coordinates and six mimic constraints, giving six independent controls:
index, middle, ring, little, thumb rotation and thumb flexion.

Internal transforms, inertias, ranges, couplings and actuator settings are copied
unchanged. Only a fixed placement rotation makes the extracted hand upright.
Meshes are shared with the upper-body model in `../tiangong2pro/meshes/`.
Source metadata and hashes: `../tiangong2pro/source.json`.

```bash
python tests/visualize_inspire_hand.py
python tests/visualize_inspire_hand.py --check
python tests/visualize_inspire_hand.py --render
```

The default viewer loads the extracted XML directly. It does not rebuild assets.
The right sidebar Control section has six independent targets. The native Joint
section lists physical hinge coordinates; distal coordinates are coupled, not
independent controls. Source mesh collision masks and zero-gravity visualization
settings are preserved. No hardware is accessed.
