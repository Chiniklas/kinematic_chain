# FR3 RealSense D415

This is the single canonical RealSense D415 asset for the FR3 workcell. It
keeps the measured calibration and visible camera model together.

- `camera_info.yaml` contains the measured D415 RGB-D intrinsics and the
  `fr3_link0 -> camera_color_optical_frame` transform.
- `realsense_d415.stl` is the reduced upstream D415 housing mesh.
- `realsense_d415.usd` and `Props/instanceable_meshes.usd` are the
  collision-free, instanceable Isaac Sim visual.
- `legacy_pose.yaml` retains the old table-relative simulation viewpoint only
  for replay files that did not record camera-pose columns. New simulation and
  deployment use `camera_info.yaml`.
- `tune_camera_pose.py` opens that historical viewpoint for visual inspection.

See `ATTRIBUTION.md` and `LICENSE.Apache-2.0.txt` for mesh provenance.

## Property-panel viewer

From the repository root:

```bash
source /home/chi-zhang/anaconda3/etc/profile.d/conda.sh
conda activate env_isaaclab_510
PYTHONPATH=. python assets/cameras/fr3_realsense_d415/tune_camera_pose.py \
  --device cuda:0
```

The script preselects `/World/envs/env_0/RealSenseD415Rig` in the Stage panel.
The display-only **RealSense D415 View** window follows the pinhole camera while
the rig transform is edited.
