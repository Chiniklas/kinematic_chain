# Intel RealSense D415 mesh

`realsense_d415.stl` is copied from
`reference/inspirehand-franka-ros2-ws-/assets/camera/mesh/d415.stl`. That mesh is
derived from `realsense2_description/meshes/d415.stl` at RealSense ROS commit
`60c850958d651130fc2cc3d10efb37ff5be93da5` and distributed under Apache-2.0.

- SHA-256: `b9ef1d1e3503755959fc3041992e1ff96680f2372388e70095dff180cb9cdbd9`
- Reduced mesh: 99,997 triangles, down from 425,160
- Converted asset: `realsense_d415.usd` plus
  `Props/instanceable_meshes.usd`
- Conversion: Isaac Lab 2.3.2 `convert_mesh.py`, instanceable, collision disabled

The optical-to-mesh alignment combines the measured D415
`camera_link -> camera_color_optical_frame` transform with the official D415
visual origin: `xyz="0.00987 -0.020 0"`, `rpy="pi/2 0 pi/2"`.
