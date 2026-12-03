"""Head-camera adapter for Forge trajectory collection environments."""

from __future__ import annotations

from .calibration import (
    DEFAULT_DISTILLATION_CAMERA_HEIGHT,
    DEFAULT_DISTILLATION_CAMERA_WIDTH,
    DEFAULT_HEAD_CAMERA_PROJECTION,
    HEAD_CAMERA_CALIBRATION,
    apply_head_camera_projection,
    make_pinhole_camera_cfg,
    validate_head_camera_projection,
)
from .visualization import (
    disable_distillation_debug_markers,
    disable_scene_sensor_debug_visualization,
)


HEAD_CAMERA_PRIM = "/World/envs/env_.*/Robot/head_roll_link/HeadColorOpticalCamera"
DEFAULT_HEAD_CAMERA_SNAPSHOT_HZ = 15.0


def make_head_camera_recording_env(
    base_cls,
    env_cfg,
    *,
    render_mode=None,
    width=DEFAULT_DISTILLATION_CAMERA_WIDTH,
    height=DEFAULT_DISTILLATION_CAMERA_HEIGHT,
    camera_projection=DEFAULT_HEAD_CAMERA_PROJECTION,
):
    """Instantiate ``base_cls`` with one calibrated RGB-D head camera attached."""

    import isaaclab.sim as sim_utils
    from isaaclab.sensors import TiledCamera, TiledCameraCfg

    intrinsics = HEAD_CAMERA_CALIBRATION.color.scaled(width, height)
    camera_projection = validate_head_camera_projection(camera_projection)
    camera_cfg = TiledCameraCfg(
        prim_path=HEAD_CAMERA_PRIM,
        offset=TiledCameraCfg.OffsetCfg(
            pos=HEAD_CAMERA_CALIBRATION.fixed_mount.translation_m,
            rot=HEAD_CAMERA_CALIBRATION.fixed_mount.rotation_wxyz,
            convention="ros",
        ),
        data_types=["rgb", "depth"],
        spawn=make_pinhole_camera_cfg(sim_utils, intrinsics),
        width=width,
        height=height,
        update_period=1.0 / DEFAULT_HEAD_CAMERA_SNAPSHOT_HZ,
        update_latest_camera_pose=True,
    )
    env_cfg.head_camera_calibration_path = str(HEAD_CAMERA_CALIBRATION.source_path)
    env_cfg.head_camera_frame_id = intrinsics.frame_id
    env_cfg.head_camera_matrix = intrinsics.camera_matrix
    env_cfg.head_camera_distortion_model = intrinsics.distortion_model
    env_cfg.head_camera_distortion_coefficients = intrinsics.distortion_coefficients
    env_cfg.head_camera_render_projection = camera_projection
    env_cfg.head_camera_distortion_applied = camera_projection != "pinhole"
    env_cfg.head_camera_frame_visualization = False
    disable_distillation_debug_markers(env_cfg)

    class HeadCameraRecordingEnv(base_cls):
        def _setup_scene(self):
            super()._setup_scene()
            disable_scene_sensor_debug_visualization(self.scene)
            self.head_camera = TiledCamera(camera_cfg)
            apply_head_camera_projection(
                HEAD_CAMERA_PRIM,
                intrinsics,
                camera_projection,
            )
            self.scene.sensors["head_camera"] = self.head_camera
            self._head_camera_frame_marker = None

    return HeadCameraRecordingEnv(cfg=env_cfg, render_mode=render_mode)


__all__ = [
    "DEFAULT_HEAD_CAMERA_SNAPSHOT_HZ",
    "HEAD_CAMERA_PRIM",
    "make_head_camera_recording_env",
]
