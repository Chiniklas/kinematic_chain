"""TG2 fixed head-camera calibration."""

from .calibration import (
    DEFAULT_DISTILLATION_CAMERA_HEIGHT,
    DEFAULT_DISTILLATION_CAMERA_WIDTH,
    DEFAULT_HEAD_CAMERA_PROJECTION,
    DEFAULT_HEAD_CAMERA_CALIBRATION_PATH,
    HEAD_CAMERA_PROJECTION_MODES,
    HEAD_CAMERA_CALIBRATION,
    OPENCV_DISTORTED_PROJECTION,
    PINHOLE_PROJECTION,
    CameraIntrinsics,
    HeadCameraCalibration,
    RigidTransform,
    add_head_camera_projection_argument,
    apply_head_camera_projection,
    configure_head_camera_projection_startup,
    make_pinhole_camera_cfg,
    validate_head_camera_projection,
)
from .visualization import (
    DISTILLATION_DEBUG_MARKER_FLAGS,
    disable_distillation_debug_markers,
    disable_scene_sensor_debug_visualization,
)
from .recording import (
    DEFAULT_HEAD_CAMERA_SNAPSHOT_HZ,
    HEAD_CAMERA_PRIM,
    make_head_camera_recording_env,
)

__all__ = [
    "DEFAULT_DISTILLATION_CAMERA_HEIGHT",
    "DEFAULT_DISTILLATION_CAMERA_WIDTH",
    "DEFAULT_HEAD_CAMERA_PROJECTION",
    "DEFAULT_HEAD_CAMERA_CALIBRATION_PATH",
    "DEFAULT_HEAD_CAMERA_SNAPSHOT_HZ",
    "DISTILLATION_DEBUG_MARKER_FLAGS",
    "HEAD_CAMERA_CALIBRATION",
    "HEAD_CAMERA_PROJECTION_MODES",
    "HEAD_CAMERA_PRIM",
    "CameraIntrinsics",
    "HeadCameraCalibration",
    "RigidTransform",
    "OPENCV_DISTORTED_PROJECTION",
    "PINHOLE_PROJECTION",
    "add_head_camera_projection_argument",
    "apply_head_camera_projection",
    "configure_head_camera_projection_startup",
    "disable_distillation_debug_markers",
    "disable_scene_sensor_debug_visualization",
    "make_pinhole_camera_cfg",
    "validate_head_camera_projection",
    "make_head_camera_recording_env",
]
