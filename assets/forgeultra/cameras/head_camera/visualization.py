"""Keep USD debug geometry out of distillation camera observations."""

from __future__ import annotations

from typing import Any


# These flags cover the reward/task markers authored by the production pickup
# and threading environments. They must be disabled before the base scene is
# constructed, because VisualizationMarkers are ordinary renderable USD geometry.
DISTILLATION_DEBUG_MARKER_FLAGS = (
    "pickup_grasp_marker_enabled",
    "pickup_keypoint_marker_enabled",
    "grasp_marker_enabled",
    "bolt_frame_marker_enabled",
    "target_nut_pose_marker_enabled",
    "head_camera_frame_visualization",
)


def disable_distillation_debug_markers(env_cfg: Any) -> None:
    """Disable every task marker supported by the distillation task families."""

    marker_flags = set(DISTILLATION_DEBUG_MARKER_FLAGS)
    marker_flags.update(
        name for name in dir(env_cfg) if name.endswith("_marker_enabled")
    )
    for name in marker_flags:
        if hasattr(env_cfg, name):
            setattr(env_cfg, name, False)


def disable_scene_sensor_debug_visualization(scene: Any) -> None:
    """Hide sensor visualizers without disabling or modifying the sensors."""

    for sensor in scene.sensors.values():
        # SensorBase reads this configuration again during deferred PhysX
        # initialization, so changing only the current visibility is not enough.
        sensor_cfg = getattr(sensor, "cfg", None)
        if sensor_cfg is not None and hasattr(sensor_cfg, "debug_vis"):
            sensor_cfg.debug_vis = False
        set_debug_vis = getattr(sensor, "set_debug_vis", None)
        if set_debug_vis is not None:
            set_debug_vis(False)
