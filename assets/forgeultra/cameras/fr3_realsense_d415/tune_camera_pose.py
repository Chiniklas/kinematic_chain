"""Open the FR3 workcell with a selectable D415 and its live RGB view.

The viewport looks in the same direction as the RealSense. Select
``RealSenseD415Rig`` in the Stage and edit its transform in the Property panel.
The live view has no controls; all pose tuning remains in the Property panel.
"""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Any

import numpy as np


ASSET_DIR = Path(__file__).resolve().parent
REPOSITORY_ROOT = ASSET_DIR.parents[2]
DEFAULT_TASK_CONFIG = (
    REPOSITORY_ROOT
    / "forge_ultra/tasks/forge_franka_pickplace/config/tasks/vanilla_pickup.yaml"
)
RIG_PRIM_PATH = "/World/envs/env_0/RealSenseD415Rig"
BODY_PRIM_PATH = f"{RIG_PRIM_PATH}/Body"
CAMERA_PRIM_PATH = f"{RIG_PRIM_PATH}/ColorOpticalCamera"
CAMERA_WIDTH = 640
CAMERA_HEIGHT = 360


def _rgb_frame(frame: Any) -> np.ndarray:
    if hasattr(frame, "detach"):
        frame = frame.detach().cpu().numpy()
    rgb = np.asarray(frame)
    while rgb.ndim > 3:
        rgb = rgb[0]
    rgb = rgb[..., :3]
    if rgb.dtype != np.uint8:
        rgb = rgb.astype(np.float32, copy=False)
        if rgb.size and float(np.nanmax(rgb)) <= 1.0:
            rgb *= 255.0
        rgb = np.clip(np.nan_to_num(rgb), 0.0, 255.0).astype(np.uint8)
    return np.ascontiguousarray(rgb)


class CameraView:
    """Display-only window for the image rendered by the RealSense."""

    def __init__(self, rgb: np.ndarray):
        import omni.ui as ui

        self._provider = ui.ByteImageProvider()
        self._window = ui.Window(
            "RealSense D415 View", width=720, height=440, visible=True
        )
        with self._window.frame:
            ui.ImageWithProvider(
                self._provider,
                fill_policy=ui.IwpFillPolicy.IWP_PRESERVE_ASPECT_FIT,
                pixel_aligned=True,
            )
        self.update(rgb)

    def update(self, rgb: np.ndarray) -> None:
        rgba = np.concatenate(
            (rgb, np.full((*rgb.shape[:2], 1), 255, dtype=np.uint8)), axis=-1
        )
        height, width = rgba.shape[:2]
        self._provider.set_bytes_data(bytearray(rgba.tobytes()), [width, height])

    def close(self) -> None:
        self._window.destroy()


def _apply_task_variation(env_cfg: Any, task_config_path: Path) -> None:
    for config_attr, method_name in (
        ("pickup_config_file", "apply_pickup_variation_config"),
        ("threading_config_file", "apply_threading_variation_config"),
    ):
        if hasattr(env_cfg, config_attr):
            setattr(env_cfg, config_attr, str(task_config_path))
            getattr(env_cfg, method_name)()
            return
    raise RuntimeError(f"Unsupported FR3 task config: {type(env_cfg).__name__}")


def _parallel_view_pose(
    camera_position: tuple[float, float, float],
    look_at_target: tuple[float, float, float],
) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """Place the viewport behind and slightly beside the camera, facing parallel."""

    position = np.asarray(camera_position, dtype=np.float64)
    forward = np.asarray(look_at_target, dtype=np.float64) - position
    forward /= np.linalg.norm(forward)
    right = np.cross(forward, np.asarray((0.0, 0.0, 1.0)))
    right /= np.linalg.norm(right)
    viewer_position = position - 0.45 * forward + 0.12 * right
    viewer_target = viewer_position + forward
    return tuple(viewer_position), tuple(viewer_target)


def build_parser() -> argparse.ArgumentParser:
    from isaaclab.app import AppLauncher

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task-config-path", type=Path, default=DEFAULT_TASK_CONFIG)
    AppLauncher.add_app_launcher_args(parser)
    return parser


def main() -> None:
    from isaaclab.app import AppLauncher

    args = build_parser().parse_args()
    args.enable_cameras = True
    simulation_app = AppLauncher(args).app
    env = None
    camera_view = None
    try:
        import gymnasium as gym
        import omni.usd

        import isaaclab.sim as sim_utils
        import isaaclab_tasks  # noqa: F401
        from gymnasium.envs.registration import load_env_creator
        from isaaclab.sensors import TiledCamera, TiledCameraCfg
        from isaaclab_tasks.utils import parse_env_cfg

        from assets.cameras.head_camera import make_pinhole_camera_cfg
        from assets.cameras.fr3_realsense_d415 import (
            FR3_REALSENSE_D415_CALIBRATION,
            FR3_REALSENSE_D415_LEGACY_POSE,
            FR3_REALSENSE_D415_OPTICAL_TO_MESH_ROTATION_WXYZ,
            FR3_REALSENSE_D415_OPTICAL_TO_MESH_TRANSLATION_M,
            make_realsense_d415_body_cfg,
        )
        from forge_ultra.tasks import (
            register_task_family,
            resolve_training_task_from_config,
        )

        task_config_path = args.task_config_path.expanduser().resolve()
        stage, task_name, resolved_path = resolve_training_task_from_config(
            task_config_path
        )
        if not stage or not stage.startswith("franka_"):
            raise ValueError("RealSense scene viewer requires an FR3 task")
        register_task_family(task_name, stage)

        env_cfg = parse_env_cfg(task_name, device=args.device, num_envs=1)
        _apply_task_variation(env_cfg, resolved_path)
        env_cfg.scene.num_envs = 1
        env_cfg.table_walnut_visual = True
        env_cfg.sim.render_interval = 1
        env_cfg.sim.use_fabric = False

        intrinsics = FR3_REALSENSE_D415_CALIBRATION.color.scaled(
            CAMERA_WIDTH, CAMERA_HEIGHT
        )
        camera_cfg = TiledCameraCfg(
            prim_path=CAMERA_PRIM_PATH,
            offset=TiledCameraCfg.OffsetCfg(
                pos=(0.0, 0.0, 0.0),
                rot=(1.0, 0.0, 0.0, 0.0),
                convention="ros",
            ),
            data_types=["rgb"],
            spawn=make_pinhole_camera_cfg(sim_utils, intrinsics),
            width=CAMERA_WIDTH,
            height=CAMERA_HEIGHT,
        )

        spec = gym.spec(task_name)
        base_cls = (
            spec.entry_point
            if isinstance(spec.entry_point, type)
            else load_env_creator(spec.entry_point)
        )

        class RealSenseSceneEnv(base_cls):
            def _setup_scene(self):
                super()._setup_scene()
                sim_utils.create_prim(
                    RIG_PRIM_PATH,
                    prim_type="Xform",
                    translation=FR3_REALSENSE_D415_LEGACY_POSE.optical_position_m,
                    orientation=FR3_REALSENSE_D415_LEGACY_POSE.optical_rotation_wxyz,
                )
                body_cfg = make_realsense_d415_body_cfg(sim_utils)
                body_cfg.func(
                    BODY_PRIM_PATH,
                    body_cfg,
                    translation=FR3_REALSENSE_D415_OPTICAL_TO_MESH_TRANSLATION_M,
                    orientation=FR3_REALSENSE_D415_OPTICAL_TO_MESH_ROTATION_WXYZ,
                )
                self.realsense_camera = TiledCamera(camera_cfg)
                self.scene.sensors["realsense_camera"] = self.realsense_camera

        env = RealSenseSceneEnv(cfg=env_cfg, render_mode=None)
        env.reset()

        viewer_eye, viewer_target = _parallel_view_pose(
            FR3_REALSENSE_D415_LEGACY_POSE.optical_position_m,
            FR3_REALSENSE_D415_LEGACY_POSE.look_at_target_m,
        )
        env.sim.set_camera_view(eye=viewer_eye, target=viewer_target)
        omni.usd.get_context().get_selection().set_selected_prim_paths(
            [RIG_PRIM_PATH], True
        )
        env.sim.render()
        env.realsense_camera.update(env.physics_dt, force_recompute=True)
        camera_view = CameraView(
            _rgb_frame(env.realsense_camera.data.output["rgb"])
        )
        print(
            f"Edit {RIG_PRIM_PATH} under Property > Transform. "
            "The RealSense D415 View window updates live.",
            flush=True,
        )

        while simulation_app.is_running():
            env.sim.render()
            env.realsense_camera.update(env.physics_dt, force_recompute=True)
            camera_view.update(_rgb_frame(env.realsense_camera.data.output["rgb"]))
    finally:
        if camera_view is not None:
            camera_view.close()
        if env is not None:
            env.close()
        simulation_app.close()


if __name__ == "__main__":
    main()
