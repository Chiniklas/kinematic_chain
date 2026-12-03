"""Load and spawn the D415 visual model without importing Isaac Sim."""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Any

import yaml


ASSET_DIR = Path(__file__).resolve().parent
FR3_REALSENSE_D415_STL_PATH = ASSET_DIR / "realsense_d415.stl"
FR3_REALSENSE_D415_USD_PATH = ASSET_DIR / "realsense_d415.usd"
FR3_REALSENSE_D415_LEGACY_POSE_PATH = ASSET_DIR / "legacy_pose.yaml"

FR3_REALSENSE_D415_BODY_PRIM = "/World/envs/env_.*/RealSenseD415Body"

# The converted USD retains the upstream D415 STL coordinate frame. These
# values compose the measured camera_link -> color-optical transform with the
# official camera_link -> mesh visual transform.
FR3_REALSENSE_D415_OPTICAL_TO_MESH_TRANSLATION_M = (
    0.03502907474864533,
    0.00009329842551418752,
    0.009654629307513367,
)
FR3_REALSENSE_D415_OPTICAL_TO_MESH_ROTATION_WXYZ = (
    -0.0006544166828566232,
    -0.0010057898474086222,
    -0.000589641044089345,
    0.9999991062241141,
)


def _finite_tuple(values: Any, *, length: int, name: str) -> tuple[float, ...]:
    result = tuple(float(value) for value in values)
    if len(result) != length:
        raise ValueError(f"{name} must contain {length} values, got {len(result)}")
    if not all(math.isfinite(value) for value in result):
        raise ValueError(f"{name} must contain only finite values")
    return result


def _unit_quaternion(values: Any, *, name: str) -> tuple[float, float, float, float]:
    result = _finite_tuple(values, length=4, name=name)
    norm = math.sqrt(sum(value * value for value in result))
    if not math.isclose(norm, 1.0, rel_tol=0.0, abs_tol=1.0e-6):
        raise ValueError(f"{name} must be normalized, got norm={norm}")
    return result


@dataclass(frozen=True)
class FixedRealsensePose:
    """World poses of the color optical frame and aligned D415 mesh."""

    optical_position_m: tuple[float, float, float]
    optical_rotation_wxyz: tuple[float, float, float, float]
    look_at_target_m: tuple[float, float, float]
    body_position_m: tuple[float, float, float]
    body_rotation_wxyz: tuple[float, float, float, float]


def load_fixed_realsense_pose(
    path: str | Path = FR3_REALSENSE_D415_LEGACY_POSE_PATH,
) -> FixedRealsensePose:
    """Load the historical synthetic D415 pose used by old replay data."""

    source = Path(path).expanduser().resolve()
    with source.open(encoding="utf-8") as stream:
        document = yaml.safe_load(stream)
    if not isinstance(document, dict):
        raise ValueError(f"RealSense D415 pose must be a mapping: {source}")
    optical = document["pose"]["color_optical_frame"]
    body = document["pose"]["body_mesh"]
    return FixedRealsensePose(
        optical_position_m=_finite_tuple(
            optical["position_m"], length=3, name="color_optical_frame.position_m"
        ),
        optical_rotation_wxyz=_unit_quaternion(
            optical["rotation_wxyz"], name="color_optical_frame.rotation_wxyz"
        ),
        look_at_target_m=_finite_tuple(
            optical["look_at_target_m"],
            length=3,
            name="color_optical_frame.look_at_target_m",
        ),
        body_position_m=_finite_tuple(
            body["position_m"], length=3, name="body_mesh.position_m"
        ),
        body_rotation_wxyz=_unit_quaternion(
            body["rotation_wxyz"], name="body_mesh.rotation_wxyz"
        ),
    )


FR3_REALSENSE_D415_LEGACY_POSE = load_fixed_realsense_pose()


def make_realsense_d415_body_cfg(sim_utils: Any) -> Any:
    """Build the shared collision-free D415 housing spawn config."""

    if not FR3_REALSENSE_D415_USD_PATH.is_file():
        raise FileNotFoundError(
            "Converted RealSense D415 USD does not exist: "
            f"{FR3_REALSENSE_D415_USD_PATH}"
        )
    return sim_utils.UsdFileCfg(
        usd_path=str(FR3_REALSENSE_D415_USD_PATH),
        visual_material=sim_utils.PreviewSurfaceCfg(
            diffuse_color=(0.32, 0.34, 0.36),
            metallic=0.65,
            roughness=0.28,
        ),
    )


def spawn_realsense_d415_body(
    prim_path: str = FR3_REALSENSE_D415_BODY_PRIM,
    position_offset_m: tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> None:
    """Spawn the D415 housing at the historical synthetic camera pose."""

    import isaaclab.sim as sim_utils

    position_offset = _finite_tuple(
        position_offset_m, length=3, name="position_offset_m"
    )
    body_position = tuple(
        position + offset
        for position, offset in zip(
            FR3_REALSENSE_D415_LEGACY_POSE.body_position_m,
            position_offset,
            strict=True,
        )
    )
    cfg = make_realsense_d415_body_cfg(sim_utils)
    cfg.func(
        prim_path,
        cfg,
        translation=body_position,
        orientation=FR3_REALSENSE_D415_LEGACY_POSE.body_rotation_wxyz,
    )


__all__ = [
    "FR3_REALSENSE_D415_BODY_PRIM",
    "FR3_REALSENSE_D415_LEGACY_POSE",
    "FR3_REALSENSE_D415_LEGACY_POSE_PATH",
    "FR3_REALSENSE_D415_OPTICAL_TO_MESH_ROTATION_WXYZ",
    "FR3_REALSENSE_D415_OPTICAL_TO_MESH_TRANSLATION_M",
    "FR3_REALSENSE_D415_STL_PATH",
    "FR3_REALSENSE_D415_USD_PATH",
    "FixedRealsensePose",
    "load_fixed_realsense_pose",
    "make_realsense_d415_body_cfg",
    "spawn_realsense_d415_body",
]
