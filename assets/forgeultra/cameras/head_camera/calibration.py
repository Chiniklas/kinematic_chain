"""Load and apply measured fixed RGB-D camera calibrations."""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Any

import yaml


DEFAULT_HEAD_CAMERA_CALIBRATION_PATH = Path(__file__).with_name("camera_info.yaml")
LENS_DISTORTION_SCHEMA_EXTENSION = "omni.usd.schema.omni_lens_distortion"
DEFAULT_DISTILLATION_CAMERA_WIDTH = 320
DEFAULT_DISTILLATION_CAMERA_HEIGHT = 180
PINHOLE_PROJECTION = "pinhole"
OPENCV_DISTORTED_PROJECTION = "opencv_distorted"
HEAD_CAMERA_PROJECTION_MODES = (
    PINHOLE_PROJECTION,
    OPENCV_DISTORTED_PROJECTION,
)
DEFAULT_HEAD_CAMERA_PROJECTION = PINHOLE_PROJECTION


def _float_tuple(values: Any, *, length: int, name: str) -> tuple[float, ...]:
    result = tuple(float(value) for value in values)
    if len(result) != length:
        raise ValueError(f"{name} must contain {length} values, got {len(result)}")
    if not all(math.isfinite(value) for value in result):
        raise ValueError(f"{name} must contain only finite values")
    return result


@dataclass(frozen=True)
class CameraIntrinsics:
    """Pinhole intrinsics and OpenCV plumb-bob distortion parameters."""

    frame_id: str
    width: int
    height: int
    camera_matrix: tuple[float, ...]
    distortion_model: str
    distortion_coefficients: tuple[float, ...]

    def __post_init__(self) -> None:
        if self.width <= 0 or self.height <= 0:
            raise ValueError("camera resolution must be positive")
        if len(self.camera_matrix) != 9:
            raise ValueError("camera matrix must contain nine row-major values")
        if self.camera_matrix[0] <= 0.0 or self.camera_matrix[4] <= 0.0:
            raise ValueError("camera focal lengths must be positive")
        if self.camera_matrix[6:] != (0.0, 0.0, 1.0):
            raise ValueError("camera matrix must end with [0, 0, 1]")
        if self.distortion_model != "plumb_bob":
            raise ValueError(
                f"unsupported camera distortion model: {self.distortion_model!r}"
            )
        if len(self.distortion_coefficients) not in (5, 8, 12):
            raise ValueError("plumb-bob distortion must contain 5, 8, or 12 values")

    @property
    def fx(self) -> float:
        return self.camera_matrix[0]

    @property
    def fy(self) -> float:
        return self.camera_matrix[4]

    @property
    def cx(self) -> float:
        return self.camera_matrix[2]

    @property
    def cy(self) -> float:
        return self.camera_matrix[5]

    @property
    def opencv_pinhole_coefficients(self) -> tuple[float, ...]:
        """Return Isaac Sim's 12-value OpenCV pinhole coefficient ordering."""

        return self.distortion_coefficients + (0.0,) * (
            12 - len(self.distortion_coefficients)
        )

    def scaled(self, width: int, height: int) -> CameraIntrinsics:
        """Scale K to an aspect-ratio-preserving output resolution."""

        if width <= 0 or height <= 0:
            raise ValueError("camera resolution must be positive")
        scale_x = width / self.width
        scale_y = height / self.height
        if not math.isclose(scale_x, scale_y, rel_tol=0.0, abs_tol=1.0e-9):
            raise ValueError(
                "calibrated camera resolution must preserve the native "
                f"{self.width}:{self.height} aspect ratio; got {width}:{height}"
            )
        matrix = list(self.camera_matrix)
        matrix[0] *= scale_x
        matrix[2] *= scale_x
        matrix[4] *= scale_y
        matrix[5] *= scale_y
        return CameraIntrinsics(
            frame_id=self.frame_id,
            width=width,
            height=height,
            camera_matrix=tuple(matrix),
            distortion_model=self.distortion_model,
            distortion_coefficients=self.distortion_coefficients,
        )


@dataclass(frozen=True)
class RigidTransform:
    """One parent-to-child transform from the calibration file."""

    parent_frame_id: str
    child_frame_id: str
    translation_m: tuple[float, float, float]
    rotation_wxyz: tuple[float, float, float, float]

    def __post_init__(self) -> None:
        norm = math.sqrt(sum(value * value for value in self.rotation_wxyz))
        if not math.isclose(norm, 1.0, rel_tol=0.0, abs_tol=1.0e-5):
            raise ValueError(
                f"{self.parent_frame_id}->{self.child_frame_id} quaternion "
                f"is not normalized: norm={norm}"
            )


@dataclass(frozen=True)
class HeadCameraCalibration:
    """Measured RGB-D intrinsics and fixed robot mount transform."""

    color: CameraIntrinsics
    depth: CameraIntrinsics
    fixed_mount: RigidTransform
    represents_camera_frame: str
    reference_pose: str
    transforms: tuple[RigidTransform, ...]
    source_path: Path


def _load_intrinsics(data: dict[str, Any], name: str) -> CameraIntrinsics:
    resolution = data["resolution"]
    distortion = data["distortion"]
    return CameraIntrinsics(
        frame_id=str(data["frame_id"]),
        width=int(resolution["width"]),
        height=int(resolution["height"]),
        camera_matrix=_float_tuple(
            data["camera_matrix"], length=9, name=f"{name}.camera_matrix"
        ),
        distortion_model=str(distortion["model"]),
        distortion_coefficients=tuple(
            float(value) for value in distortion["coefficients"]
        ),
    )


def _load_transform(data: dict[str, Any]) -> RigidTransform:
    translation = data["translation_m"]
    rotation = data["rotation_xyzw"]
    return RigidTransform(
        parent_frame_id=str(data["parent_frame_id"]),
        child_frame_id=str(data["child_frame_id"]),
        translation_m=(
            float(translation["x"]),
            float(translation["y"]),
            float(translation["z"]),
        ),
        rotation_wxyz=(
            float(rotation["w"]),
            float(rotation["x"]),
            float(rotation["y"]),
            float(rotation["z"]),
        ),
    )


def load_head_camera_calibration(
    path: str | Path = DEFAULT_HEAD_CAMERA_CALIBRATION_PATH,
    *,
    expected_parent_frame_id: str | None = "head_roll_link",
) -> HeadCameraCalibration:
    """Load the checked-in real-robot calibration YAML."""

    source_path = Path(path).expanduser().resolve()
    with source_path.open(encoding="utf-8") as stream:
        document = yaml.safe_load(stream)
    if not isinstance(document, dict):
        raise ValueError(f"camera calibration must be a mapping: {source_path}")

    intrinsic = document["intrinsic"]
    extrinsic = document["extrinsic"]
    fixed_mount_data = extrinsic["fixed_mount"]
    calibration = HeadCameraCalibration(
        color=_load_intrinsics(intrinsic["color"], "color"),
        depth=_load_intrinsics(intrinsic["depth"], "depth"),
        fixed_mount=_load_transform(fixed_mount_data),
        represents_camera_frame=str(fixed_mount_data["represents_camera_frame"]),
        reference_pose=str(fixed_mount_data["reference_pose"]),
        transforms=tuple(_load_transform(item) for item in extrinsic["transforms"]),
        source_path=source_path,
    )
    if (
        expected_parent_frame_id is not None
        and calibration.fixed_mount.parent_frame_id != expected_parent_frame_id
    ):
        raise ValueError(
            "camera fixed mount must be parented to "
            f"{expected_parent_frame_id}, got {calibration.fixed_mount.parent_frame_id}"
        )
    if calibration.represents_camera_frame != calibration.color.frame_id:
        raise ValueError(
            "fixed mount must represent the calibrated color optical frame"
        )
    return calibration


HEAD_CAMERA_CALIBRATION = load_head_camera_calibration()


def validate_head_camera_projection(projection: str) -> str:
    """Validate and normalize the shared simulated head-camera projection."""

    value = str(projection)
    if value not in HEAD_CAMERA_PROJECTION_MODES:
        known = ", ".join(HEAD_CAMERA_PROJECTION_MODES)
        raise ValueError(f"unknown head-camera projection {value!r}; use {known}")
    return value


def add_head_camera_projection_argument(parser: Any) -> None:
    """Add the shared optional projection override to an argument parser."""

    parser.add_argument(
        "--head-camera-projection",
        "--head_camera_projection",
        dest="head_camera_projection",
        choices=HEAD_CAMERA_PROJECTION_MODES,
        default=DEFAULT_HEAD_CAMERA_PROJECTION,
        help=(
            "Simulated head-camera projection. Pinhole is the memory-efficient "
            "distillation default; OpenCV distortion is an explicit opt-in."
        ),
    )


def configure_head_camera_projection_startup(app_launcher_args: Any) -> str:
    """Conditionally enable the RTX lens schema before Kit starts.

    USD caches its schema registry during startup, so enabling this extension
    after ``AppLauncher`` returns is too late.
    """

    projection = validate_head_camera_projection(
        getattr(
            app_launcher_args,
            "head_camera_projection",
            DEFAULT_HEAD_CAMERA_PROJECTION,
        )
    )
    if projection == PINHOLE_PROJECTION:
        return projection
    kit_args = str(getattr(app_launcher_args, "kit_args", "") or "")
    if LENS_DISTORTION_SCHEMA_EXTENSION not in kit_args.split():
        app_launcher_args.kit_args = (
            f"{kit_args} --enable {LENS_DISTORTION_SCHEMA_EXTENSION}".strip()
        )
    return projection


def make_pinhole_camera_cfg(sim_utils: Any, intrinsics: CameraIntrinsics) -> Any:
    """Build the shared calibrated ideal-pinhole USD camera projection."""

    return sim_utils.PinholeCameraCfg.from_intrinsic_matrix(
        intrinsic_matrix=list(intrinsics.camera_matrix),
        width=intrinsics.width,
        height=intrinsics.height,
        clipping_range=(0.01, 5.0),
        focus_distance=400.0,
    )


def apply_head_camera_projection(
    prim_path_pattern: str,
    intrinsics: CameraIntrinsics,
    projection: str = DEFAULT_HEAD_CAMERA_PROJECTION,
) -> int:
    """Optionally apply measured distortion over the calibrated pinhole camera."""

    projection = validate_head_camera_projection(projection)
    if projection == PINHOLE_PROJECTION:
        return 0

    from pxr import Gf, Tf

    import isaaclab.sim as sim_utils

    prims = sim_utils.find_matching_prims(prim_path_pattern)
    if not prims:
        raise RuntimeError(f"no camera prims match {prim_path_pattern!r}")

    attributes = {
        "omni:lensdistortion:model": "opencvPinhole",
        "omni:lensdistortion:opencvPinhole:imageSize": Gf.Vec2i(
            intrinsics.width, intrinsics.height
        ),
        "omni:lensdistortion:opencvPinhole:cx": intrinsics.cx,
        "omni:lensdistortion:opencvPinhole:cy": intrinsics.cy,
        "omni:lensdistortion:opencvPinhole:fx": intrinsics.fx,
        "omni:lensdistortion:opencvPinhole:fy": intrinsics.fy,
    }
    coefficient_names = (
        "k1",
        "k2",
        "p1",
        "p2",
        "k3",
        "k4",
        "k5",
        "k6",
        "s1",
        "s2",
        "s3",
        "s4",
    )
    attributes.update(
        {
            f"omni:lensdistortion:opencvPinhole:{name}": value
            for name, value in zip(
                coefficient_names,
                intrinsics.opencv_pinhole_coefficients,
                strict=True,
            )
        }
    )
    for prim in prims:
        try:
            prim.ApplyAPI("OmniLensDistortionOpenCvPinholeAPI")
        except Tf.ErrorException as exc:
            raise RuntimeError(
                "OpenCV lens schema is not registered; call "
                "configure_head_camera_projection_startup() before constructing "
                "AppLauncher"
            ) from exc
        for attribute_name, value in attributes.items():
            attribute = prim.GetAttribute(attribute_name)
            if not attribute.IsValid():
                raise RuntimeError(
                    "Isaac Sim does not expose the OpenCV pinhole attribute "
                    f"{attribute_name!r} on {prim.GetPath()}"
                )
            if not attribute.Set(value):
                raise RuntimeError(
                    f"failed to set {attribute_name!r} on {prim.GetPath()}"
                )
    return len(prims)
