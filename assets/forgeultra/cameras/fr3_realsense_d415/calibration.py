"""Load the measured fixed D415 calibration without importing Isaac Sim."""

from pathlib import Path

from assets.cameras.head_camera.calibration import load_head_camera_calibration


FR3_REALSENSE_D415_MODEL = "Intel RealSense D415"
FR3_REALSENSE_D415_CALIBRATION_PATH = Path(__file__).with_name("camera_info.yaml")
FR3_REALSENSE_D415_CAMERA_PRIM = (
    "/World/envs/env_.*/RealSenseD415ColorOpticalCamera"
)

FR3_REALSENSE_D415_CALIBRATION = load_head_camera_calibration(
    FR3_REALSENSE_D415_CALIBRATION_PATH,
    expected_parent_frame_id="fr3_link0",
)


__all__ = [
    "FR3_REALSENSE_D415_CALIBRATION",
    "FR3_REALSENSE_D415_CALIBRATION_PATH",
    "FR3_REALSENSE_D415_CAMERA_PRIM",
    "FR3_REALSENSE_D415_MODEL",
]
