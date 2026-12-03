"""Franka FR3 + Inspire right-hand configuration for Isaac Lab.

The official Tiangong2Pro hand is the default. Set
``FR3_INSPIREHAND_ASSET_PROFILE=calibrated`` before launching Python to use the
preserved pre-migration, hardware-calibrated USD and its matching runtime
limits, policy ranges, and software mimic graph.
"""

from __future__ import annotations

import os

import isaaclab.sim as sim_utils
from isaaclab.actuators.actuator_cfg import ImplicitActuatorCfg
from isaaclab.assets.articulation import ArticulationCfg

MODULE_PATH = os.path.dirname(__file__)
FR3_INSPIREHAND_ASSET_PROFILE = os.environ.get(
    "FR3_INSPIREHAND_ASSET_PROFILE", "official"
).strip().lower()
if FR3_INSPIREHAND_ASSET_PROFILE not in {"official", "calibrated"}:
    raise ValueError(
        "FR3_INSPIREHAND_ASSET_PROFILE must be 'official' or 'calibrated', got "
        f"{FR3_INSPIREHAND_ASSET_PROFILE!r}"
    )

_OFFICIAL_USD_PATH = os.path.join(MODULE_PATH, "fr3_inspirehand.usd")
_CALIBRATED_USD_PATH = os.path.join(
    MODULE_PATH,
    "backups",
    "calibrated_2026-09-08",
    "fr3_inspirehand.usd",
)
FR3_INSPIREHAND_USD_PATH = (
    _CALIBRATED_USD_PATH
    if FR3_INSPIREHAND_ASSET_PROFILE == "calibrated"
    else _OFFICIAL_USD_PATH
)

FR3_INSPIREHAND_ARM_JOINT_NAMES = [
    "fr3_joint1",
    "fr3_joint2",
    "fr3_joint3",
    "fr3_joint4",
    "fr3_joint5",
    "fr3_joint6",
    "fr3_joint7",
]

# The FR3 flange link the Inspire hand is mounted on (force-sensor fallback
# body and EE frame anchor for the franka task families).
FR3_INSPIREHAND_FLANGE_BODY = "fr3_link8"

_HAND_POLICY_JOINT_NAMES = [
    "index_joint_0",
    "middle_joint_0",
    "ring_joint_0",
    "little_joint_0",
    "thumb_joint_0",
    "thumb_joint_1",
]

_HAND_ACTUATED_JOINT_NAMES = [
    "index_joint_0",
    "index_joint_1",
    "middle_joint_0",
    "middle_joint_1",
    "ring_joint_0",
    "ring_joint_1",
    "little_joint_0",
    "little_joint_1",
    "thumb_joint_0",
    "thumb_joint_1",
    "thumb_joint_2",
    "thumb_joint_3",
]

FR3_INSPIREHAND_POLICY_JOINT_NAMES = [
    *FR3_INSPIREHAND_ARM_JOINT_NAMES,
    *_HAND_POLICY_JOINT_NAMES,
]

FR3_INSPIREHAND_ACTUATED_JOINT_NAMES = [
    *FR3_INSPIREHAND_ARM_JOINT_NAMES,
    *_HAND_ACTUATED_JOINT_NAMES,
]

# Official right-hand mimic graph, compatibility-renamed to the established
# forgeUltra joint contract.  Insertion order is significant for the chained
# thumb relationship: thumb_joint_2 must be expanded before thumb_joint_3.
FR3_INSPIREHAND_MIMIC_JOINT_MAP = {
    "index_joint_1": ("index_joint_0", 1.1169, 0.0),
    "middle_joint_1": ("middle_joint_0", 1.1169, 0.0),
    "ring_joint_1": ("ring_joint_0", 1.1169, 0.0),
    "little_joint_1": ("little_joint_0", 1.1169, 0.0),
    "thumb_joint_2": ("thumb_joint_1", 1.1425, 0.0),
    "thumb_joint_3": ("thumb_joint_2", 0.7508, 0.0),
}

# Policy ranges derived from the official joint limits.  thumb_joint_1 is
# capped below its own 0.48-rad upper limit so its 1.1425x follower remains
# within thumb_joint_2's official 0.3578-rad upper limit.
FR3_INSPIREHAND_THUMB_PINCH_RANGES = (
    (0.0, 1.246165),
    (0.0, 0.3578 / 1.1425),
)
FR3_INSPIREHAND_INDEX_PINCH_RANGES = ((0.0, 1.333),)

if FR3_INSPIREHAND_ASSET_PROFILE == "calibrated":
    # Exact pre-migration coupling used by the checkpointed controller.
    FR3_INSPIREHAND_MIMIC_JOINT_MAP = {
        "index_joint_1": ("index_joint_0", 1.03806229, 0.04324075),
        "middle_joint_1": ("middle_joint_0", 1.03806228, 0.03728233),
        "ring_joint_1": ("ring_joint_0", 1.03806228, 0.03728234),
        "little_joint_1": ("little_joint_0", 1.03806228, 0.03728233),
        "thumb_joint_2": ("thumb_joint_1", 1.334, 0.0),
        "thumb_joint_3": ("thumb_joint_1", 0.667, 0.0),
    }
    FR3_INSPIREHAND_THUMB_PINCH_RANGES = (
        (0.300, 1.200),
        (-0.0175, 0.500),
    )
    FR3_INSPIREHAND_INDEX_PINCH_RANGES = ((0.0, 1.100),)

_HAND_ONLY = set(_HAND_ACTUATED_JOINT_NAMES)

# The official URDF supplies effort=50 and velocity=1 for every right-hand
# revolute joint.  Drive stiffness/damping remain simulator settings because
# the URDF does not prescribe them; retain the proven Inspire drive tuning.
_HAND_STIFFNESS = {
    "index_joint_0": 4.76,
    "middle_joint_0": 4.76,
    "ring_joint_0": 4.76,
    "little_joint_0": 4.76,
    "index_joint_1": 0.9,
    "middle_joint_1": 0.9,
    "ring_joint_1": 0.9,
    "little_joint_1": 0.9,
    "thumb_joint_0": 6.95,
    "thumb_joint_1": 6.95,
    "thumb_joint_2": 4.76,
    "thumb_joint_3": 0.9,
}
_HAND_DAMPING = {
    "index_joint_0": 0.21,
    "middle_joint_0": 0.21,
    "ring_joint_0": 0.21,
    "little_joint_0": 0.21,
    "index_joint_1": 0.042,
    "middle_joint_1": 0.042,
    "ring_joint_1": 0.042,
    "little_joint_1": 0.042,
    "thumb_joint_0": 0.29,
    "thumb_joint_1": 0.29,
    "thumb_joint_2": 0.21,
    "thumb_joint_3": 0.042,
}
_HAND_EFFORT_LIMITS = {name: 50.0 for name in _HAND_ACTUATED_JOINT_NAMES}
_HAND_VELOCITY_LIMITS = {name: 1.0 for name in _HAND_ACTUATED_JOINT_NAMES}

if FR3_INSPIREHAND_ASSET_PROFILE == "calibrated":
    _HAND_EFFORT_LIMITS = {
        "index_joint_0": 1.864,
        "middle_joint_0": 1.864,
        "ring_joint_0": 1.864,
        "little_joint_0": 1.864,
        "index_joint_1": 0.638,
        "middle_joint_1": 0.638,
        "ring_joint_1": 0.638,
        "little_joint_1": 0.638,
        "thumb_joint_0": 3.3,
        "thumb_joint_1": 3.3,
        "thumb_joint_2": 1.864,
        "thumb_joint_3": 0.638,
    }
    _HAND_VELOCITY_LIMITS = {
        "index_joint_0": 16.08,
        "middle_joint_0": 16.08,
        "ring_joint_0": 16.08,
        "little_joint_0": 16.08,
        "index_joint_1": 11.62,
        "middle_joint_1": 11.62,
        "ring_joint_1": 11.62,
        "little_joint_1": 11.62,
        "thumb_joint_0": 11.84,
        "thumb_joint_1": 11.84,
        "thumb_joint_2": 16.08,
        "thumb_joint_3": 11.62,
    }

# These two terms are not part of the official URDF.  Keep the established
# simulator-side stabilization values so this asset change is mechanical, not
# an unrelated retuning of the controller.
_HAND_ARMATURE = {
    "index_joint_0": 0.00265,
    "middle_joint_0": 0.00265,
    "ring_joint_0": 0.00265,
    "little_joint_0": 0.00265,
    "index_joint_1": 0.0006,
    "middle_joint_1": 0.0006,
    "ring_joint_1": 0.0006,
    "little_joint_1": 0.0006,
    "thumb_joint_0": 0.0032,
    "thumb_joint_1": 0.0032,
    "thumb_joint_2": 0.00265,
    "thumb_joint_3": 0.0006,
}
_HAND_FRICTION = {
    "index_joint_0": 0.07456,
    "middle_joint_0": 0.07456,
    "ring_joint_0": 0.07456,
    "little_joint_0": 0.07456,
    "index_joint_1": 0.01276,
    "middle_joint_1": 0.01276,
    "ring_joint_1": 0.01276,
    "little_joint_1": 0.01276,
    "thumb_joint_0": 0.132,
    "thumb_joint_1": 0.132,
    "thumb_joint_2": 0.07456,
    "thumb_joint_3": 0.01276,
}

# Arm PD gains are inert at runtime (the env zeroes arm stiffness/damping and
# torque-drives the arm through the impedance controller); the values below are
# the dextrah fr3_tekken baseline in case a code path ever leaves them live.
_FR3_ARM_STIFFNESS = {name: 200.0 for name in FR3_INSPIREHAND_ARM_JOINT_NAMES}
_FR3_ARM_DAMPING = {name: 40.0 for name in FR3_INSPIREHAND_ARM_JOINT_NAMES}

# Real FR3 torque limits: 87 Nm (joints 1-4), 12 Nm (joints 5-7) — these DO
# clamp the impedance torques.
_FR3_ARM_EFFORT_LIMITS = {
    "fr3_joint1": 87.0,
    "fr3_joint2": 87.0,
    "fr3_joint3": 87.0,
    "fr3_joint4": 87.0,
    "fr3_joint5": 12.0,
    "fr3_joint6": 12.0,
    "fr3_joint7": 12.0,
}

# Real FR3 velocity limits (rad/s), matching the values authored in the
# vendored fr3_no_hand.usd (150.1 / 301.4 / 239.5 / 301.4 deg/s).
_FR3_ARM_VELOCITY_LIMITS = {
    "fr3_joint1": 2.62,
    "fr3_joint2": 2.62,
    "fr3_joint3": 2.62,
    "fr3_joint4": 2.62,
    "fr3_joint5": 5.26,
    "fr3_joint6": 4.18,
    "fr3_joint7": 5.26,
}


def _merged(arm: dict, hand: dict) -> dict:
    """Arm entries + the hand-only subset of a shared tiangong2pro gain dict."""
    merged = dict(arm)
    merged.update({name: value for name, value in hand.items() if name in _HAND_ONLY})
    return merged


FR3_INSPIREHAND_CFG = ArticulationCfg(
    spawn=sim_utils.UsdFileCfg(
        usd_path=FR3_INSPIREHAND_USD_PATH,
        activate_contact_sensors=True,
        rigid_props=sim_utils.RigidBodyPropertiesCfg(
            disable_gravity=True,
            retain_accelerations=True,
            linear_damping=0.0,
            angular_damping=0.0,
            max_linear_velocity=100.0,
            max_angular_velocity=500.0,
            max_depenetration_velocity=5.0,
        ),
        articulation_props=sim_utils.ArticulationRootPropertiesCfg(
            enabled_self_collisions=True,
            solver_position_iteration_count=8,
            solver_velocity_iteration_count=2,
            sleep_threshold=0.005,
            stabilization_threshold=0.0005,
        ),
        joint_drive_props=sim_utils.JointDrivePropertiesCfg(drive_type="force"),
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        pos=(0.0, 0.0, 0.0),
        rot=(1.0, 0.0, 0.0, 0.0),
        joint_pos={
            "fr3_joint1": -0.0873,
            "fr3_joint2": -0.6109,
            "fr3_joint3": 0.0,
            "fr3_joint4": -2.6180,
            "fr3_joint5": -0.5236,
            "fr3_joint6": 2.9671,
            "fr3_joint7": 0.0,
            "index_joint_0": 0.0,
            "index_joint_1": 0.04324075 if FR3_INSPIREHAND_ASSET_PROFILE == "calibrated" else 0.0,
            "middle_joint_0": 0.0,
            "middle_joint_1": 0.03728233 if FR3_INSPIREHAND_ASSET_PROFILE == "calibrated" else 0.0,
            "ring_joint_0": 0.0,
            "ring_joint_1": 0.03728234 if FR3_INSPIREHAND_ASSET_PROFILE == "calibrated" else 0.0,
            "little_joint_0": 0.0,
            "little_joint_1": 0.03728233 if FR3_INSPIREHAND_ASSET_PROFILE == "calibrated" else 0.0,
            "thumb_joint_0": 0.4,
            "thumb_joint_1": 0.1,
            "thumb_joint_2": 0.1334 if FR3_INSPIREHAND_ASSET_PROFILE == "calibrated" else 0.11425,
            "thumb_joint_3": 0.0667 if FR3_INSPIREHAND_ASSET_PROFILE == "calibrated" else 0.0857789,
        },
    ),
    actuators={
        "fr3_inspirehand_actuators": ImplicitActuatorCfg(
            joint_names_expr=FR3_INSPIREHAND_ACTUATED_JOINT_NAMES,
            effort_limit_sim=_merged(_FR3_ARM_EFFORT_LIMITS, _HAND_EFFORT_LIMITS),
            velocity_limit_sim=_merged(_FR3_ARM_VELOCITY_LIMITS, _HAND_VELOCITY_LIMITS),
            stiffness=_merged(_FR3_ARM_STIFFNESS, _HAND_STIFFNESS),
            damping=_merged(_FR3_ARM_DAMPING, _HAND_DAMPING),
            armature={name: value for name, value in _HAND_ARMATURE.items() if name in _HAND_ONLY},
            friction={name: value for name, value in _HAND_FRICTION.items() if name in _HAND_ONLY},
        ),
    },
    soft_joint_pos_limit_factor=1.0,
)
"""Configuration of the Franka FR3 + Inspire right-hand robot."""
