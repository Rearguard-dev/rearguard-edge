"""SO-101 LeRobot degree/percent values <-> ROS joint radians."""
from __future__ import annotations

import math

JOINT_ORDER = (
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
)

# Limits from the official so101_new_calib URDF used elsewhere in this repo.
JOINT_LIMITS_RAD = {
    "shoulder_pan": (-1.91986, 1.91986),
    "shoulder_lift": (-1.74533, 1.74533),
    "elbow_flex": (-1.69, 1.69),
    "wrist_flex": (-1.65806, 1.65806),
    "wrist_roll": (-2.74385, 2.84121),
    "gripper": (-0.174533, 1.74533),
}


def lerobot_to_radians(values: dict[str, float]) -> list[float]:
    """Convert LeRobot body degrees and gripper 0..100 to ROS radians.

    LeRobot 0.6.1 uses MotorNormMode.DEGREES for the five body joints and
    RANGE_0_100 for the gripper. Treating gripper percent as degrees preserves
    the established SO-100/SO-101 dataset convention: 0 -> 0 rad, 100 -> 100°.
    """
    return [math.radians(float(values[f"{joint}.pos"])) for joint in JOINT_ORDER]


def radians_to_lerobot(positions: list[float] | tuple[float, ...]) -> dict[str, float]:
    if len(positions) != len(JOINT_ORDER):
        raise ValueError(f"expected {len(JOINT_ORDER)} joint positions, got {len(positions)}")
    result = {}
    for joint, position in zip(JOINT_ORDER, positions, strict=True):
        lo, hi = JOINT_LIMITS_RAD[joint]
        clipped = min(max(float(position), lo), hi)
        value = math.degrees(clipped)
        if joint == "gripper":
            value = min(max(value, 0.0), 100.0)
        result[f"{joint}.pos"] = value
    return result
