from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from imu_arm_sim.kinematics import (
    joint_orientations_from_imus,
    quat_from_axis_angle,
    quat_inverse,
    quat_multiply,
    quat_rotate_vector,
)
from imu_arm_sim.synthetic import (
    DEFAULT_CYCLE_SECONDS,
    synthetic_imu_sample,
)


def test_axis_angle_uses_wxyz_order() -> None:
    quaternion = quat_from_axis_angle([0.0, 0.0, 1.0], np.pi / 2.0)

    np.testing.assert_allclose(
        quaternion,
        [np.sqrt(0.5), 0.0, 0.0, np.sqrt(0.5)],
        atol=1e-12,
    )
    np.testing.assert_allclose(
        quat_rotate_vector(quaternion, [1.0, 0.0, 0.0]),
        [0.0, 1.0, 0.0],
        atol=1e-12,
    )


def test_relative_elbow_orientation_reconstructs_forearm() -> None:
    upper_world = quat_from_axis_angle([0.0, 1.0, 0.0], np.deg2rad(35.0))
    expected_elbow = quat_from_axis_angle([1.0, 0.0, 0.0], np.deg2rad(70.0))
    forearm_world = quat_multiply(upper_world, expected_elbow)

    joints = joint_orientations_from_imus(upper_world, forearm_world)

    np.testing.assert_allclose(joints.shoulder_wxyz, upper_world, atol=1e-12)
    np.testing.assert_allclose(joints.elbow_wxyz, expected_elbow, atol=1e-12)
    np.testing.assert_allclose(
        quat_multiply(joints.shoulder_wxyz, joints.elbow_wxyz),
        forearm_world,
        atol=1e-12,
    )
    np.testing.assert_allclose(
        joints.elbow_wxyz,
        quat_multiply(quat_inverse(upper_world), forearm_world),
        atol=1e-12,
    )


def test_synthetic_motion_starts_neutral_and_reaches_peak_mid_cycle() -> None:
    neutral = synthetic_imu_sample(0.0)
    peak = synthetic_imu_sample(DEFAULT_CYCLE_SECONDS / 2.0)

    np.testing.assert_allclose(neutral.upper_world_wxyz, [1.0, 0.0, 0.0, 0.0])
    np.testing.assert_allclose(neutral.forearm_world_wxyz, [1.0, 0.0, 0.0, 0.0])

    peak_joints = joint_orientations_from_imus(
        peak.upper_world_wxyz,
        peak.forearm_world_wxyz,
    )
    expected_shoulder = quat_from_axis_angle(
        [0.0, 1.0, 0.0],
        np.deg2rad(80.0),
    )
    expected_elbow = quat_from_axis_angle(
        [0.0, 1.0, 0.0],
        np.deg2rad(105.0),
    )
    np.testing.assert_allclose(peak_joints.shoulder_wxyz, expected_shoulder, atol=1e-12)
    np.testing.assert_allclose(peak_joints.elbow_wxyz, expected_elbow, atol=1e-12)


@pytest.mark.parametrize(
    "bad_quaternion",
    ([0.0, 0.0, 0.0, 0.0], [1.0, 2.0, 3.0], [np.nan, 0.0, 0.0, 0.0]),
)
def test_invalid_quaternion_is_rejected(bad_quaternion: list[float]) -> None:
    with pytest.raises(ValueError):
        joint_orientations_from_imus(bad_quaternion, [1.0, 0.0, 0.0, 0.0])
