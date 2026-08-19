from __future__ import annotations

import numpy as np

from imu_arm_sim.calibration import ZeroPoseCalibration
from imu_arm_sim.kinematics import quat_from_axis_angle, quat_multiply


def test_zero_pose_cancels_different_fixed_sensor_mounts() -> None:
    upper_mount = quat_from_axis_angle([1, 0, 0], np.deg2rad(20.0))
    forearm_mount = quat_from_axis_angle([0, 0, 1], np.deg2rad(-35.0))
    calibration = ZeroPoseCalibration.capture(upper_mount, forearm_mount)

    upper_motion = quat_from_axis_angle([0, 1, 0], np.deg2rad(45.0))
    forearm_motion = quat_from_axis_angle([0, 1, 0], np.deg2rad(80.0))
    upper_raw = quat_multiply(upper_motion, upper_mount)
    forearm_raw = quat_multiply(forearm_motion, forearm_mount)

    pair = calibration.apply(upper_raw, forearm_raw)

    np.testing.assert_allclose(pair.upper_world_wxyz, upper_motion, atol=1e-12)
    np.testing.assert_allclose(pair.forearm_world_wxyz, forearm_motion, atol=1e-12)
