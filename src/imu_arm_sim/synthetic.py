"""Deterministic virtual IMU data for the first MuJoCo arm MVP."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .kinematics import Quaternion, quat_from_axis_angle, quat_multiply

DEFAULT_CYCLE_SECONDS = 4.0
DEFAULT_SHOULDER_PEAK_RAD = float(np.deg2rad(80.0))
DEFAULT_ELBOW_PEAK_RAD = float(np.deg2rad(105.0))


@dataclass(frozen=True, slots=True)
class SyntheticImuSample:
    """A coherent pair of absolute virtual IMU orientations."""

    timestamp_s: float
    upper_world_wxyz: Quaternion
    forearm_world_wxyz: Quaternion


def motion_fraction(timestamp_s: float, *, cycle_s: float = DEFAULT_CYCLE_SECONDS) -> float:
    """Return a smooth 0 -> 1 -> 0 periodic motion fraction."""

    if not np.isfinite(timestamp_s):
        raise ValueError("timestamp_s must be finite")
    if not np.isfinite(cycle_s) or cycle_s <= 0.0:
        raise ValueError("cycle_s must be finite and greater than zero")

    phase = (float(timestamp_s) % float(cycle_s)) / float(cycle_s)
    return float(0.5 - 0.5 * np.cos(2.0 * np.pi * phase))


def synthetic_imu_sample(
    timestamp_s: float,
    *,
    cycle_s: float = DEFAULT_CYCLE_SECONDS,
    shoulder_peak_rad: float = DEFAULT_SHOULDER_PEAK_RAD,
    elbow_peak_rad: float = DEFAULT_ELBOW_PEAK_RAD,
) -> SyntheticImuSample:
    """Generate a virtual lift-and-flex motion.

    Both joints rotate about the model's local +Y axis.  The returned forearm
    quaternion is absolute/world-frame data, just like a fused IMU output:
    ``q_forearm_world = q_upper_world * q_elbow_relative``.
    """

    if not np.isfinite(shoulder_peak_rad) or not np.isfinite(elbow_peak_rad):
        raise ValueError("peak angles must be finite")

    fraction = motion_fraction(timestamp_s, cycle_s=cycle_s)
    upper_world = quat_from_axis_angle(
        [0.0, 1.0, 0.0],
        fraction * float(shoulder_peak_rad),
    )
    elbow_relative = quat_from_axis_angle(
        [0.0, 1.0, 0.0],
        fraction * float(elbow_peak_rad),
    )
    forearm_world = quat_multiply(upper_world, elbow_relative)
    return SyntheticImuSample(
        timestamp_s=float(timestamp_s),
        upper_world_wxyz=upper_world,
        forearm_world_wxyz=forearm_world,
    )
