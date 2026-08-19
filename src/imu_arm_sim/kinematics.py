"""Quaternion kinematics for a two-IMU, two-segment arm.

All public functions use MuJoCo's scalar-first quaternion convention:
``(w, x, y, z)``.  IMU orientations are interpreted as link-to-world
orientations.  Therefore the elbow joint orientation is the forearm
orientation expressed in the upper-arm frame::

    q_elbow = inverse(q_upper_world) * q_forearm_world
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from numpy.typing import ArrayLike, NDArray

Quaternion = NDArray[np.float64]


@dataclass(frozen=True, slots=True)
class JointOrientations:
    """MuJoCo ball-joint orientations in ``(w, x, y, z)`` order."""

    shoulder_wxyz: Quaternion
    elbow_wxyz: Quaternion


def _quaternion(value: ArrayLike, *, name: str = "quaternion") -> Quaternion:
    quaternion = np.asarray(value, dtype=np.float64)
    if quaternion.shape != (4,):
        raise ValueError(f"{name} must contain exactly four values in wxyz order")
    if not np.isfinite(quaternion).all():
        raise ValueError(f"{name} must contain only finite values")

    norm = float(np.linalg.norm(quaternion))
    if norm <= np.finfo(np.float64).eps:
        raise ValueError(f"{name} must have non-zero norm")
    return quaternion / norm


def quat_normalize(quaternion_wxyz: ArrayLike) -> Quaternion:
    """Return a normalized scalar-first orientation quaternion."""

    return _quaternion(quaternion_wxyz)


def quat_inverse(quaternion_wxyz: ArrayLike) -> Quaternion:
    """Return the inverse of an orientation quaternion."""

    w, x, y, z = _quaternion(quaternion_wxyz)
    return np.array([w, -x, -y, -z], dtype=np.float64)


def quat_multiply(left_wxyz: ArrayLike, right_wxyz: ArrayLike) -> Quaternion:
    """Hamilton product of two orientation quaternions.

    The result represents applying ``right_wxyz`` in the local frame and then
    ``left_wxyz``.  Inputs and output are normalized to prevent numeric drift.
    """

    w1, x1, y1, z1 = _quaternion(left_wxyz, name="left quaternion")
    w2, x2, y2, z2 = _quaternion(right_wxyz, name="right quaternion")
    product = np.array(
        [
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        ],
        dtype=np.float64,
    )
    return _quaternion(product, name="quaternion product")


def quat_from_axis_angle(axis_xyz: ArrayLike, angle_rad: float) -> Quaternion:
    """Create a scalar-first quaternion from an axis and angle in radians."""

    axis = np.asarray(axis_xyz, dtype=np.float64)
    if axis.shape != (3,):
        raise ValueError("axis must contain exactly three values")
    if not np.isfinite(axis).all() or not np.isfinite(angle_rad):
        raise ValueError("axis and angle must contain only finite values")

    norm = float(np.linalg.norm(axis))
    if norm <= np.finfo(np.float64).eps:
        raise ValueError("axis must have non-zero norm")
    unit_axis = axis / norm
    half_angle = float(angle_rad) / 2.0
    return np.concatenate(
        (
            np.array([np.cos(half_angle)], dtype=np.float64),
            unit_axis * np.sin(half_angle),
        )
    )


def quat_rotate_vector(quaternion_wxyz: ArrayLike, vector_xyz: ArrayLike) -> NDArray[np.float64]:
    """Rotate a three-dimensional vector by an orientation quaternion."""

    w, x, y, z = _quaternion(quaternion_wxyz)
    vector = np.asarray(vector_xyz, dtype=np.float64)
    if vector.shape != (3,):
        raise ValueError("vector must contain exactly three values")
    if not np.isfinite(vector).all():
        raise ValueError("vector must contain only finite values")

    imaginary = np.array([x, y, z], dtype=np.float64)
    twice_cross = 2.0 * np.cross(imaginary, vector)
    return vector + w * twice_cross + np.cross(imaginary, twice_cross)


def joint_orientations_from_imus(
    upper_world_wxyz: ArrayLike,
    forearm_world_wxyz: ArrayLike,
) -> JointOrientations:
    """Map absolute upper-arm and forearm IMU poses to MuJoCo ball joints.

    The shoulder's parent is the fixed world frame, so its joint quaternion is
    the upper-arm world orientation.  The elbow's parent is the upper arm, so
    its quaternion is ``inverse(upper) * forearm``.
    """

    upper_world = _quaternion(upper_world_wxyz, name="upper-arm quaternion")
    forearm_world = _quaternion(forearm_world_wxyz, name="forearm quaternion")
    elbow_relative = quat_multiply(quat_inverse(upper_world), forearm_world)
    return JointOrientations(
        shoulder_wxyz=upper_world.copy(),
        elbow_wxyz=elbow_relative,
    )
