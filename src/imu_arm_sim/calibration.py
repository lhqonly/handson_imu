"""Wearable zero-pose calibration for a pair of absolute IMU orientations."""

from __future__ import annotations

from dataclasses import dataclass

from numpy.typing import ArrayLike

from .kinematics import Quaternion, quat_inverse, quat_multiply, quat_normalize


@dataclass(frozen=True, slots=True)
class CalibratedImuPair:
    """Upper-arm and forearm orientations relative to the captured zero pose."""

    upper_world_wxyz: Quaternion
    forearm_world_wxyz: Quaternion


@dataclass(frozen=True, slots=True)
class ZeroPoseCalibration:
    """Reference orientations captured while the arm is straight and relaxed.

    The left delta ``current * inverse(reference)`` cancels each sensor's fixed
    mounting rotation.  At the captured pose both model links are identity, so
    the MuJoCo arm starts straight down even if the two boxes were not mounted
    at numerically identical raw orientations.
    """

    upper_reference_wxyz: Quaternion
    forearm_reference_wxyz: Quaternion

    @classmethod
    def capture(
        cls,
        upper_raw_wxyz: ArrayLike,
        forearm_raw_wxyz: ArrayLike,
    ) -> ZeroPoseCalibration:
        return cls(
            upper_reference_wxyz=quat_normalize(upper_raw_wxyz),
            forearm_reference_wxyz=quat_normalize(forearm_raw_wxyz),
        )

    def apply(
        self,
        upper_raw_wxyz: ArrayLike,
        forearm_raw_wxyz: ArrayLike,
    ) -> CalibratedImuPair:
        upper_delta = quat_multiply(
            quat_normalize(upper_raw_wxyz),
            quat_inverse(self.upper_reference_wxyz),
        )
        forearm_delta = quat_multiply(
            quat_normalize(forearm_raw_wxyz),
            quat_inverse(self.forearm_reference_wxyz),
        )
        return CalibratedImuPair(
            upper_world_wxyz=upper_delta,
            forearm_world_wxyz=forearm_delta,
        )
