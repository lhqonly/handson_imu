"""Deterministic two-hand ReboCap source for hardware-independent UI work."""

from __future__ import annotations

import math
import threading
import time
from typing import Self

from .rebocap_source import (
    REBOCAP_JOINT_NAMES,
    QuaternionTuple,
    RebocapConnectionError,
    RebocapFrame,
    RebocapTimeout,
)

_IDENTITY_QUATERNION: QuaternionTuple = (1.0, 0.0, 0.0, 0.0)
_MOVING_HAND_JOINT_INDICES = (20, 21, 22, 23)


def _y_axis_quaternion(angle_rad: float) -> QuaternionTuple:
    half_angle = angle_rad * 0.5
    return (math.cos(half_angle), 0.0, math.sin(half_angle), 0.0)


def two_hand_mock_frame(timestamp_s: float) -> RebocapFrame:
    """Build a deterministic global-pose frame with motion only in both hands.

    The physical hand trackers map to wrist bones 20 and 21.  Their distal hand
    helper bones 22 and 23 copy their parent global rotations, matching the
    vendor contract when no independent finger tracker exists.
    """

    if isinstance(timestamp_s, bool) or not math.isfinite(timestamp_s) or timestamp_s < 0.0:
        raise ValueError("timestamp_s must be a finite non-negative number")

    phase = 2.0 * math.pi * 0.4 * timestamp_s
    wrist_angle = 0.55 * math.sin(phase)

    left_wrist, right_wrist, left_hand, right_hand = _MOVING_HAND_JOINT_INDICES
    pose = [_IDENTITY_QUATERNION for _ in REBOCAP_JOINT_NAMES]
    pose[left_wrist] = _y_axis_quaternion(wrist_angle)
    pose[right_wrist] = _y_axis_quaternion(-wrist_angle)
    pose[left_hand] = pose[left_wrist]
    pose[right_hand] = pose[right_wrist]
    return RebocapFrame(
        root_position_m=(0.0, 0.0, 0.95),
        pose24_wxyz=tuple(pose),
        static_index=-1,
        timestamp_s=float(timestamp_s),
    )


class TwoHandMockSource:
    """Clocked ``RebocapSource``-compatible generator for the two hand slots.

    Frames are produced lazily by ``wait_for_frame``.  A slow consumer skips
    expired ticks instead of replaying a backlog, matching the real adapter's
    latest-frame behavior.
    """

    def __init__(self, *, rate_hz: float = 60.0) -> None:
        if isinstance(rate_hz, bool) or not math.isfinite(rate_hz) or rate_hz <= 0.0:
            raise ValueError("rate_hz must be a finite positive number")
        self.rate_hz = float(rate_hz)
        self._period_s = 1.0 / self.rate_hz
        self._condition = threading.Condition()
        self._opened = False
        self._start_monotonic_s = 0.0
        self._last_sequence = -1
        self._generation = 0

    @property
    def is_open(self) -> bool:
        with self._condition:
            return self._opened

    def open(self) -> Self:
        with self._condition:
            if self._opened:
                raise RebocapConnectionError("Two-hand mock source 已经连接")
            self._generation += 1
            self._start_monotonic_s = time.monotonic()
            self._last_sequence = -1
            self._opened = True
            self._condition.notify_all()
        return self

    def close(self) -> None:
        with self._condition:
            self._opened = False
            self._condition.notify_all()

    def wait_for_frame(self, *, timeout_s: float = 2.0) -> RebocapFrame:
        """Wait for the next mock tick and return its complete ``pose24`` frame."""

        if not math.isfinite(timeout_s) or timeout_s < 0.0:
            raise ValueError("timeout_s must be finite and non-negative")
        deadline_s = time.monotonic() + timeout_s

        with self._condition:
            if not self._opened:
                raise RebocapConnectionError("Two-hand mock source 尚未连接")
            generation = self._generation

            while True:
                if not self._opened or self._generation != generation:
                    raise RebocapConnectionError("Two-hand mock source 会话已关闭或更换")
                now_s = time.monotonic()
                next_sequence = self._last_sequence + 1
                due_s = self._start_monotonic_s + next_sequence * self._period_s
                if now_s >= due_s:
                    if self._last_sequence < 0:
                        sequence = 0
                    else:
                        elapsed_s = max(0.0, now_s - self._start_monotonic_s)
                        current_sequence = math.floor(elapsed_s * self.rate_hz)
                        sequence = max(next_sequence, current_sequence)
                    self._last_sequence = sequence
                    break

                remaining_s = min(due_s, deadline_s) - now_s
                if remaining_s <= 0.0:
                    raise RebocapTimeout(f"等待 two-hand mock 姿态帧超时（{timeout_s:.3f} 秒）")
                self._condition.wait(remaining_s)

        return two_hand_mock_frame(sequence / self.rate_hz)

    def __enter__(self) -> Self:
        return self.open()

    def __exit__(self, exc_type: object, exc_value: object, traceback: object) -> None:
        del exc_type, exc_value, traceback
        self.close()


__all__ = ["TwoHandMockSource", "two_hand_mock_frame"]
