from __future__ import annotations

import math
from collections.abc import Sequence

import pytest

from imu_arm_sim.rebocap_diagnostics import collect_rebocap_diagnostics
from imu_arm_sim.rebocap_source import (
    REBOCAP_JOINT_NAMES,
    RebocapConnectionError,
    RebocapFrame,
    RebocapStreamStats,
    RebocapTimeout,
)


class FakeClock:
    def __init__(self) -> None:
        self.now_s = 0.0

    def __call__(self) -> float:
        return self.now_s


def _identity_frame(timestamp_s: float) -> RebocapFrame:
    pose = tuple((1.0, 0.0, 0.0, 0.0) for _ in REBOCAP_JOINT_NAMES)
    return RebocapFrame((0.0, 0.0, 0.0), pose, -1, timestamp_s)


def _frame_with_bone_rotation(
    timestamp_s: float,
    *,
    bone_name: str,
    angle_deg: float,
) -> RebocapFrame:
    pose = list(_identity_frame(timestamp_s).pose24_wxyz)
    half_angle = math.radians(angle_deg) / 2.0
    pose[REBOCAP_JOINT_NAMES.index(bone_name)] = (
        math.cos(half_angle),
        math.sin(half_angle),
        0.0,
        0.0,
    )
    return RebocapFrame((0.0, 0.0, 0.0), tuple(pose), -1, timestamp_s)


class ScriptedSource:
    def __init__(
        self,
        clock: FakeClock,
        frames: Sequence[RebocapFrame],
        *,
        is_open: bool = True,
    ) -> None:
        self.clock = clock
        self.frames = list(frames)
        self.is_open = is_open
        self.valid_callbacks = 0
        self.first_host_s: float | None = None
        self.last_host_s: float | None = None
        self.first_sdk_s: float | None = None
        self.last_sdk_s: float | None = None

    def wait_for_frame(self, *, timeout_s: float = 2.0) -> RebocapFrame:
        if not self.frames:
            self.clock.now_s += timeout_s
            raise RebocapTimeout
        self.clock.now_s += 0.01
        frame = self.frames.pop(0)
        self.valid_callbacks += 1
        if self.first_host_s is None:
            self.first_host_s = self.clock.now_s
            self.first_sdk_s = frame.timestamp_s
        self.last_host_s = self.clock.now_s
        self.last_sdk_s = frame.timestamp_s
        return frame

    def snapshot_stream_stats(self) -> RebocapStreamStats:
        estimated_hz = None
        if (
            self.valid_callbacks >= 2
            and self.first_host_s is not None
            and self.last_host_s is not None
            and self.last_host_s > self.first_host_s
        ):
            estimated_hz = (self.valid_callbacks - 1) / (self.last_host_s - self.first_host_s)
        return RebocapStreamStats(
            valid_callback_count=self.valid_callbacks,
            invalid_callback_count=0,
            first_host_callback_monotonic_s=self.first_host_s,
            last_host_callback_monotonic_s=self.last_host_s,
            first_sdk_timestamp_s=self.first_sdk_s,
            last_sdk_timestamp_s=self.last_sdk_s,
            estimated_callback_hz=estimated_hz,
        )


def _collect(frames: Sequence[RebocapFrame]):
    clock = FakeClock()
    source = ScriptedSource(clock, frames)
    return collect_rebocap_diagnostics(
        source,
        duration_s=0.1,
        poll_interval_s=0.1,
        clock=clock,
    )


def test_diagnostics_reports_connected_without_pose_callbacks() -> None:
    report = _collect([])

    assert report.verdict == "connected_no_pose"
    assert report.frames == 0
    assert report.sampled_frames == 0
    assert report.fps == 0.0
    assert report.max_bone_name is None


def test_diagnostics_distinguishes_a_cached_pose_from_new_callbacks() -> None:
    clock = FakeClock()

    class CachedFrameSource:
        is_open = True

        def __init__(self) -> None:
            self.pending_frame = _identity_frame(1.0)

        def wait_for_frame(self, *, timeout_s: float = 2.0) -> RebocapFrame:
            if self.pending_frame is not None:
                frame = self.pending_frame
                self.pending_frame = None
                return frame
            clock.now_s += timeout_s
            raise RebocapTimeout

        def snapshot_stream_stats(self) -> RebocapStreamStats:
            return RebocapStreamStats(
                valid_callback_count=1,
                invalid_callback_count=0,
                first_host_callback_monotonic_s=-0.01,
                last_host_callback_monotonic_s=-0.01,
                first_sdk_timestamp_s=1.0,
                last_sdk_timestamp_s=1.0,
                estimated_callback_hz=None,
            )

    report = collect_rebocap_diagnostics(
        CachedFrameSource(),
        duration_s=0.1,
        poll_interval_s=0.1,
        clock=clock,
    )

    assert report.verdict == "pose_stream_stalled"
    assert report.frames == 0
    assert report.sampled_frames == 1
    assert report.fps == 0.0


def test_diagnostics_reports_a_static_pose_stream() -> None:
    report = _collect([_identity_frame(1.0), _identity_frame(1.01)])

    assert report.verdict == "pose_stream_static"
    assert report.frames == 2
    assert report.sampled_frames == 2
    assert report.fps == pytest.approx(20.0)
    assert report.max_bone_angular_change_deg == pytest.approx(0.0)
    assert report.max_bone_name is None


def test_diagnostics_reports_motion_and_the_bone_with_the_largest_change() -> None:
    report = _collect(
        [
            _identity_frame(1.0),
            _frame_with_bone_rotation(1.01, bone_name="L_Wrist", angle_deg=0.5),
            _frame_with_bone_rotation(1.02, bone_name="R_Wrist", angle_deg=27.0),
        ]
    )

    assert report.verdict == "pose_stream_motion"
    assert report.frames == 3
    assert report.max_bone_angular_change_deg == pytest.approx(27.0)
    assert report.max_bone_name == "R_Wrist"


def test_diagnostics_requires_an_already_open_source() -> None:
    clock = FakeClock()
    source = ScriptedSource(clock, [], is_open=False)

    with pytest.raises(RebocapConnectionError, match="尚未连接"):
        collect_rebocap_diagnostics(source, duration_s=1.0, clock=clock)
