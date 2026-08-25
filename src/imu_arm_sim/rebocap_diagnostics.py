"""Bounded diagnostics for an already-open ReboCap pose stream."""

from __future__ import annotations

import math
import time
from collections.abc import Callable
from dataclasses import dataclass
from typing import Literal, Protocol

from .rebocap_source import (
    REBOCAP_JOINT_NAMES,
    QuaternionTuple,
    RebocapConnectionError,
    RebocapFrame,
    RebocapFrameError,
    RebocapStreamStats,
    RebocapTimeout,
)

type RebocapDiagnosticVerdict = Literal[
    "connected_no_pose",
    "pose_stream_stalled",
    "pose_stream_static",
    "pose_stream_motion",
]


class _OpenRebocapSource(Protocol):
    @property
    def is_open(self) -> bool: ...

    def wait_for_frame(self, *, timeout_s: float = 2.0) -> RebocapFrame: ...

    def snapshot_stream_stats(self) -> RebocapStreamStats: ...


@dataclass(frozen=True, slots=True)
class RebocapDiagnosticReport:
    """Result of observing one bounded interval of an open SDK source.

    ``frames`` counts validated native callbacks during the interval.  Because
    :class:`~imu_arm_sim.rebocap_source.RebocapSource` intentionally coalesces
    queued callbacks, ``sampled_frames`` can be lower.  It can also be one when
    ``frames`` is zero if a pose cached before the interval was still pending;
    that case is reported as ``pose_stream_stalled``.  Angular change is the
    largest quaternion distance from the first sampled pose.
    """

    verdict: RebocapDiagnosticVerdict
    duration_s: float
    frames: int
    sampled_frames: int
    invalid_callbacks: int
    fps: float
    max_bone_angular_change_deg: float
    max_bone_name: str | None
    stream_stats: RebocapStreamStats


def _quaternion_angular_distance_deg(
    first: QuaternionTuple,
    second: QuaternionTuple,
) -> float:
    # q and -q encode the same rotation, hence abs(dot).
    dot = abs(math.fsum(a * b for a, b in zip(first, second, strict=True)))
    return math.degrees(2.0 * math.acos(min(1.0, max(-1.0, dot))))


def collect_rebocap_diagnostics(
    source: _OpenRebocapSource,
    *,
    duration_s: float,
    motion_threshold_deg: float = 1.0,
    poll_interval_s: float = 0.1,
    clock: Callable[[], float] = time.monotonic,
) -> RebocapDiagnosticReport:
    """Observe an already-open source and classify pose availability/motion.

    Connection and disconnection failures are deliberately propagated: the
    four report verdicts describe a websocket that remained connected for the
    requested observation interval.
    """

    if not math.isfinite(duration_s) or duration_s <= 0.0:
        raise ValueError("duration_s must be finite and positive")
    if not math.isfinite(motion_threshold_deg) or motion_threshold_deg <= 0.0:
        raise ValueError("motion_threshold_deg must be finite and positive")
    if not math.isfinite(poll_interval_s) or poll_interval_s <= 0.0:
        raise ValueError("poll_interval_s must be finite and positive")
    if not source.is_open:
        raise RebocapConnectionError("ReboCap source 尚未连接")

    before = source.snapshot_stream_stats()
    started_at = clock()
    deadline = started_at + duration_s
    sampled_frames = 0
    reference_pose: tuple[QuaternionTuple, ...] | None = None
    max_change_deg = 0.0
    max_bone_name: str | None = None

    while True:
        remaining_s = deadline - clock()
        if remaining_s <= 0.0:
            break
        try:
            frame = source.wait_for_frame(
                timeout_s=min(poll_interval_s, remaining_s),
            )
        except (RebocapTimeout, RebocapFrameError):
            continue

        sampled_frames += 1
        if reference_pose is None:
            reference_pose = frame.pose24_wxyz
            continue

        for bone_name, reference, current in zip(
            REBOCAP_JOINT_NAMES,
            reference_pose,
            frame.pose24_wxyz,
            strict=True,
        ):
            change_deg = _quaternion_angular_distance_deg(reference, current)
            if change_deg > max_change_deg:
                max_change_deg = change_deg
                max_bone_name = bone_name

    finished_at = clock()
    elapsed_s = max(0.0, finished_at - started_at)
    after = source.snapshot_stream_stats()
    frames = max(0, after.valid_callback_count - before.valid_callback_count)
    invalid_callbacks = max(
        0,
        after.invalid_callback_count - before.invalid_callback_count,
    )
    fps = frames / elapsed_s if elapsed_s > 0.0 else 0.0

    if frames == 0 and sampled_frames == 0:
        verdict: RebocapDiagnosticVerdict = "connected_no_pose"
    elif frames == 0:
        verdict = "pose_stream_stalled"
    elif max_change_deg >= motion_threshold_deg:
        verdict = "pose_stream_motion"
    else:
        verdict = "pose_stream_static"

    return RebocapDiagnosticReport(
        verdict=verdict,
        duration_s=elapsed_s,
        frames=frames,
        sampled_frames=sampled_frames,
        invalid_callbacks=invalid_callbacks,
        fps=fps,
        max_bone_angular_change_deg=max_change_deg,
        max_bone_name=max_bone_name,
        stream_stats=after,
    )


__all__ = [
    "RebocapDiagnosticReport",
    "RebocapDiagnosticVerdict",
    "collect_rebocap_diagnostics",
]
