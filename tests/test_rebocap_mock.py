from __future__ import annotations

import math
import threading
from concurrent.futures import ThreadPoolExecutor

import pytest

from imu_arm_sim.rebocap_mock import TwoHandMockSource, two_hand_mock_frame
from imu_arm_sim.rebocap_source import (
    REBOCAP_JOINT_NAMES,
    RebocapConnectionError,
    RebocapTimeout,
)
from imu_arm_sim.rebocap_tracker import MOCK_HAND_TRACKER_IDS, TRACKER_SLOTS


def test_tracker_slots_cover_the_fixed_suit_ids_and_pose_bones() -> None:
    expected = (
        (0, "腰部", 0, "Pelvis"),
        (1, "左大腿", 1, "L_Hip"),
        (2, "右大腿", 2, "R_Hip"),
        (3, "左小腿", 4, "L_Knee"),
        (4, "右小腿", 5, "R_Knee"),
        (5, "左脚", 7, "L_Ankle"),
        (6, "右脚", 8, "R_Ankle"),
        (7, "胸部", 9, "Spine3"),
        (8, "头部", 15, "Head"),
        (9, "左上臂", 16, "L_Shoulder"),
        (10, "右上臂", 17, "R_Shoulder"),
        (11, "左下臂", 18, "L_Elbow"),
        (12, "右下臂", 19, "R_Elbow"),
        (13, "左手", 20, "L_Wrist"),
        (14, "右手", 21, "R_Wrist"),
    )

    assert (
        tuple(
            (slot.tracker_id, slot.name_zh, slot.pose_joint_index, slot.pose_joint_name)
            for slot in TRACKER_SLOTS
        )
        == expected
    )
    assert MOCK_HAND_TRACKER_IDS == (13, 14)


def test_two_hand_mock_frame_moves_only_wrist_and_hand_bones() -> None:
    frame = two_hand_mock_frame(0.625)
    identity = (1.0, 0.0, 0.0, 0.0)
    moving_indices = {
        index for index, quaternion in enumerate(frame.pose24_wxyz) if quaternion != identity
    }

    assert len(frame.pose24_wxyz) == len(REBOCAP_JOINT_NAMES) == 24
    assert moving_indices == {20, 21, 22, 23}
    assert frame.root_position_m == (0.0, 0.0, 0.95)
    assert frame.static_index == -1
    assert frame.timestamp_s == 0.625
    assert frame.pose24_wxyz[20][0] == frame.pose24_wxyz[21][0]
    assert frame.pose24_wxyz[20][2] == -frame.pose24_wxyz[21][2]
    assert frame.pose24_wxyz[22] == frame.pose24_wxyz[20]
    assert frame.pose24_wxyz[23] == frame.pose24_wxyz[21]
    for quaternion in frame.pose24_wxyz:
        assert math.sqrt(sum(component * component for component in quaternion)) == pytest.approx(
            1.0
        )


def test_two_hand_mock_frame_is_deterministic_and_rejects_bad_time() -> None:
    assert two_hand_mock_frame(1.25) == two_hand_mock_frame(1.25)
    assert two_hand_mock_frame(1.25) != two_hand_mock_frame(1.50)
    for bad_timestamp in (-1.0, float("nan"), float("inf"), True):
        with pytest.raises(ValueError, match="timestamp_s"):
            two_hand_mock_frame(bad_timestamp)


def test_two_hand_mock_source_matches_rebocap_lifecycle_and_timeout_contract() -> None:
    source = TwoHandMockSource(rate_hz=1.0)
    assert source.is_open is False
    with pytest.raises(RebocapConnectionError, match="尚未连接"):
        source.wait_for_frame(timeout_s=0.0)

    assert source.open() is source
    assert source.is_open is True
    assert source.wait_for_frame(timeout_s=0.0).timestamp_s == 0.0
    with pytest.raises(RebocapTimeout, match="0.000"):
        source.wait_for_frame(timeout_s=0.0)
    with pytest.raises(RebocapConnectionError, match="已经连接"):
        source.open()

    source.close()
    assert source.is_open is False
    with pytest.raises(RebocapConnectionError, match="尚未连接"):
        source.wait_for_frame(timeout_s=0.0)


def test_two_hand_mock_source_emits_clocked_frames_and_reopens_cleanly() -> None:
    source = TwoHandMockSource(rate_hz=100.0)
    with source:
        first = source.wait_for_frame(timeout_s=0.0)
        second = source.wait_for_frame(timeout_s=0.2)
        assert first.timestamp_s == 0.0
        assert second.timestamp_s >= 0.01

    with source:
        assert source.wait_for_frame(timeout_s=0.0).timestamp_s == 0.0


def test_waiter_from_closed_mock_session_cannot_consume_a_reopened_session() -> None:
    source = TwoHandMockSource(rate_hz=1.0).open()
    source.wait_for_frame(timeout_s=0.0)
    waiter_entered = threading.Event()
    original_wait = source._condition.wait

    def notifying_wait(timeout: float | None = None) -> bool:
        waiter_entered.set()
        return original_wait(timeout)

    source._condition.wait = notifying_wait  # type: ignore[method-assign]
    with ThreadPoolExecutor(max_workers=1) as executor:
        old_waiter = executor.submit(source.wait_for_frame, timeout_s=1.0)
        assert waiter_entered.wait(timeout=1.0)
        source.close()
        source.open()
        with pytest.raises(RebocapConnectionError, match="会话已关闭或更换"):
            old_waiter.result(timeout=1.0)

    assert source.wait_for_frame(timeout_s=0.0).timestamp_s == 0.0
    source.close()
