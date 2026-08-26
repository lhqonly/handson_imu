from __future__ import annotations

from dataclasses import FrozenInstanceError

import pytest

from imu_arm_sim.rebocap_tracker import (
    MOCK_HAND_TRACKER_IDS,
    TRACKER_SLOTS,
    tracker_slot_evidence,
)


def test_sdk_evidence_does_not_infer_physical_trackers_from_pose24() -> None:
    evidence = tracker_slot_evidence("sdk")

    assert tuple(item.slot for item in evidence) == TRACKER_SLOTS
    assert len(evidence) == 15
    assert {item.status_zh for item in evidence} == {"SDK 未提供"}
    assert not any(item.highlighted for item in evidence)


def test_mock_evidence_only_highlights_the_injected_hand_trackers() -> None:
    evidence = tracker_slot_evidence("mock")

    highlighted_ids = tuple(item.slot.tracker_id for item in evidence if item.highlighted)
    assert highlighted_ids == MOCK_HAND_TRACKER_IDS == (13, 14)
    assert all(
        item.status_zh
        == ("模拟注入" if item.slot.tracker_id in MOCK_HAND_TRACKER_IDS else "未注入")
        for item in evidence
    )


def test_tracker_slot_evidence_is_immutable_and_rejects_unknown_source() -> None:
    evidence = tracker_slot_evidence("sdk")

    assert isinstance(evidence, tuple)
    with pytest.raises(FrozenInstanceError):
        evidence[0].status_zh = "已配置"  # type: ignore[misc]
    with pytest.raises(ValueError, match="仅支持 'mock' 或 'sdk'"):
        tracker_slot_evidence("manual")
