"""ReboCap's fixed 15-sensor suit layout mapped onto ``pose24`` bones."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Literal

from .rebocap_source import REBOCAP_JOINT_NAMES


@dataclass(frozen=True, slots=True)
class TrackerSlot:
    """One physical tracker slot and the pose bone primarily driven by it."""

    tracker_id: int
    name_zh: str
    pose_joint_index: int

    @property
    def pose_joint_name(self) -> str:
        return REBOCAP_JOINT_NAMES[self.pose_joint_index]


@dataclass(frozen=True, slots=True)
class TrackerSlotEvidence:
    """What the selected data source can prove about one tracker slot.

    A ``pose24`` frame is a solved skeleton, so it is deliberately not used to
    infer whether a physical tracker is configured.  ``highlighted`` therefore
    only marks slots explicitly injected by the built-in mock source.
    """

    slot: TrackerSlot
    status_zh: str
    highlighted: bool


TRACKER_SLOTS = (
    TrackerSlot(0, "腰部", 0),
    TrackerSlot(1, "左大腿", 1),
    TrackerSlot(2, "右大腿", 2),
    TrackerSlot(3, "左小腿", 4),
    TrackerSlot(4, "右小腿", 5),
    TrackerSlot(5, "左脚", 7),
    TrackerSlot(6, "右脚", 8),
    TrackerSlot(7, "胸部", 9),
    TrackerSlot(8, "头部", 15),
    TrackerSlot(9, "左上臂", 16),
    TrackerSlot(10, "右上臂", 17),
    TrackerSlot(11, "左下臂", 18),
    TrackerSlot(12, "右下臂", 19),
    TrackerSlot(13, "左手", 20),
    TrackerSlot(14, "右手", 21),
)

MOCK_HAND_TRACKER_IDS = (13, 14)


def tracker_slot_evidence(
    source_mode: Literal["mock", "sdk"] | str,
) -> tuple[TrackerSlotEvidence, ...]:
    """Return source-backed tracker-slot evidence for the dashboard.

    The public SDK exposes solved ``pose24`` data but no configured/online
    tracker mask.  Consequently every physical slot is unknown in SDK mode.
    """

    if source_mode == "sdk":
        return tuple(
            TrackerSlotEvidence(slot=slot, status_zh="SDK 未提供", highlighted=False)
            for slot in TRACKER_SLOTS
        )
    if source_mode == "mock":
        return tuple(
            TrackerSlotEvidence(
                slot=slot,
                status_zh=("模拟注入" if slot.tracker_id in MOCK_HAND_TRACKER_IDS else "未注入"),
                highlighted=slot.tracker_id in MOCK_HAND_TRACKER_IDS,
            )
            for slot in TRACKER_SLOTS
        )
    raise ValueError(f"不支持的数据源模式: {source_mode!r}; 仅支持 'mock' 或 'sdk'")


__all__ = [
    "MOCK_HAND_TRACKER_IDS",
    "TRACKER_SLOTS",
    "TrackerSlot",
    "TrackerSlotEvidence",
    "tracker_slot_evidence",
]
