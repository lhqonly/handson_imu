"""ReboCap's fixed 15-sensor suit layout mapped onto ``pose24`` bones."""

from __future__ import annotations

from dataclasses import dataclass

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

HAND_TRACKER_IDS = (13, 14)


__all__ = ["HAND_TRACKER_IDS", "TRACKER_SLOTS", "TrackerSlot"]
