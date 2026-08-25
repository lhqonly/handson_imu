from __future__ import annotations

import math

import mujoco
import numpy as np
import pytest

from imu_arm_sim.rebocap_skeleton import (
    DEFAULT_REBOCAP_MODEL_PATH,
    REBOCAP_REST_OFFSETS_M,
    REBOCAP_TRACKER_BONE_INDICES,
    apply_rebocap_frame,
    compute_rebocap_skeleton,
    load_rebocap_model,
)
from imu_arm_sim.rebocap_source import RebocapFrame


def _frame(
    rotations: dict[int, tuple[float, float, float, float]] | None = None,
    *,
    root: tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> RebocapFrame:
    pose = [(1.0, 0.0, 0.0, 0.0)] * 24
    for index, quaternion in (rotations or {}).items():
        pose[index] = quaternion
    return RebocapFrame(
        root_position_m=root,
        pose24_wxyz=tuple(pose),
        static_index=-1,
        timestamp_s=0.0,
    )


def _mocap_id(model: mujoco.MjModel, body_name: str) -> int:
    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body_name)
    return int(model.body_mocapid[body_id])


def test_identity_pose_is_a_grounded_t_pose() -> None:
    pose = compute_rebocap_skeleton(_frame(root=(0.0, 0.0, 0.95)))

    assert pose.joint_positions_m[0] == pytest.approx((0.0, 0.0, 0.95))
    assert pose.joint_positions_m[18] == pytest.approx((0.54, 0.0, 1.44))
    assert pose.joint_positions_m[19] == pytest.approx((-0.54, 0.0, 1.44))
    assert min(position[2] for position in pose.joint_positions_m) == pytest.approx(0.0)


def test_real_sdk_pelvis_translation_is_not_given_an_implicit_height_offset() -> None:
    pose = compute_rebocap_skeleton(_frame(root=(1.2, -0.4, 0.88)))

    assert pose.joint_positions_m[0] == pytest.approx((1.2, -0.4, 0.88))


def test_parent_global_rotation_moves_child_position() -> None:
    half_sqrt = math.sqrt(0.5)
    pose = compute_rebocap_skeleton(_frame({16: (half_sqrt, 0.0, 0.0, half_sqrt)}))

    shoulder = np.asarray(pose.joint_positions_m[16])
    elbow = np.asarray(pose.joint_positions_m[18])
    assert elbow - shoulder == pytest.approx((0.0, 0.30, 0.0))
    # Wrist position uses the forearm's own global orientation, not a second
    # multiplication by the shoulder rotation.
    assert np.asarray(pose.joint_positions_m[20]) - elbow == pytest.approx((0.27, 0.0, 0.0))


def test_model_defines_all_bone_and_tracker_mocap_bodies() -> None:
    model, data = load_rebocap_model()

    assert DEFAULT_REBOCAP_MODEL_PATH.is_file()
    assert model.nmocap == 24 + 15
    assert data.mocap_pos.shape == (39, 3)
    assert model.vis.global_.offwidth >= 960
    assert model.vis.global_.offheight >= 540
    for bone_index in range(24):
        assert _mocap_id(model, f"rebocap_bone_{bone_index:02d}") >= 0
    for tracker_id in range(15):
        assert _mocap_id(model, f"rebocap_tracker_{tracker_id:02d}") >= 0


def test_hand_trackers_use_wrist_rotations_directly() -> None:
    half_sqrt = math.sqrt(0.5)
    left_wrist = (half_sqrt, 0.0, 0.0, half_sqrt)
    right_wrist = (half_sqrt, half_sqrt, 0.0, 0.0)
    model, data = load_rebocap_model()

    pose = apply_rebocap_frame(
        model,
        data,
        _frame({20: left_wrist, 21: right_wrist}),
        active_tracker_ids={13, 14},
    )

    assert REBOCAP_TRACKER_BONE_INDICES[13:15] == (20, 21)
    for tracker_id, expected in ((13, left_wrist), (14, right_wrist)):
        tracker_mocap_id = _mocap_id(model, f"rebocap_tracker_{tracker_id:02d}")
        assert data.mocap_quat[tracker_mocap_id] == pytest.approx(expected)
        geom_id = mujoco.mj_name2id(
            model,
            mujoco.mjtObj.mjOBJ_GEOM,
            f"rebocap_tracker_geom_{tracker_id:02d}",
        )
        assert model.geom_rgba[geom_id, 3] == pytest.approx(0.96)

    left_tracker_id = _mocap_id(model, "rebocap_tracker_13")
    left_wrist_position = np.asarray(pose.joint_positions_m[20])
    # The left wrist's +X link is rotated to +Y by its own quaternion.
    assert data.mocap_pos[left_tracker_id] - left_wrist_position == pytest.approx((0.0, 0.08, 0.0))

    inactive_geom_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "rebocap_tracker_geom_00")
    assert model.geom_rgba[inactive_geom_id, 3] == pytest.approx(0.22)


def test_foot_tracker_slots_map_to_ankle_bones() -> None:
    assert REBOCAP_TRACKER_BONE_INDICES[5:7] == (7, 8)
    assert REBOCAP_REST_OFFSETS_M[10] == (0.0, 0.03, -0.07)


@pytest.mark.parametrize(
    ("tracker_ids", "error_type"),
    [({-1}, ValueError), ({15}, ValueError), ({True}, TypeError), ({1.5}, TypeError)],
)
def test_apply_rejects_invalid_active_tracker_ids(
    tracker_ids: set[object], error_type: type[Exception]
) -> None:
    model, data = load_rebocap_model()

    with pytest.raises(error_type, match="tracker ID"):
        apply_rebocap_frame(
            model,
            data,
            _frame(),
            active_tracker_ids=tracker_ids,  # type: ignore[arg-type]
        )
