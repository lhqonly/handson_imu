from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

import mujoco

from imu_arm_sim.kinematics import quat_from_axis_angle, quat_multiply
from imu_arm_sim.mujoco_app import (
    DEFAULT_MODEL_PATH,
    apply_imu_orientations,
    headless_snapshot,
    load_arm_model,
    run_headless,
)


def test_model_has_fixed_shoulder_and_two_ball_joints() -> None:
    model, data = load_arm_model()

    assert DEFAULT_MODEL_PATH == ROOT / "models" / "arm.xml"
    assert model.njnt == 2
    assert model.nq == 8
    assert model.nv == 6

    shoulder = model.joint("shoulder")
    elbow = model.joint("elbow")
    assert shoulder.type[0] == mujoco.mjtJoint.mjJNT_BALL
    assert elbow.type[0] == mujoco.mjtJoint.mjJNT_BALL
    assert shoulder.qposadr[0] == 0
    assert elbow.qposadr[0] == 4

    upper_arm = model.body("upper_arm")
    assert upper_arm.parentid[0] == 0
    np.testing.assert_allclose(upper_arm.pos, [0.0, 0.0, 1.4])
    np.testing.assert_allclose(
        data.qpos,
        [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
    )


def test_apply_imu_pose_updates_world_link_orientations() -> None:
    model, data = load_arm_model()
    upper_world = quat_from_axis_angle([0.0, 1.0, 0.0], np.deg2rad(40.0))
    elbow_relative = quat_from_axis_angle([1.0, 0.0, 0.0], np.deg2rad(55.0))
    forearm_world = quat_multiply(upper_world, elbow_relative)

    joints = apply_imu_orientations(model, data, upper_world, forearm_world)

    np.testing.assert_allclose(data.joint("shoulder").qpos, joints.shoulder_wxyz)
    np.testing.assert_allclose(data.joint("elbow").qpos, joints.elbow_wxyz)
    np.testing.assert_allclose(data.body("upper_arm").xquat, upper_world, atol=1e-12)
    np.testing.assert_allclose(data.body("forearm").xquat, forearm_world, atol=1e-12)
    assert np.isfinite(data.site("wrist").xpos).all()


def test_headless_api_produces_finite_frames_without_viewer() -> None:
    snapshot = headless_snapshot(1.0)
    frames = run_headless(duration_s=0.1, sample_hz=20.0)

    assert snapshot.timestamp_s == 1.0
    assert snapshot.wrist_xyz.shape == (3,)
    assert np.isfinite(snapshot.wrist_xyz).all()
    assert len(frames) == 3
    assert frames[0].timestamp_s == 0.0
    assert frames[-1].timestamp_s == 0.1
    assert all(np.isfinite(frame.wrist_xyz).all() for frame in frames)
