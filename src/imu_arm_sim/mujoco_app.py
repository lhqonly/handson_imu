"""MuJoCo application and headless harness for the virtual two-IMU arm."""

from __future__ import annotations

import argparse
import math
import time
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np
from numpy.typing import ArrayLike, NDArray

from .kinematics import JointOrientations, joint_orientations_from_imus
from .synthetic import synthetic_imu_sample

DEFAULT_MODEL_PATH = Path(__file__).resolve().parents[2] / "models" / "arm.xml"


@dataclass(frozen=True, slots=True)
class HeadlessFrame:
    """Observable output from one viewer-free kinematic update."""

    timestamp_s: float
    shoulder_wxyz: NDArray[np.float64]
    elbow_wxyz: NDArray[np.float64]
    upper_world_wxyz: NDArray[np.float64]
    forearm_world_wxyz: NDArray[np.float64]
    wrist_xyz: NDArray[np.float64]


def load_arm_model(
    model_path: str | Path = DEFAULT_MODEL_PATH,
) -> tuple[mujoco.MjModel, mujoco.MjData]:
    """Compile the arm MJCF and create its mutable simulation data."""

    path = Path(model_path).expanduser().resolve()
    if not path.is_file():
        raise FileNotFoundError(f"MuJoCo arm model does not exist: {path}")
    model = mujoco.MjModel.from_xml_path(str(path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return model, data


def apply_imu_orientations(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    upper_world_wxyz: ArrayLike,
    forearm_world_wxyz: ArrayLike,
) -> JointOrientations:
    """Write one coherent IMU pair to qpos and refresh derived MuJoCo state."""

    joints = joint_orientations_from_imus(
        upper_world_wxyz,
        forearm_world_wxyz,
    )
    shoulder_qpos = data.joint("shoulder").qpos
    elbow_qpos = data.joint("elbow").qpos
    if shoulder_qpos.shape != (4,) or elbow_qpos.shape != (4,):
        raise ValueError("arm model must define shoulder and elbow as ball joints")

    shoulder_qpos[:] = joints.shoulder_wxyz
    elbow_qpos[:] = joints.elbow_wxyz
    data.qvel[:] = 0.0
    mujoco.mj_normalizeQuat(model, data.qpos)
    mujoco.mj_forward(model, data)
    return joints


def _frame_from_data(
    timestamp_s: float,
    model: mujoco.MjModel,
    data: mujoco.MjData,
) -> HeadlessFrame:
    del model  # Kept in the signature to make the model/data pairing explicit.
    return HeadlessFrame(
        timestamp_s=float(timestamp_s),
        shoulder_wxyz=data.joint("shoulder").qpos.copy(),
        elbow_wxyz=data.joint("elbow").qpos.copy(),
        upper_world_wxyz=data.body("upper_arm").xquat.copy(),
        forearm_world_wxyz=data.body("forearm").xquat.copy(),
        wrist_xyz=data.site("wrist").xpos.copy(),
    )


def headless_snapshot(
    timestamp_s: float,
    *,
    model_path: str | Path = DEFAULT_MODEL_PATH,
) -> HeadlessFrame:
    """Evaluate one virtual IMU frame without creating an OpenGL window."""

    model, data = load_arm_model(model_path)
    sample = synthetic_imu_sample(timestamp_s)
    apply_imu_orientations(
        model,
        data,
        sample.upper_world_wxyz,
        sample.forearm_world_wxyz,
    )
    return _frame_from_data(timestamp_s, model, data)


def run_headless(
    *,
    duration_s: float = 1.0,
    sample_hz: float = 60.0,
    model_path: str | Path = DEFAULT_MODEL_PATH,
) -> tuple[HeadlessFrame, ...]:
    """Evaluate a complete virtual sequence without sleeping or rendering."""

    if not math.isfinite(duration_s) or duration_s < 0.0:
        raise ValueError("duration_s must be finite and non-negative")
    if not math.isfinite(sample_hz) or sample_hz <= 0.0:
        raise ValueError("sample_hz must be finite and greater than zero")

    model, data = load_arm_model(model_path)
    step_count = math.floor(duration_s * sample_hz + 1e-12)
    timestamps = [index / sample_hz for index in range(step_count + 1)]
    if math.isclose(timestamps[-1], duration_s, rel_tol=0.0, abs_tol=1e-12):
        timestamps[-1] = float(duration_s)
    else:
        timestamps.append(float(duration_s))

    frames: list[HeadlessFrame] = []
    for timestamp_s in timestamps:
        sample = synthetic_imu_sample(timestamp_s)
        apply_imu_orientations(
            model,
            data,
            sample.upper_world_wxyz,
            sample.forearm_world_wxyz,
        )
        frames.append(_frame_from_data(timestamp_s, model, data))
    return tuple(frames)


def run_viewer(
    *,
    duration_s: float | None = None,
    render_hz: float = 60.0,
    model_path: str | Path = DEFAULT_MODEL_PATH,
) -> None:
    """Display virtual IMU motion in MuJoCo's non-blocking passive viewer."""

    if duration_s is not None and (not math.isfinite(duration_s) or duration_s < 0.0):
        raise ValueError("duration_s must be finite and non-negative, or None")
    if not math.isfinite(render_hz) or render_hz <= 0.0:
        raise ValueError("render_hz must be finite and greater than zero")

    # Importing the GUI module lazily keeps headless callers independent of a
    # windowing context.
    import mujoco.viewer

    model, data = load_arm_model(model_path)
    frame_period_s = 1.0 / render_hz
    started_at = time.perf_counter()
    next_frame_at = started_at

    with mujoco.viewer.launch_passive(
        model,
        data,
        show_left_ui=False,
        show_right_ui=False,
    ) as viewer:
        while viewer.is_running():
            now = time.perf_counter()
            elapsed_s = now - started_at
            if duration_s is not None and elapsed_s > duration_s:
                break

            sample = synthetic_imu_sample(elapsed_s)
            # launch_passive owns a GUI thread.  Keep the qpos write and
            # mj_forward coherent under its mutex, then call sync outside the
            # lock because sync acquires that mutex internally.
            with viewer.lock():
                apply_imu_orientations(
                    model,
                    data,
                    sample.upper_world_wxyz,
                    sample.forearm_world_wxyz,
                )
            viewer.sync()

            next_frame_at += frame_period_s
            sleep_s = next_frame_at - time.perf_counter()
            if sleep_s > 0.0:
                time.sleep(sleep_s)
            else:
                next_frame_at = time.perf_counter()


def _argument_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true", help="run without a viewer")
    parser.add_argument("--duration", type=float, default=None, help="duration in seconds")
    parser.add_argument("--hz", type=float, default=60.0, help="render/sample rate")
    parser.add_argument("--model", type=Path, default=DEFAULT_MODEL_PATH)
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    """Command-line entry point for manual viewer and headless smoke tests."""

    args = _argument_parser().parse_args(argv)
    if args.headless:
        duration_s = 1.0 if args.duration is None else args.duration
        frames = run_headless(
            duration_s=duration_s,
            sample_hz=args.hz,
            model_path=args.model,
        )
        last = frames[-1]
        print(f"frames={len(frames)} wrist_xyz={np.array2string(last.wrist_xyz, precision=4)}")
        return 0

    run_viewer(duration_s=args.duration, render_hz=args.hz, model_path=args.model)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
