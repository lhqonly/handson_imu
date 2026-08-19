"""Drive the existing two-segment MuJoCo arm from ReboCap skeleton frames."""

from __future__ import annotations

import math
import sys
import time
from pathlib import Path

from .calibration import ZeroPoseCalibration
from .mujoco_app import DEFAULT_MODEL_PATH, apply_imu_orientations, load_arm_model
from .rebocap_source import (
    DEFAULT_REBOCAP_PORT,
    DEFAULT_REBOCAP_SDK_PATH,
    ArmSide,
    CoordinateName,
    RebocapSource,
    RebocapTimeout,
)


def run_rebocap_live_viewer(
    *,
    port: int = DEFAULT_REBOCAP_PORT,
    sdk_path: str | Path = DEFAULT_REBOCAP_SDK_PATH,
    side: ArmSide = "right",
    coordinate: CoordinateName = "blender",
    frame_timeout_s: float = 1.0,
    calibration_delay_s: float = 3.0,
    duration_s: float | None = None,
    model_path: str | Path = DEFAULT_MODEL_PATH,
) -> None:
    """Capture an arm zero pose, then render the newest ReboCap frame."""

    if side not in ("left", "right"):
        raise ValueError("side must be 'left' or 'right'")
    if coordinate != "blender":
        raise ValueError(
            "live MuJoCo mode currently requires BlenderCoordinate; "
            "other coordinate spaces need an explicit basis transform"
        )
    if not math.isfinite(frame_timeout_s) or frame_timeout_s <= 0.0:
        raise ValueError("frame_timeout_s must be finite and greater than zero")
    if not math.isfinite(calibration_delay_s) or calibration_delay_s < 0.0:
        raise ValueError("calibration_delay_s must be finite and non-negative")
    if duration_s is not None and (not math.isfinite(duration_s) or duration_s < 0.0):
        raise ValueError("duration_s must be non-negative, finite, or None")

    import mujoco.viewer

    model, data = load_arm_model(model_path)
    source = RebocapSource(
        port=port,
        coordinate=coordinate,
        sdk_path=sdk_path,
    )

    with source:
        print(
            f"已连接 ReboCap websocket :{port}，使用 {coordinate} 全局四元数。"
            "请确认上位机已完成动作校准。"
        )
        print(f"请将{('左' if side == 'left' else '右')}臂伸直、自然下垂并保持静止……")
        if calibration_delay_s > 0.0:
            time.sleep(calibration_delay_s)

        reference_frame = source.wait_for_frame(timeout_s=frame_timeout_s)
        upper_reference, forearm_reference = reference_frame.arm_orientations(side)
        calibration = ZeroPoseCalibration.capture(upper_reference, forearm_reference)
        print("手臂零位已采集。关闭 MuJoCo 窗口或按 Ctrl+C 结束。")

        started_at = time.perf_counter()
        consecutive_timeouts = 0
        with mujoco.viewer.launch_passive(
            model,
            data,
            show_left_ui=False,
            show_right_ui=False,
        ) as viewer:
            with viewer.lock():
                viewer.cam.lookat[:] = [0.0, 0.0, 1.08]
                viewer.cam.distance = 1.45
                viewer.cam.azimuth = 135.0
                viewer.cam.elevation = -12.0

            while viewer.is_running():
                elapsed_s = time.perf_counter() - started_at
                if duration_s is not None and elapsed_s >= duration_s:
                    break

                try:
                    frame = source.wait_for_frame(timeout_s=frame_timeout_s)
                except RebocapTimeout as error:
                    consecutive_timeouts += 1
                    print(
                        f"ReboCap 等待姿态帧超时（{consecutive_timeouts}/10）：{error}",
                        file=sys.stderr,
                    )
                    if consecutive_timeouts >= 10:
                        raise RebocapTimeout("连续 10 次未收到 ReboCap 姿态帧，停止实时显示") from error
                    continue

                upper_raw, forearm_raw = frame.arm_orientations(side)
                pair = calibration.apply(upper_raw, forearm_raw)
                with viewer.lock():
                    apply_imu_orientations(
                        model,
                        data,
                        pair.upper_world_wxyz,
                        pair.forearm_world_wxyz,
                    )
                viewer.sync()
                consecutive_timeouts = 0


__all__ = ["run_rebocap_live_viewer"]
