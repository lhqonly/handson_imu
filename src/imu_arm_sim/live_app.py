"""Real-time WT901C-485 source driving the passive MuJoCo viewer."""

from __future__ import annotations

import math
import sys
import time
from pathlib import Path

from .calibration import ZeroPoseCalibration
from .modbus import ModbusError
from .mujoco_app import DEFAULT_MODEL_PATH, apply_imu_orientations, load_arm_model
from .serial_source import OrientationSample, WT901C485Source


def _quaternion_pair(
    samples: tuple[OrientationSample, ...],
    upper_address: int,
    forearm_address: int,
) -> tuple[tuple[float, float, float, float], tuple[float, float, float, float]]:
    by_address = {sample.address: sample for sample in samples}
    missing = [
        address
        for address in (upper_address, forearm_address)
        if address not in by_address
    ]
    if missing:
        formatted = ", ".join(f"0x{address:02X}" for address in missing)
        raise RuntimeError(f"本次轮询缺少设备：{formatted}")

    upper = by_address[upper_address].quaternion
    forearm = by_address[forearm_address].quaternion
    if upper is None or forearm is None:
        raise RuntimeError("实时 MuJoCo 模式要求读取 WT901C 四元数寄存器")
    return upper, forearm


def run_live_viewer(
    *,
    port: str,
    baudrate: int = 9600,
    upper_address: int = 0x50,
    forearm_address: int = 0x51,
    poll_hz: float = 20.0,
    timeout_s: float = 0.1,
    calibration_delay_s: float = 3.0,
    duration_s: float | None = None,
    model_path: str | Path = DEFAULT_MODEL_PATH,
) -> None:
    """Capture a straight-arm zero pose, then display live paired IMU data."""

    if not math.isfinite(poll_hz) or poll_hz <= 0.0:
        raise ValueError("poll_hz must be finite and greater than zero")
    if upper_address == forearm_address:
        raise ValueError("upper and forearm Modbus addresses must be different")
    if duration_s is not None and (not math.isfinite(duration_s) or duration_s < 0.0):
        raise ValueError("duration_s must be non-negative, finite, or None")

    import mujoco.viewer

    model, data = load_arm_model(model_path)
    period_s = 1.0 / poll_hz

    with WT901C485Source(
        port,
        baudrate=baudrate,
        addresses=(upper_address, forearm_address),
        mode="quaternion",
        timeout=timeout_s,
    ) as source:
        print("请伸直手臂自然下垂并保持静止，准备采集零位……")
        if calibration_delay_s > 0.0:
            time.sleep(calibration_delay_s)
        upper_reference, forearm_reference = _quaternion_pair(
            source.poll_once(), upper_address, forearm_address
        )
        calibration = ZeroPoseCalibration.capture(
            upper_reference,
            forearm_reference,
        )
        print("零位已采集。关闭 MuJoCo 窗口或按 Ctrl+C 结束。")

        started_at = time.perf_counter()
        next_poll_at = started_at
        consecutive_errors = 0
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
                now = time.perf_counter()
                elapsed_s = now - started_at
                if duration_s is not None and elapsed_s >= duration_s:
                    break

                try:
                    upper_raw, forearm_raw = _quaternion_pair(
                        source.poll_once(), upper_address, forearm_address
                    )
                    pair = calibration.apply(upper_raw, forearm_raw)
                    with viewer.lock():
                        apply_imu_orientations(
                            model,
                            data,
                            pair.upper_world_wxyz,
                            pair.forearm_world_wxyz,
                        )
                    viewer.sync()
                    consecutive_errors = 0
                except ModbusError as error:
                    consecutive_errors += 1
                    print(f"485 轮询失败（{consecutive_errors}）：{error}", file=sys.stderr)
                    if consecutive_errors >= 10:
                        raise RuntimeError("连续 10 次 485 轮询失败，停止实时显示") from error

                next_poll_at += period_s
                remaining_s = next_poll_at - time.perf_counter()
                if remaining_s > 0.0:
                    time.sleep(remaining_s)
                else:
                    next_poll_at = time.perf_counter()
