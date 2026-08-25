"""Command-line entry points for WT901C and ReboCap MuJoCo visualizers."""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
from collections.abc import Iterator, Sequence
from contextlib import contextmanager
from dataclasses import asdict
from pathlib import Path

from serial.tools import list_ports

from .live_app import run_live_viewer
from .mujoco_app import run_headless, run_viewer
from .rebocap_dashboard import run_rebocap_dashboard
from .rebocap_diagnostics import collect_rebocap_diagnostics
from .rebocap_live_app import run_rebocap_live_viewer
from .rebocap_source import (
    COORDINATE_NAMES,
    DEFAULT_REBOCAP_PORT,
    DEFAULT_REBOCAP_SDK_PATH,
    REBOCAP_JOINT_NAMES,
    RebocapError,
    RebocapSource,
)
from .serial_source import WT901C485Source


def _address(value: str) -> int:
    try:
        parsed = int(value, 0)
    except ValueError as error:
        raise argparse.ArgumentTypeError("地址应为 0x50 这样的十六进制数") from error
    if not 1 <= parsed <= 247:
        raise argparse.ArgumentTypeError("Modbus 地址必须在 1..247")
    return parsed


def _tcp_port(value: str) -> int:
    try:
        parsed = int(value)
    except ValueError as error:
        raise argparse.ArgumentTypeError("websocket 端口必须是整数") from error
    if not 1 <= parsed <= 65535:
        raise argparse.ArgumentTypeError("websocket 端口必须在 1..65535")
    return parsed


def _finite_float(value: str, *, minimum: float, label: str) -> float:
    try:
        parsed = float(value)
    except ValueError as error:
        raise argparse.ArgumentTypeError(f"{label}必须是数字") from error
    if not math.isfinite(parsed) or parsed < minimum:
        qualifier = "大于 0" if minimum > 0.0 else "非负"
        raise argparse.ArgumentTypeError(f"{label}必须是有限的{qualifier}数")
    return parsed


def _non_negative_float(value: str) -> float:
    return _finite_float(value, minimum=0.0, label="时长")


def _positive_float(value: str) -> float:
    return _finite_float(value, minimum=sys.float_info.min, label="超时")


@contextmanager
def _silence_native_console(enabled: bool) -> Iterator[None]:
    """Temporarily silence C/C++ stdout/stderr so JSON mode stays parseable."""

    if not enabled:
        yield
        return
    try:
        stdout_fd = sys.stdout.fileno()
        stderr_fd = sys.stderr.fileno()
    except (AttributeError, OSError):
        # Test capture objects and embedded hosts may not expose file descriptors.
        yield
        return

    sys.stdout.flush()
    sys.stderr.flush()
    saved_stdout = os.dup(stdout_fd)
    saved_stderr = os.dup(stderr_fd)
    null_fd = os.open(os.devnull, os.O_WRONLY)
    try:
        os.dup2(null_fd, stdout_fd)
        os.dup2(null_fd, stderr_fd)
        yield
    finally:
        sys.stdout.flush()
        sys.stderr.flush()
        os.dup2(saved_stdout, stdout_fd)
        os.dup2(saved_stderr, stderr_fd)
        os.close(null_fd)
        os.close(saved_stdout)
        os.close(saved_stderr)


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest="command", required=True)

    demo = subparsers.add_parser("demo", help="运行无需硬件的 MuJoCo 手臂演示")
    demo.add_argument("--duration", type=float, default=None)
    demo.add_argument("--hz", type=float, default=60.0)

    headless = subparsers.add_parser("headless", help="无窗口验证模型和运动学")
    headless.add_argument("--duration", type=float, default=1.0)
    headless.add_argument("--hz", type=float, default=60.0)

    subparsers.add_parser("ports", help="列出 Windows 串口")

    probe = subparsers.add_parser("probe", help="轮询两个 WT901C 并打印一帧")
    _add_serial_arguments(probe)
    probe.add_argument("--mode", choices=("quaternion", "angles"), default="quaternion")

    live = subparsers.add_parser("live", help="用两只 WT901C 实时驱动 MuJoCo")
    _add_serial_arguments(live)
    live.add_argument("--poll-hz", type=float, default=20.0)
    live.add_argument("--calibration-delay", type=float, default=3.0)
    live.add_argument("--duration", type=float, default=None)

    rebocap_probe = subparsers.add_parser(
        "rebocap-probe",
        help="连接 ReboCap 上位机并读取一帧 24 骨骼姿态",
    )
    _add_rebocap_arguments(rebocap_probe)
    rebocap_probe.add_argument("--timeout", type=_non_negative_float, default=5.0)
    rebocap_probe.add_argument(
        "--all-joints",
        action="store_true",
        help="额外打印全部 24 个骨骼四元数",
    )

    rebocap_live = subparsers.add_parser(
        "rebocap-live",
        help="用 ReboCap 左臂或右臂实时驱动现有 MuJoCo 手臂",
    )
    _add_rebocap_arguments(rebocap_live, live_mode=True)
    rebocap_live.add_argument("--frame-timeout", type=_positive_float, default=1.0)
    rebocap_live.add_argument("--calibration-delay", type=_non_negative_float, default=3.0)
    rebocap_live.add_argument("--duration", type=_non_negative_float, default=None)

    rebocap_diagnose = subparsers.add_parser(
        "rebocap-diagnose",
        help="区分 websocket 握手、pose24 帧和真实姿态变化",
    )
    _add_rebocap_connection_arguments(rebocap_diagnose)
    rebocap_diagnose.add_argument("--duration", type=_positive_float, default=5.0)
    rebocap_diagnose.add_argument(
        "--motion-threshold-deg",
        type=_positive_float,
        default=1.0,
        help="判定骨骼发生运动的最小角度（默认 1 度）",
    )
    rebocap_diagnose.add_argument(
        "--json",
        action="store_true",
        help="抑制厂商原生日志并输出便于自动验收的单行 JSON",
    )

    rebocap_dashboard = subparsers.add_parser(
        "rebocap-dashboard",
        help="打开 15 槽位状态面板和嵌入式 MuJoCo 全身预览",
    )
    _add_rebocap_connection_arguments(rebocap_dashboard)
    rebocap_dashboard.add_argument(
        "--source",
        choices=("mock", "sdk"),
        default="mock",
        help="mock 为当前两手模拟；sdk 为 ReboCap 上位机真实 pose24",
    )
    rebocap_dashboard.add_argument("--duration", type=_non_negative_float, default=None)
    rebocap_dashboard.add_argument(
        "--no-auto-connect",
        action="store_true",
        help="只打开界面，不自动启动所选数据源",
    )
    return parser


def _add_serial_arguments(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--port", required=True, help="RainbowLink RS485 对应 COM 口")
    parser.add_argument("--baud", type=int, default=9600)
    parser.add_argument("--upper-address", type=_address, default=0x50)
    parser.add_argument("--forearm-address", type=_address, default=0x51)
    parser.add_argument("--timeout", type=float, default=0.1)


def _add_rebocap_arguments(
    parser: argparse.ArgumentParser,
    *,
    live_mode: bool = False,
) -> None:
    _add_rebocap_connection_arguments(parser)
    parser.add_argument(
        "--coordinate",
        choices=("blender",) if live_mode else COORDINATE_NAMES,
        default="blender",
        help=(
            "实时 MuJoCo 当前只允许已设计为右手、Z 轴向上的 blender"
            if live_mode
            else "SDK 输出坐标空间；probe 可用于检查所有官方坐标选项"
        ),
    )
    parser.add_argument("--side", choices=("left", "right"), default="right")


def _add_rebocap_connection_arguments(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        "--port",
        type=_tcp_port,
        default=DEFAULT_REBOCAP_PORT,
        help="ReboCap 上位机 websocket 广播端口（默认 7690）",
    )
    parser.add_argument(
        "--sdk-path",
        type=Path,
        default=DEFAULT_REBOCAP_SDK_PATH,
        help="解压后的 rebocap_python_sdk_v2 目录",
    )


def main(argv: Sequence[str] | None = None) -> int:
    args = _parser().parse_args(argv)

    if args.command == "demo":
        run_viewer(duration_s=args.duration, render_hz=args.hz)
        return 0

    if args.command == "headless":
        frames = run_headless(duration_s=args.duration, sample_hz=args.hz)
        last = frames[-1]
        print(f"frames={len(frames)} wrist_xyz={last.wrist_xyz.round(4).tolist()}")
        return 0

    if args.command == "ports":
        ports = list(list_ports.comports())
        if not ports:
            print("未发现串口。请连接 RainbowLink，必要时安装 DFRobot 驱动。")
            return 1
        for port in ports:
            print(f"{port.device}\t{port.description}\t{port.hwid}")
        return 0

    if args.command == "probe":
        with WT901C485Source(
            args.port,
            baudrate=args.baud,
            addresses=(args.upper_address, args.forearm_address),
            mode=args.mode,
            timeout=args.timeout,
        ) as source:
            for sample in source.poll_once():
                print(sample)
        return 0

    if args.command == "live":
        run_live_viewer(
            port=args.port,
            baudrate=args.baud,
            upper_address=args.upper_address,
            forearm_address=args.forearm_address,
            poll_hz=args.poll_hz,
            timeout_s=args.timeout,
            calibration_delay_s=args.calibration_delay,
            duration_s=args.duration,
        )
        return 0

    if args.command == "rebocap-probe":
        try:
            with RebocapSource(
                port=args.port,
                coordinate=args.coordinate,
                sdk_path=args.sdk_path,
            ) as source:
                frame = source.wait_for_frame(timeout_s=args.timeout)
        except RebocapError as error:
            print(f"ReboCap 接入失败：{error}", file=sys.stderr)
            return 1

        upper, forearm = frame.arm_orientations(args.side)
        print(
            f"timestamp_s={frame.timestamp_s:.3f} "
            f"root_xyz_m={[round(value, 4) for value in frame.root_position_m]} "
            f"foot_contact={frame.foot_contact} static_index={frame.static_index}"
        )
        print(f"{args.side}_upper_wxyz={[round(value, 6) for value in upper]}")
        print(f"{args.side}_forearm_wxyz={[round(value, 6) for value in forearm]}")
        if args.all_joints:
            for name, quaternion in zip(REBOCAP_JOINT_NAMES, frame.pose24_wxyz, strict=True):
                rounded = [round(value, 6) for value in quaternion]
                print(f"{name}\t{rounded}")
        return 0

    if args.command == "rebocap-live":
        try:
            run_rebocap_live_viewer(
                port=args.port,
                sdk_path=args.sdk_path,
                side=args.side,
                coordinate=args.coordinate,
                frame_timeout_s=args.frame_timeout,
                calibration_delay_s=args.calibration_delay,
                duration_s=args.duration,
            )
        except RebocapError as error:
            print(f"ReboCap 实时显示失败：{error}", file=sys.stderr)
            return 1
        return 0

    if args.command == "rebocap-diagnose":
        try:
            with (
                _silence_native_console(args.json),
                RebocapSource(
                    port=args.port,
                    coordinate="blender",
                    sdk_path=args.sdk_path,
                ) as source,
            ):
                report = collect_rebocap_diagnostics(
                    source,
                    duration_s=args.duration,
                    motion_threshold_deg=args.motion_threshold_deg,
                )
        except RebocapError as error:
            if args.json:
                print(
                    json.dumps(
                        {"transport": "failed", "error": str(error)},
                        ensure_ascii=True,
                        sort_keys=True,
                    )
                )
            else:
                print(f"ReboCap 诊断失败：{error}", file=sys.stderr)
            return 1

        if args.json:
            print(
                json.dumps(
                    {"transport": "connected", **asdict(report)},
                    ensure_ascii=True,
                    sort_keys=True,
                )
            )
        else:
            max_bone = report.max_bone_name or "—"
            callback_hz = report.stream_stats.estimated_callback_hz
            callback_hz_text = "—" if callback_hz is None else f"{callback_hz:.2f}"
            print("transport=connected")
            print(f"verdict={report.verdict}")
            print(
                f"callbacks={report.frames} sampled={report.sampled_frames} "
                f"invalid={report.invalid_callbacks} observed_hz={report.fps:.2f} "
                f"callback_hz={callback_hz_text}"
            )
            print(
                f"max_motion_deg={report.max_bone_angular_change_deg:.3f} "
                f"max_motion_bone={max_bone}"
            )
        return 0 if report.verdict in {"pose_stream_static", "pose_stream_motion"} else 1

    if args.command == "rebocap-dashboard":
        return run_rebocap_dashboard(
            source_mode=args.source,
            port=args.port,
            sdk_path=args.sdk_path,
            auto_connect=not args.no_auto_connect,
            duration_s=args.duration,
        )

    raise AssertionError(f"unsupported command: {args.command}")


if __name__ == "__main__":
    raise SystemExit(main())
