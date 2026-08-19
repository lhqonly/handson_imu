"""Command-line entry points for WT901C and ReboCap MuJoCo visualizers."""

from __future__ import annotations

import argparse
import math
import sys
from collections.abc import Sequence
from pathlib import Path

from serial.tools import list_ports

from .live_app import run_live_viewer
from .mujoco_app import run_headless, run_viewer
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

    raise AssertionError(f"unsupported command: {args.command}")


if __name__ == "__main__":
    raise SystemExit(main())
