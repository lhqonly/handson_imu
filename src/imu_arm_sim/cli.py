"""Command-line entry points for the WT901C-485 MuJoCo visualizer."""

from __future__ import annotations

import argparse
from collections.abc import Sequence

from serial.tools import list_ports

from .live_app import run_live_viewer
from .mujoco_app import run_headless, run_viewer
from .serial_source import WT901C485Source


def _address(value: str) -> int:
    try:
        parsed = int(value, 0)
    except ValueError as error:
        raise argparse.ArgumentTypeError("地址应为 0x50 这样的十六进制数") from error
    if not 1 <= parsed <= 247:
        raise argparse.ArgumentTypeError("Modbus 地址必须在 1..247")
    return parsed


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

    return parser


def _add_serial_arguments(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--port", required=True, help="RainbowLink RS485 对应 COM 口")
    parser.add_argument("--baud", type=int, default=9600)
    parser.add_argument("--upper-address", type=_address, default=0x50)
    parser.add_argument("--forearm-address", type=_address, default=0x51)
    parser.add_argument("--timeout", type=float, default=0.1)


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

    raise AssertionError(f"unsupported command: {args.command}")


if __name__ == "__main__":
    raise SystemExit(main())
