from __future__ import annotations

from pathlib import Path

import pytest

from imu_arm_sim import cli
from imu_arm_sim.rebocap_live_app import run_rebocap_live_viewer
from imu_arm_sim.rebocap_source import (
    REBOCAP_JOINT_NAMES,
    RebocapConnectionError,
    decode_rebocap_frame,
)


def _identity_frame():
    pose = [[0.0, 0.0, 0.0, 1.0] for _ in REBOCAP_JOINT_NAMES]
    pose[17] = [0.5, 0.5, 0.5, 0.5]
    pose[19] = [1.0, 0.0, 0.0, 0.0]
    return decode_rebocap_frame([0.1, 0.2, 0.3], pose, 8, 123.456)


class FakeSource:
    def __init__(self, frame=None, enter_error: Exception | None = None, **kwargs: object):
        self.frame = frame
        self.enter_error = enter_error
        self.kwargs = kwargs

    def __enter__(self):
        if self.enter_error is not None:
            raise self.enter_error
        return self

    def __exit__(self, *args: object) -> None:
        del args

    def wait_for_frame(self, *, timeout_s: float):
        self.timeout_s = timeout_s
        return self.frame


def test_rebocap_probe_cli_prints_selected_arm_and_all_joint_names(
    monkeypatch,
    capsys,
) -> None:
    created: list[FakeSource] = []

    def factory(**kwargs: object) -> FakeSource:
        source = FakeSource(_identity_frame(), **kwargs)
        created.append(source)
        return source

    monkeypatch.setattr(cli, "RebocapSource", factory)

    result = cli.main(
        [
            "rebocap-probe",
            "--port",
            "7692",
            "--side",
            "right",
            "--timeout",
            "0.25",
            "--all-joints",
        ]
    )

    output = capsys.readouterr().out
    assert result == 0
    assert created[0].kwargs["port"] == 7692
    assert created[0].timeout_s == 0.25
    assert "timestamp_s=123.456" in output
    assert "foot_contact=right static_index=8" in output
    assert "right_upper_wxyz=[0.5, 0.5, 0.5, 0.5]" in output
    assert "Pelvis\t" in output
    assert "R_Hand\t" in output


def test_rebocap_probe_cli_turns_connection_failure_into_exit_code_one(
    monkeypatch,
    capsys,
) -> None:
    def factory(**kwargs: object) -> FakeSource:
        return FakeSource(enter_error=RebocapConnectionError("端口未监听"), **kwargs)

    monkeypatch.setattr(cli, "RebocapSource", factory)

    assert cli.main(["rebocap-probe"]) == 1
    assert "ReboCap 接入失败：端口未监听" in capsys.readouterr().err


def test_rebocap_live_cli_forwards_runtime_options(monkeypatch) -> None:
    calls: list[dict[str, object]] = []

    def fake_live(**kwargs: object) -> None:
        calls.append(kwargs)

    monkeypatch.setattr(cli, "run_rebocap_live_viewer", fake_live)

    result = cli.main(
        [
            "rebocap-live",
            "--port",
            "7693",
            "--sdk-path",
            "vendor-sdk",
            "--side",
            "left",
            "--coordinate",
            "blender",
            "--frame-timeout",
            "0.2",
            "--calibration-delay",
            "0",
            "--duration",
            "1.5",
        ]
    )

    assert result == 0
    assert calls == [
        {
            "port": 7693,
            "sdk_path": Path("vendor-sdk"),
            "side": "left",
            "coordinate": "blender",
            "frame_timeout_s": 0.2,
            "calibration_delay_s": 0.0,
            "duration_s": 1.5,
        }
    ]


def test_rebocap_live_rejects_coordinate_spaces_without_a_basis_transform() -> None:
    with pytest.raises(ValueError, match="requires BlenderCoordinate"):
        run_rebocap_live_viewer(coordinate="unity")


@pytest.mark.parametrize(
    "argv",
    [
        ["rebocap-probe", "--timeout", "-1"],
        ["rebocap-live", "--frame-timeout", "0"],
        ["rebocap-live", "--calibration-delay", "nan"],
        ["rebocap-live", "--duration", "-1"],
    ],
)
def test_rebocap_cli_rejects_invalid_time_ranges_during_argument_parsing(
    argv: list[str],
) -> None:
    with pytest.raises(SystemExit) as exit_info:
        cli.main(argv)

    assert exit_info.value.code == 2
