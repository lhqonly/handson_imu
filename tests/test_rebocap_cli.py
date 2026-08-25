from __future__ import annotations

import json
from pathlib import Path

import pytest

from imu_arm_sim import cli
from imu_arm_sim.rebocap_diagnostics import (
    RebocapDiagnosticReport,
    RebocapDiagnosticVerdict,
)
from imu_arm_sim.rebocap_live_app import run_rebocap_live_viewer
from imu_arm_sim.rebocap_source import (
    REBOCAP_JOINT_NAMES,
    RebocapConnectionError,
    RebocapStreamStats,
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


def _diagnostic_report(verdict: RebocapDiagnosticVerdict) -> RebocapDiagnosticReport:
    return RebocapDiagnosticReport(
        verdict=verdict,
        duration_s=2.0,
        frames=0 if verdict in {"connected_no_pose", "pose_stream_stalled"} else 120,
        sampled_frames=1 if verdict == "pose_stream_stalled" else 0,
        invalid_callbacks=0,
        fps=0.0 if verdict in {"connected_no_pose", "pose_stream_stalled"} else 60.0,
        max_bone_angular_change_deg=5.0 if verdict == "pose_stream_motion" else 0.0,
        max_bone_name="R_Wrist" if verdict == "pose_stream_motion" else None,
        stream_stats=RebocapStreamStats(
            valid_callback_count=0,
            invalid_callback_count=0,
            first_host_callback_monotonic_s=None,
            last_host_callback_monotonic_s=None,
            first_sdk_timestamp_s=None,
            last_sdk_timestamp_s=None,
            estimated_callback_hz=None,
        ),
    )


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


def test_rebocap_diagnose_cli_distinguishes_connected_transport_without_pose(
    monkeypatch,
    capsys,
) -> None:
    created: list[FakeSource] = []

    def factory(**kwargs: object) -> FakeSource:
        source = FakeSource(**kwargs)
        created.append(source)
        return source

    report = _diagnostic_report("connected_no_pose")
    calls: list[tuple[float, float]] = []

    def fake_collect(source: object, *, duration_s: float, motion_threshold_deg: float):
        assert source is created[0]
        calls.append((duration_s, motion_threshold_deg))
        return report

    monkeypatch.setattr(cli, "RebocapSource", factory)
    monkeypatch.setattr(cli, "collect_rebocap_diagnostics", fake_collect)

    result = cli.main(
        [
            "rebocap-diagnose",
            "--port",
            "7694",
            "--duration",
            "2",
            "--motion-threshold-deg",
            "1.5",
        ]
    )

    assert result == 1
    assert created[0].kwargs["port"] == 7694
    assert created[0].kwargs["coordinate"] == "blender"
    assert calls == [(2.0, 1.5)]
    output = capsys.readouterr().out
    assert "transport=connected" in output
    assert "verdict=connected_no_pose" in output
    assert "callbacks=0" in output


@pytest.mark.parametrize(
    ("verdict", "expected_exit_code"),
    [
        ("pose_stream_stalled", 1),
        ("pose_stream_static", 0),
        ("pose_stream_motion", 0),
    ],
)
def test_rebocap_diagnose_json_reports_stream_outcome_and_exit_code(
    verdict: RebocapDiagnosticVerdict,
    expected_exit_code: int,
    monkeypatch,
    capsys,
) -> None:
    report = _diagnostic_report(verdict)
    monkeypatch.setattr(cli, "RebocapSource", FakeSource)
    monkeypatch.setattr(cli, "collect_rebocap_diagnostics", lambda *args, **kwargs: report)

    result = cli.main(["rebocap-diagnose", "--duration", "0.1", "--json"])

    assert result == expected_exit_code
    payload = json.loads(capsys.readouterr().out)
    assert payload["transport"] == "connected"
    assert payload["verdict"] == verdict


def test_rebocap_diagnose_json_is_machine_parseable_on_connection_failure(
    monkeypatch,
    capsys,
) -> None:
    def factory(**kwargs: object) -> FakeSource:
        return FakeSource(enter_error=RebocapConnectionError("端口未监听"), **kwargs)

    monkeypatch.setattr(cli, "RebocapSource", factory)

    assert cli.main(["rebocap-diagnose", "--duration", "0.1", "--json"]) == 1
    captured = capsys.readouterr()
    assert json.loads(captured.out) == {
        "transport": "failed",
        "error": "端口未监听",
    }
    assert captured.err == ""


def test_rebocap_dashboard_cli_forwards_source_and_runtime_options(monkeypatch) -> None:
    calls: list[dict[str, object]] = []

    def fake_dashboard(**kwargs: object) -> int:
        calls.append(kwargs)
        return 0

    monkeypatch.setattr(cli, "run_rebocap_dashboard", fake_dashboard)

    result = cli.main(
        [
            "rebocap-dashboard",
            "--source",
            "sdk",
            "--port",
            "7695",
            "--sdk-path",
            "vendor-sdk",
            "--duration",
            "1.5",
            "--no-auto-connect",
        ]
    )

    assert result == 0
    assert calls == [
        {
            "source_mode": "sdk",
            "port": 7695,
            "sdk_path": Path("vendor-sdk"),
            "auto_connect": False,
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
        ["rebocap-diagnose", "--duration", "0"],
        ["rebocap-diagnose", "--motion-threshold-deg", "nan"],
        ["rebocap-dashboard", "--duration", "-1"],
    ],
)
def test_rebocap_cli_rejects_invalid_time_ranges_during_argument_parsing(
    argv: list[str],
) -> None:
    with pytest.raises(SystemExit) as exit_info:
        cli.main(argv)

    assert exit_info.value.code == 2
