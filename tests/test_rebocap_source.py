from __future__ import annotations

import sys
import threading
from concurrent.futures import ThreadPoolExecutor
from types import SimpleNamespace

import numpy as np
import pytest

from imu_arm_sim.kinematics import quat_from_axis_angle, quat_multiply
from imu_arm_sim.mujoco_app import apply_imu_orientations, load_arm_model
from imu_arm_sim.rebocap_source import (
    REBOCAP_JOINT_NAMES,
    RebocapConnectionError,
    RebocapDisconnected,
    RebocapFrameError,
    RebocapSdkNotFound,
    RebocapSource,
    RebocapTimeout,
    decode_rebocap_frame,
    load_rebocap_sdk,
)


def _identity_pose() -> list[list[float]]:
    return [[0.0, 0.0, 0.0, 1.0] for _ in REBOCAP_JOINT_NAMES]


class FakeSdk:
    def __init__(
        self,
        coordinate_type: object,
        use_global_rotation: bool,
        *,
        open_result: int,
        close_error: Exception | None = None,
    ):
        self.coordinate_type = coordinate_type
        self.use_global_rotation = use_global_rotation
        self.open_result = open_result
        self.close_error = close_error
        self.pose_callback = None
        self.exception_callback = None
        self.opened_port: int | None = None
        self.opened_name: str | None = None
        self.opened_uid: int | None = None
        self.close_count = 0

    def set_pose_msg_callback(self, callback: object) -> None:
        self.pose_callback = callback

    def set_exception_close_callback(self, callback: object) -> None:
        self.exception_callback = callback

    def open(self, port: int, *, name: str, uid: int) -> int:
        self.opened_port = port
        self.opened_name = name
        self.opened_uid = uid
        return self.open_result

    def close(self) -> None:
        self.close_count += 1
        if self.close_error is not None:
            raise self.close_error

    def emit_pose(
        self,
        trans: list[float],
        pose24: list[list[float]],
        static_index: int,
        timestamp_s: float,
    ) -> None:
        assert callable(self.pose_callback)
        self.pose_callback(self, trans, pose24, static_index, timestamp_s)

    def emit_disconnect(self) -> None:
        assert callable(self.exception_callback)
        self.exception_callback(self)


class FakeSdkModule:
    CoordinateType = SimpleNamespace(
        DefaultCoordinate=object(),
        UnityCoordinate=object(),
        BlenderCoordinate=object(),
        MayaCoordinate=object(),
        MaxCoordinate=object(),
        UECoordinate=object(),
    )

    def __init__(
        self,
        *,
        open_result: int = 0,
        close_error: Exception | None = None,
    ):
        self.open_result = open_result
        self.close_error = close_error
        self.instances: list[FakeSdk] = []

    def RebocapWsSdk(self, coordinate_type: object, use_global_rotation: bool) -> FakeSdk:
        sdk = FakeSdk(
            coordinate_type,
            use_global_rotation,
            open_result=self.open_result,
            close_error=self.close_error,
        )
        self.instances.append(sdk)
        return sdk


class BlockingFakeSdk(FakeSdk):
    def __init__(
        self,
        coordinate_type: object,
        use_global_rotation: bool,
        *,
        open_started: threading.Event,
        allow_open: threading.Event,
    ) -> None:
        super().__init__(coordinate_type, use_global_rotation, open_result=0)
        self.open_started = open_started
        self.allow_open = allow_open

    def open(self, port: int, *, name: str, uid: int) -> int:
        super().open(port, name=name, uid=uid)
        self.open_started.set()
        assert self.allow_open.wait(timeout=1.0)
        return 0


class BlockingFakeSdkModule(FakeSdkModule):
    def __init__(self) -> None:
        super().__init__()
        self.open_started = threading.Event()
        self.allow_open = threading.Event()

    def RebocapWsSdk(self, coordinate_type: object, use_global_rotation: bool) -> FakeSdk:
        sdk = BlockingFakeSdk(
            coordinate_type,
            use_global_rotation,
            open_started=self.open_started,
            allow_open=self.allow_open,
        )
        self.instances.append(sdk)
        return sdk


class DisconnectingOpenFakeSdk(FakeSdk):
    def open(self, port: int, *, name: str, uid: int) -> int:
        result = super().open(port, name=name, uid=uid)
        self.emit_disconnect()
        return result


class DisconnectingOpenFakeSdkModule(FakeSdkModule):
    def RebocapWsSdk(self, coordinate_type: object, use_global_rotation: bool) -> FakeSdk:
        sdk = DisconnectingOpenFakeSdk(
            coordinate_type,
            use_global_rotation,
            open_result=self.open_result,
        )
        self.instances.append(sdk)
        return sdk


def test_decode_frame_normalizes_quaternions_and_selects_both_arms() -> None:
    pose = _identity_pose()
    pose[16] = [2.0, 0.0, 0.0, 0.0]
    pose[18] = [0.0, 3.0, 0.0, 0.0]
    pose[17] = [0.0, 0.0, 4.0, 0.0]
    pose[19] = [0.0, 0.0, 0.0, 5.0]

    frame = decode_rebocap_frame([1, 2, 3], pose, 7, 12.5)

    assert frame.root_position_m == (1.0, 2.0, 3.0)
    assert frame.static_index == 7
    assert frame.timestamp_s == 12.5
    assert frame.arm_orientations("left") == (
        (0.0, 1.0, 0.0, 0.0),
        (0.0, 0.0, 1.0, 0.0),
    )
    assert frame.arm_orientations("right") == (
        (0.0, 0.0, 0.0, 1.0),
        (1.0, 0.0, 0.0, 0.0),
    )


@pytest.mark.parametrize(
    ("trans", "pose", "timestamp", "match"),
    [
        ([0.0, 0.0], _identity_pose(), 1.0, "root translation"),
        ([0.0, 0.0, 0.0], _identity_pose()[:-1], 1.0, "24"),
        (
            [0.0, 0.0, 0.0],
            [[0.0, 0.0, 0.0, 0.0], *_identity_pose()[1:]],
            1.0,
            "zero norm",
        ),
        ([0.0, 0.0, 0.0], _identity_pose(), float("nan"), "timestamp"),
    ],
)
def test_decode_frame_rejects_malformed_native_data(
    trans: list[float],
    pose: list[list[float]],
    timestamp: float,
    match: str,
) -> None:
    with pytest.raises(RebocapFrameError, match=match):
        decode_rebocap_frame(trans, pose, -1, timestamp)


def test_source_uses_blender_global_output_and_delivers_latest_callback_frame() -> None:
    module = FakeSdkModule()
    source = RebocapSource(port=7691, coordinate="blender", sdk_module=module)

    with source:
        sdk = module.instances[0]
        assert sdk.coordinate_type is module.CoordinateType.BlenderCoordinate
        assert sdk.use_global_rotation is True
        assert sdk.opened_port == 7691
        assert sdk.opened_name == "reborn_app"
        assert sdk.opened_uid == source.client_uid
        assert 1 <= source.client_uid < 2**63

        sdk.emit_pose([0.0, 0.0, 0.0], _identity_pose(), -1, 3.25)
        frame = source.wait_for_frame(timeout_s=0.0)

    assert frame.timestamp_s == 3.25
    assert sdk.close_count == 1


def test_source_coalesces_queued_callbacks_to_the_latest_frame() -> None:
    module = FakeSdkModule()
    source = RebocapSource(sdk_module=module).open()
    sdk = module.instances[0]

    sdk.emit_pose([0.0, 0.0, 0.0], _identity_pose(), -1, 1.0)
    sdk.emit_pose([0.0, 0.0, 0.0], _identity_pose(), -1, 2.0)

    assert source.wait_for_frame(timeout_s=0.0).timestamp_s == 2.0
    with pytest.raises(RebocapTimeout):
        source.wait_for_frame(timeout_s=0.0)
    source.close()


def test_source_exposes_thread_safe_callback_statistics_and_resets_on_reopen(
    monkeypatch,
) -> None:
    callback_times = iter((10.0, 10.25, 10.5))
    monkeypatch.setattr(
        "imu_arm_sim.rebocap_source.time.monotonic",
        callback_times.__next__,
    )
    module = FakeSdkModule()
    source = RebocapSource(sdk_module=module).open()
    sdk = module.instances[0]

    sdk.emit_pose([0.0, 0.0, 0.0], _identity_pose(), -1, 1.0)
    sdk.emit_pose([0.0], _identity_pose(), -1, 1.5)
    sdk.emit_pose([0.0, 0.0, 0.0], _identity_pose(), -1, 2.0)

    stats = source.snapshot_stream_stats()
    assert stats.valid_callback_count == 2
    assert stats.invalid_callback_count == 1
    assert stats.first_host_callback_monotonic_s == 10.0
    assert stats.last_host_callback_monotonic_s == 10.5
    assert stats.first_sdk_timestamp_s == 1.0
    assert stats.last_sdk_timestamp_s == 2.0
    assert stats.estimated_callback_hz == pytest.approx(4.0)

    source.close()


def test_callback_statistics_remain_ordered_if_callbacks_finish_out_of_order() -> None:
    source = RebocapSource(sdk_module=FakeSdkModule()).open()

    with source._condition:
        source._record_callback_locked(
            host_callback_monotonic_s=10.2,
            sdk_timestamp_s=2.0,
        )
        source._record_callback_locked(
            host_callback_monotonic_s=10.0,
            sdk_timestamp_s=1.0,
        )

    stats = source.snapshot_stream_stats()
    assert stats.first_host_callback_monotonic_s == 10.0
    assert stats.last_host_callback_monotonic_s == 10.2
    assert stats.first_sdk_timestamp_s == 1.0
    assert stats.last_sdk_timestamp_s == 2.0
    assert stats.estimated_callback_hz == pytest.approx(5.0)
    source.close()
    source.open()
    reset_stats = source.snapshot_stream_stats()
    assert reset_stats.valid_callback_count == 0
    assert reset_stats.invalid_callback_count == 0
    assert reset_stats.first_host_callback_monotonic_s is None
    assert reset_stats.last_host_callback_monotonic_s is None
    assert reset_stats.first_sdk_timestamp_s is None
    assert reset_stats.last_sdk_timestamp_s is None
    assert reset_stats.estimated_callback_hz is None
    source.close()


def test_slower_earlier_callback_cannot_replace_a_newer_frame(monkeypatch) -> None:
    module = FakeSdkModule()
    source = RebocapSource(sdk_module=module).open()
    sdk = module.instances[0]
    first_decode_started = threading.Event()
    release_first_decode = threading.Event()
    original_decode = decode_rebocap_frame

    def delayed_decode(trans, pose24, static_index, timestamp_s):
        if timestamp_s == 1.0:
            first_decode_started.set()
            assert release_first_decode.wait(timeout=1.0)
        return original_decode(trans, pose24, static_index, timestamp_s)

    monkeypatch.setattr("imu_arm_sim.rebocap_source.decode_rebocap_frame", delayed_decode)
    earlier = threading.Thread(
        target=sdk.emit_pose,
        args=([0.0, 0.0, 0.0], _identity_pose(), -1, 1.0),
    )
    newer = threading.Thread(
        target=sdk.emit_pose,
        args=([0.0, 0.0, 0.0], _identity_pose(), -1, 2.0),
    )

    earlier.start()
    assert first_decode_started.wait(timeout=1.0)
    newer.start()
    newer.join(timeout=1.0)
    release_first_decode.set()
    earlier.join(timeout=1.0)

    assert earlier.is_alive() is False
    assert newer.is_alive() is False
    assert source.wait_for_frame(timeout_s=0.0).timestamp_s == 2.0
    with pytest.raises(RebocapTimeout):
        source.wait_for_frame(timeout_s=0.0)
    source.close()


def test_slower_earlier_valid_callback_cannot_follow_a_newer_error(monkeypatch) -> None:
    module = FakeSdkModule()
    source = RebocapSource(sdk_module=module).open()
    sdk = module.instances[0]
    first_decode_started = threading.Event()
    release_first_decode = threading.Event()
    original_decode = decode_rebocap_frame

    def delayed_decode(trans, pose24, static_index, timestamp_s):
        if timestamp_s == 1.0:
            first_decode_started.set()
            assert release_first_decode.wait(timeout=1.0)
        return original_decode(trans, pose24, static_index, timestamp_s)

    monkeypatch.setattr("imu_arm_sim.rebocap_source.decode_rebocap_frame", delayed_decode)
    earlier_valid = threading.Thread(
        target=sdk.emit_pose,
        args=([0.0, 0.0, 0.0], _identity_pose(), -1, 1.0),
    )

    earlier_valid.start()
    assert first_decode_started.wait(timeout=1.0)
    sdk.emit_pose([0.0], _identity_pose(), -1, 2.0)
    with pytest.raises(RebocapFrameError, match="root translation"):
        source.wait_for_frame(timeout_s=0.0)
    release_first_decode.set()
    earlier_valid.join(timeout=1.0)

    assert earlier_valid.is_alive() is False
    with pytest.raises(RebocapTimeout):
        source.wait_for_frame(timeout_s=0.0)
    source.close()


def test_native_callback_thread_hands_a_frame_to_the_waiting_consumer() -> None:
    module = FakeSdkModule()
    source = RebocapSource(sdk_module=module).open()
    sdk = module.instances[0]
    callback_thread = threading.Thread(
        target=sdk.emit_pose,
        args=([0.0, 0.0, 0.0], _identity_pose(), -1, 4.5),
    )

    callback_thread.start()
    frame = source.wait_for_frame(timeout_s=1.0)
    callback_thread.join(timeout=1.0)

    assert callback_thread.is_alive() is False
    assert frame.timestamp_s == 4.5
    source.close()


def test_source_reports_open_errors_with_vendor_return_code() -> None:
    module = FakeSdkModule(open_result=3)
    source = RebocapSource(port=7690, sdk_module=module)

    with pytest.raises(RebocapConnectionError, match="认证失败.*3"):
        source.open()

    assert module.instances[0].close_count == 1


def test_open_error_is_not_masked_when_native_cleanup_also_fails() -> None:
    module = FakeSdkModule(
        open_result=3,
        close_error=OSError("native cleanup failed"),
    )

    with pytest.raises(RebocapConnectionError, match="认证失败.*3"):
        RebocapSource(sdk_module=module).open()

    assert module.instances[0].close_count == 1


def test_close_wraps_native_errors_and_still_marks_the_source_closed() -> None:
    module = FakeSdkModule(close_error=OSError("native close failed"))
    source = RebocapSource(sdk_module=module).open()

    with pytest.raises(RebocapConnectionError, match="关闭.*native close failed"):
        source.close()

    assert source.is_open is False
    assert module.instances[0].close_count == 1


def test_source_rejects_a_disconnect_reported_during_native_open() -> None:
    module = DisconnectingOpenFakeSdkModule()
    source = RebocapSource(sdk_module=module)

    with pytest.raises(RebocapDisconnected, match="连接建立期间"):
        source.open()

    assert source.is_open is False
    assert module.instances[0].close_count == 1


def test_source_distinguishes_timeout_disconnect_and_bad_callback_frame() -> None:
    module = FakeSdkModule()
    source = RebocapSource(sdk_module=module).open()
    sdk = module.instances[0]

    with pytest.raises(RebocapTimeout, match="0.000"):
        source.wait_for_frame(timeout_s=0.0)

    sdk.emit_pose([0.0], _identity_pose(), -1, 1.0)
    with pytest.raises(RebocapFrameError, match="root translation"):
        source.wait_for_frame(timeout_s=0.0)

    sdk.emit_disconnect()
    with pytest.raises(RebocapDisconnected):
        source.wait_for_frame(timeout_s=0.0)

    source.close()


def test_disconnect_discards_an_unconsumed_or_late_pose_frame() -> None:
    module = FakeSdkModule()
    source = RebocapSource(sdk_module=module).open()
    sdk = module.instances[0]

    sdk.emit_pose([0.0, 0.0, 0.0], _identity_pose(), -1, 1.0)
    sdk.emit_disconnect()
    sdk.emit_pose([0.0, 0.0, 0.0], _identity_pose(), -1, 2.0)

    with pytest.raises(RebocapDisconnected):
        source.wait_for_frame(timeout_s=0.0)
    source.close()


def test_new_valid_frame_supersedes_an_older_callback_validation_error() -> None:
    module = FakeSdkModule()
    source = RebocapSource(sdk_module=module).open()
    sdk = module.instances[0]

    sdk.emit_pose([0.0], _identity_pose(), -1, 1.0)
    sdk.emit_pose([0.0, 0.0, 0.0], _identity_pose(), -1, 2.0)

    assert source.wait_for_frame(timeout_s=0.0).timestamp_s == 2.0
    with pytest.raises(RebocapTimeout):
        source.wait_for_frame(timeout_s=0.0)
    source.close()


def test_reopening_source_cannot_return_a_frame_from_previous_connection() -> None:
    module = FakeSdkModule()
    source = RebocapSource(sdk_module=module).open()
    module.instances[0].emit_pose([0.0, 0.0, 0.0], _identity_pose(), -1, 1.0)
    source.close()

    source.open()
    module.instances[0].emit_pose([0.0, 0.0, 0.0], _identity_pose(), -1, 2.0)
    with pytest.raises(RebocapTimeout):
        source.wait_for_frame(timeout_s=0.0)
    source.close()

    assert len(module.instances) == 2
    assert all(sdk.close_count == 1 for sdk in module.instances)


def test_close_waits_for_an_in_progress_open_then_releases_native_handle() -> None:
    module = BlockingFakeSdkModule()
    source = RebocapSource(sdk_module=module)
    close_started = threading.Event()

    def close_source() -> None:
        close_started.set()
        source.close()

    with ThreadPoolExecutor(max_workers=2) as executor:
        open_future = executor.submit(source.open)
        assert module.open_started.wait(timeout=1.0)
        close_future = executor.submit(close_source)
        assert close_started.wait(timeout=1.0)
        module.allow_open.set()

        assert open_future.result(timeout=1.0) is source
        assert close_future.result(timeout=1.0) is None

    assert module.instances[0].close_count == 1
    assert source.is_open is False


def test_loader_rejects_a_cached_sdk_from_another_directory(tmp_path, monkeypatch) -> None:
    requested_root = tmp_path / "requested"
    package_root = requested_root / "rebocap_ws_sdk"
    package_root.mkdir(parents=True)
    (package_root / "__init__.py").write_text("", encoding="utf-8")
    cached_module = SimpleNamespace(__file__=tmp_path / "other" / "rebocap_ws_sdk.py")
    monkeypatch.setitem(sys.modules, "rebocap_ws_sdk", cached_module)

    with pytest.raises(RebocapSdkNotFound, match="已从其他目录加载"):
        load_rebocap_sdk(requested_root)

    assert str(requested_root.resolve()) not in sys.path


def test_rebocap_arm_frame_drives_existing_mujoco_model() -> None:
    upper_world = quat_from_axis_angle([0.0, 1.0, 0.0], np.deg2rad(35.0))
    elbow_relative = quat_from_axis_angle([1.0, 0.0, 0.0], np.deg2rad(65.0))
    forearm_world = quat_multiply(upper_world, elbow_relative)
    pose = _identity_pose()
    pose[17] = [upper_world[1], upper_world[2], upper_world[3], upper_world[0]]
    pose[19] = [forearm_world[1], forearm_world[2], forearm_world[3], forearm_world[0]]
    frame = decode_rebocap_frame([0.0, 0.0, 0.0], pose, -1, 1.0)

    model, data = load_arm_model()
    upper, forearm = frame.arm_orientations("right")
    apply_imu_orientations(model, data, upper, forearm)

    np.testing.assert_allclose(data.body("upper_arm").xquat, upper_world, atol=1e-12)
    np.testing.assert_allclose(data.body("forearm").xquat, forearm_world, atol=1e-12)
