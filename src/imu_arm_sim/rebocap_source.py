"""Thread-safe adapter for ReboCap Python SDK v2 pose callbacks.

The vendor SDK invokes Python callbacks from its native websocket thread.  This
module copies and validates each frame there, then exposes a blocking
``wait_for_frame`` API so MuJoCo is only ever updated from the main thread.
"""

from __future__ import annotations

import importlib
import math
import secrets
import sys
import threading
import time
from contextlib import suppress
from dataclasses import dataclass
from pathlib import Path
from types import ModuleType
from typing import Literal, Self

type ArmSide = Literal["left", "right"]
type CoordinateName = Literal["default", "unity", "blender", "maya", "max", "ue"]
type QuaternionTuple = tuple[float, float, float, float]

DEFAULT_REBOCAP_PORT = 7690
DEFAULT_REBOCAP_SDK_PATH = Path(__file__).resolve().parents[2] / "rebocap_python_sdk_v2"

REBOCAP_JOINT_NAMES = (
    "Pelvis",
    "L_Hip",
    "R_Hip",
    "Spine1",
    "L_Knee",
    "R_Knee",
    "Spine2",
    "L_Ankle",
    "R_Ankle",
    "Spine3",
    "L_Foot",
    "R_Foot",
    "Neck",
    "L_Collar",
    "R_Collar",
    "Head",
    "L_Shoulder",
    "R_Shoulder",
    "L_Elbow",
    "R_Elbow",
    "L_Wrist",
    "R_Wrist",
    "L_Hand",
    "R_Hand",
)

COORDINATE_NAMES = ("default", "unity", "blender", "maya", "max", "ue")

_ARM_JOINT_INDICES: dict[ArmSide, tuple[int, int]] = {
    "left": (16, 18),
    "right": (17, 19),
}

_COORDINATE_ENUM_NAMES: dict[CoordinateName, str] = {
    "default": "DefaultCoordinate",
    "unity": "UnityCoordinate",
    "blender": "BlenderCoordinate",
    "maya": "MayaCoordinate",
    "max": "MaxCoordinate",
    "ue": "UECoordinate",
}

_OPEN_ERROR_MESSAGES = {
    1: "连接状态错误",
    2: "连接失败",
    3: "认证失败",
}


class RebocapError(Exception):
    """Base class for recoverable ReboCap integration errors."""


class RebocapSdkNotFound(RebocapError, ImportError):
    """Raised when the downloaded Python SDK cannot be imported."""


class RebocapConnectionError(RebocapError, ConnectionError):
    """Raised when the vendor websocket client cannot connect."""


class RebocapDisconnected(RebocapConnectionError):
    """Raised when an established websocket connection closes unexpectedly."""


class RebocapTimeout(RebocapError, TimeoutError):
    """Raised when no new pose frame arrives before the deadline."""


class RebocapFrameError(RebocapError, ValueError):
    """Raised when native SDK data violates the documented frame contract."""


@dataclass(frozen=True, slots=True)
class RebocapFrame:
    """One copied ReboCap frame using scalar-first (w, x, y, z) quaternions."""

    root_position_m: tuple[float, float, float]
    pose24_wxyz: tuple[QuaternionTuple, ...]
    static_index: int
    timestamp_s: float

    def arm_orientations(self, side: ArmSide) -> tuple[QuaternionTuple, QuaternionTuple]:
        """Return upper-arm and forearm global orientations for one body side."""

        try:
            upper_index, forearm_index = _ARM_JOINT_INDICES[side]
        except KeyError as error:
            raise ValueError("side must be 'left' or 'right'") from error
        return self.pose24_wxyz[upper_index], self.pose24_wxyz[forearm_index]

    @property
    def foot_contact(self) -> Literal["left", "right", "none", "unknown"]:
        if 0 <= self.static_index <= 5:
            return "left"
        if 6 <= self.static_index <= 11:
            return "right"
        if self.static_index < 0:
            return "none"
        return "unknown"


@dataclass(frozen=True, slots=True)
class RebocapStreamStats:
    """Immutable snapshot of callbacks accepted for the current connection.

    Host callback times use :func:`time.monotonic` and therefore are only
    meaningful for intervals within the current process.  SDK timestamps are
    copied from validated frames.  Callback frequency is estimated from all
    accepted callbacks, including callbacks whose payload failed validation.
    """

    valid_callback_count: int
    invalid_callback_count: int
    first_host_callback_monotonic_s: float | None
    last_host_callback_monotonic_s: float | None
    first_sdk_timestamp_s: float | None
    last_sdk_timestamp_s: float | None
    estimated_callback_hz: float | None


def _finite_values(values: object, expected: int, label: str) -> tuple[float, ...]:
    if isinstance(values, (str, bytes)):
        raise RebocapFrameError(f"{label} must contain {expected} numeric values")
    try:
        copied = tuple(float(value) for value in values)  # type: ignore[union-attr]
    except (TypeError, ValueError, OverflowError) as error:
        raise RebocapFrameError(f"{label} must contain {expected} numeric values") from error
    if len(copied) != expected:
        raise RebocapFrameError(f"{label} has {len(copied)} values; expected {expected}")
    if not all(math.isfinite(value) for value in copied):
        raise RebocapFrameError(f"{label} contains a non-finite value")
    return copied


def _xyzw_to_normalized_wxyz(values: object, index: int) -> QuaternionTuple:
    copied = _finite_values(values, 4, f"pose24[{index}] quaternion")
    norm = math.sqrt(math.fsum(component * component for component in copied))
    if norm <= 1e-12:
        raise RebocapFrameError(f"pose24[{index}] quaternion has zero norm")
    x, y, z, w = copied
    return (w / norm, x / norm, y / norm, z / norm)


def decode_rebocap_frame(
    trans: object,
    pose24: object,
    static_index: object,
    timestamp_s: object,
) -> RebocapFrame:
    """Copy and validate the Python wrapper's callback payload.

    Despite the Python example's ``w,x,y,z`` label, Python SDK v2 forwards the
    DLL's native ``x,y,z,w`` order.  This boundary converts it to MuJoCo's
    ``w,x,y,z`` order.  The wrapper does convert callback timestamps from
    milliseconds to seconds.
    """

    root = _finite_values(trans, 3, "root translation")
    if isinstance(pose24, (str, bytes)):
        raise RebocapFrameError("pose24 must contain 24 quaternions")
    try:
        copied_pose = tuple(pose24)  # type: ignore[arg-type]
    except TypeError as error:
        raise RebocapFrameError("pose24 must contain 24 quaternions") from error
    if len(copied_pose) != len(REBOCAP_JOINT_NAMES):
        raise RebocapFrameError(f"pose24 has {len(copied_pose)} quaternions; expected 24")

    quaternions = tuple(
        _xyzw_to_normalized_wxyz(quaternion, index) for index, quaternion in enumerate(copied_pose)
    )
    try:
        contact_index = int(static_index)  # type: ignore[arg-type]
    except (TypeError, ValueError, OverflowError) as error:
        raise RebocapFrameError("static_index must be an integer") from error
    if isinstance(static_index, float) and not static_index.is_integer():
        raise RebocapFrameError("static_index must be an integer")

    try:
        timestamp = float(timestamp_s)  # type: ignore[arg-type]
    except (TypeError, ValueError, OverflowError) as error:
        raise RebocapFrameError("timestamp must be a finite non-negative number") from error
    if not math.isfinite(timestamp) or timestamp < 0.0:
        raise RebocapFrameError("timestamp must be a finite non-negative number")

    return RebocapFrame(
        root_position_m=(root[0], root[1], root[2]),
        pose24_wxyz=quaternions,
        static_index=contact_index,
        timestamp_s=timestamp,
    )


def load_rebocap_sdk(sdk_path: str | Path = DEFAULT_REBOCAP_SDK_PATH) -> ModuleType:
    """Load the vendor package from its unpacked download directory."""

    if sys.version_info.major != 3 or not 6 <= sys.version_info.minor <= 12:
        version = f"{sys.version_info.major}.{sys.version_info.minor}"
        raise RebocapSdkNotFound(
            f"ReboCap Python SDK v2 不支持 Python {version}；官方二进制只覆盖 3.6..3.12。"
        )

    root = Path(sdk_path).expanduser().resolve()
    package_init = root / "rebocap_ws_sdk" / "__init__.py"
    if not package_init.is_file():
        raise RebocapSdkNotFound(
            "未找到 ReboCap Python SDK；应存在 "
            f"{package_init}。可通过 --sdk-path 指定 rebocap_python_sdk_v2 目录。"
        )

    package_root = package_init.parent.resolve()
    cached_module = sys.modules.get("rebocap_ws_sdk")
    if cached_module is not None:
        cached_file = getattr(cached_module, "__file__", None)
        if cached_file is None or not Path(cached_file).resolve().is_relative_to(package_root):
            raise RebocapSdkNotFound(
                "当前进程已从其他目录加载 rebocap_ws_sdk；"
                f"请求目录为 {package_root}，已加载模块为 {cached_file!r}。"
                "请复用同一 SDK 路径或重启进程。"
            )

    root_text = str(root)
    inserted_path = False
    if root_text not in sys.path:
        sys.path.insert(0, root_text)
        inserted_path = True
    try:
        module = importlib.import_module("rebocap_ws_sdk")
        wrapper = importlib.import_module("rebocap_ws_sdk.rebocap_ws_sdk")
    except (ImportError, OSError) as error:
        raise RebocapSdkNotFound(
            f"ReboCap Python SDK 加载失败：{error}. 当前 Python 必须与 SDK 的 .pyd 架构匹配。"
        ) from error
    finally:
        if inserted_path:
            with suppress(ValueError):
                sys.path.remove(root_text)

    module_path = Path(module.__file__).resolve()
    wrapper_path = Path(wrapper.__file__).resolve()
    extension_path = Path(wrapper.rebocap_ws_sdk_ext.__file__).resolve()
    loaded_paths = {
        "Python 包": module_path,
        "包装模块": wrapper_path,
        "原生扩展": extension_path,
    }
    for label, loaded_path in loaded_paths.items():
        if not loaded_path.is_relative_to(package_root):
            raise RebocapSdkNotFound(
                f"{label}未从请求的 SDK 目录加载：{loaded_path}；期望位于 {package_root}。"
            )
    if extension_path.suffix.lower() != ".pyd":
        raise RebocapSdkNotFound(
            f"ReboCap 原生扩展未加载；当前解析到占位文件 {extension_path}，应加载对应 Python 版本的 .pyd。"
        )
    return module


class RebocapSource:
    """Receive the newest validated 60 Hz global skeleton frame."""

    def __init__(
        self,
        *,
        port: int = DEFAULT_REBOCAP_PORT,
        coordinate: CoordinateName = "blender",
        sdk_path: str | Path = DEFAULT_REBOCAP_SDK_PATH,
        sdk_module: object | None = None,
    ) -> None:
        if isinstance(port, bool) or not isinstance(port, int) or not 1 <= port <= 65535:
            raise ValueError("port must be an integer in 1..65535")
        if coordinate not in _COORDINATE_ENUM_NAMES:
            choices = ", ".join(COORDINATE_NAMES)
            raise ValueError(f"coordinate must be one of: {choices}")

        self.port = port
        self.coordinate = coordinate
        self.sdk_path = Path(sdk_path)
        self.client_uid = secrets.randbelow(2**63 - 1) + 1
        self._provided_sdk_module = sdk_module
        self._sdk: object | None = None
        self._lifecycle_lock = threading.Lock()
        self._condition = threading.Condition()
        self._opened = False
        self._closing = False
        self._disconnected = False
        self._last_frame: RebocapFrame | None = None
        self._received_sequence = 0
        self._consumed_sequence = 0
        self._callback_arrival_sequence = 0
        self._last_frame_arrival_sequence = 0
        self._last_result_arrival_sequence = 0
        self._callback_error: RebocapFrameError | None = None
        self._valid_callback_count = 0
        self._invalid_callback_count = 0
        self._first_host_callback_monotonic_s: float | None = None
        self._last_host_callback_monotonic_s: float | None = None
        self._first_sdk_timestamp_s: float | None = None
        self._last_sdk_timestamp_s: float | None = None

    @property
    def is_open(self) -> bool:
        with self._condition:
            return self._opened and not self._closing and not self._disconnected

    def open(self) -> Self:
        with self._lifecycle_lock:
            return self._open_locked()

    def _open_locked(self) -> Self:
        with self._condition:
            if self._opened:
                raise RebocapConnectionError("ReboCap source 已经连接")
            self._closing = False
            self._disconnected = False
            self._callback_error = None
            self._last_frame = None
            self._received_sequence = 0
            self._consumed_sequence = 0
            self._callback_arrival_sequence = 0
            self._last_frame_arrival_sequence = 0
            self._last_result_arrival_sequence = 0
            self._valid_callback_count = 0
            self._invalid_callback_count = 0
            self._first_host_callback_monotonic_s = None
            self._last_host_callback_monotonic_s = None
            self._first_sdk_timestamp_s = None
            self._last_sdk_timestamp_s = None

        module = self._provided_sdk_module or load_rebocap_sdk(self.sdk_path)
        enum_name = _COORDINATE_ENUM_NAMES[self.coordinate]
        sdk: object | None = None
        try:
            coordinate_type = getattr(module.CoordinateType, enum_name)
            sdk = module.RebocapWsSdk(
                coordinate_type=coordinate_type,
                use_global_rotation=True,
            )
            sdk.set_pose_msg_callback(self._on_pose_message)
            sdk.set_exception_close_callback(self._on_exception_close)
            with self._condition:
                self._sdk = sdk
            return_code = int(
                sdk.open(
                    self.port,
                    name="reborn_app",
                    uid=self.client_uid,
                )
            )
        except Exception as error:
            with self._condition:
                if self._sdk is sdk:
                    self._sdk = None
            if sdk is not None:
                with suppress(OSError, RuntimeError):
                    sdk.close()  # type: ignore[union-attr]
            raise RebocapConnectionError(f"初始化 ReboCap SDK 失败：{error}") from error

        if return_code != 0:
            with suppress(OSError, RuntimeError):
                sdk.close()
            with self._condition:
                if self._sdk is sdk:
                    self._sdk = None
            reason = _OPEN_ERROR_MESSAGES.get(return_code, "未知错误")
            raise RebocapConnectionError(
                f"ReboCap websocket {self.port} {reason}（SDK 返回码 {return_code}）"
            )

        with self._condition:
            disconnected_during_open = self._disconnected
            if disconnected_during_open:
                if self._sdk is sdk:
                    self._sdk = None
                self._closing = True
            else:
                self._opened = True
            self._condition.notify_all()
        if disconnected_during_open:
            with suppress(OSError, RuntimeError):
                sdk.close()
            raise RebocapDisconnected(
                "ReboCap websocket 在连接建立期间异常断开；请检查上位机广播状态"
            )
        return self

    def close(self) -> None:
        with self._lifecycle_lock:
            with self._condition:
                sdk = self._sdk
                self._sdk = None
                self._opened = False
                self._closing = True
                self._condition.notify_all()
            if sdk is not None:
                try:
                    sdk.close()  # type: ignore[union-attr]
                except (OSError, RuntimeError) as error:
                    raise RebocapConnectionError(f"关闭 ReboCap SDK 失败：{error}") from error

    def wait_for_frame(self, *, timeout_s: float = 2.0) -> RebocapFrame:
        """Wait for a frame newer than the one returned by the previous call."""

        if not math.isfinite(timeout_s) or timeout_s < 0.0:
            raise ValueError("timeout_s must be finite and non-negative")
        deadline = time.monotonic() + timeout_s

        with self._condition:
            if not self._opened:
                raise RebocapConnectionError("ReboCap source 尚未连接")
            if self._disconnected:
                raise RebocapDisconnected("ReboCap websocket 异常断开")
            while self._received_sequence <= self._consumed_sequence:
                if not self._opened or self._closing:
                    raise RebocapConnectionError("ReboCap source 已关闭")
                if self._callback_error is not None:
                    error = self._callback_error
                    self._callback_error = None
                    raise error
                if self._disconnected:
                    raise RebocapDisconnected("ReboCap websocket 异常断开")
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    raise RebocapTimeout(
                        f"等待 ReboCap 姿态帧超时（{timeout_s:.3f} 秒）；"
                        "请确认上位机已完成动作校准并开启 websocket 广播"
                    )
                self._condition.wait(remaining)

            frame = self._last_frame
            if frame is None:
                raise RebocapFrameError("SDK reported a frame without frame data")
            self._consumed_sequence = self._received_sequence
            return frame

    def snapshot_stream_stats(self) -> RebocapStreamStats:
        """Return a thread-safe, read-only snapshot for this connection."""

        with self._condition:
            first_host = self._first_host_callback_monotonic_s
            last_host = self._last_host_callback_monotonic_s
            callback_count = self._valid_callback_count + self._invalid_callback_count
            estimated_hz: float | None = None
            if (
                callback_count >= 2
                and first_host is not None
                and last_host is not None
                and last_host > first_host
            ):
                estimated_hz = (callback_count - 1) / (last_host - first_host)
            return RebocapStreamStats(
                valid_callback_count=self._valid_callback_count,
                invalid_callback_count=self._invalid_callback_count,
                first_host_callback_monotonic_s=first_host,
                last_host_callback_monotonic_s=last_host,
                first_sdk_timestamp_s=self._first_sdk_timestamp_s,
                last_sdk_timestamp_s=self._last_sdk_timestamp_s,
                estimated_callback_hz=estimated_hz,
            )

    def _record_callback_locked(
        self,
        *,
        host_callback_monotonic_s: float,
        sdk_timestamp_s: float | None,
    ) -> None:
        if (
            self._first_host_callback_monotonic_s is None
            or host_callback_monotonic_s < self._first_host_callback_monotonic_s
        ):
            self._first_host_callback_monotonic_s = host_callback_monotonic_s
        if (
            self._last_host_callback_monotonic_s is None
            or host_callback_monotonic_s > self._last_host_callback_monotonic_s
        ):
            self._last_host_callback_monotonic_s = host_callback_monotonic_s
        if sdk_timestamp_s is None:
            self._invalid_callback_count += 1
            return
        self._valid_callback_count += 1
        if self._first_sdk_timestamp_s is None or sdk_timestamp_s < self._first_sdk_timestamp_s:
            self._first_sdk_timestamp_s = sdk_timestamp_s
        if self._last_sdk_timestamp_s is None or sdk_timestamp_s > self._last_sdk_timestamp_s:
            self._last_sdk_timestamp_s = sdk_timestamp_s

    def _on_pose_message(
        self,
        sdk_instance: object,
        trans: object,
        pose24: object,
        static_index: object,
        timestamp_s: object,
    ) -> None:
        host_callback_monotonic_s = time.monotonic()
        with self._condition:
            if sdk_instance is not self._sdk or self._closing or self._disconnected:
                return
            self._callback_arrival_sequence += 1
            arrival_sequence = self._callback_arrival_sequence
        try:
            frame = decode_rebocap_frame(trans, pose24, static_index, timestamp_s)
        except RebocapFrameError as error:
            with self._condition:
                if sdk_instance is not self._sdk or self._closing or self._disconnected:
                    return
                self._record_callback_locked(
                    host_callback_monotonic_s=host_callback_monotonic_s,
                    sdk_timestamp_s=None,
                )
                if arrival_sequence > self._last_result_arrival_sequence:
                    self._last_result_arrival_sequence = arrival_sequence
                    self._callback_error = error
                self._condition.notify_all()
            return

        with self._condition:
            if sdk_instance is not self._sdk or self._closing or self._disconnected:
                return
            self._record_callback_locked(
                host_callback_monotonic_s=host_callback_monotonic_s,
                sdk_timestamp_s=frame.timestamp_s,
            )
            if (
                arrival_sequence > self._last_frame_arrival_sequence
                and arrival_sequence > self._last_result_arrival_sequence
            ):
                self._last_frame_arrival_sequence = arrival_sequence
                self._last_frame = frame
                self._received_sequence += 1
            if arrival_sequence > self._last_result_arrival_sequence:
                self._last_result_arrival_sequence = arrival_sequence
                self._callback_error = None
            self._condition.notify_all()

    def _on_exception_close(self, sdk_instance: object) -> None:
        with self._condition:
            if sdk_instance is self._sdk and not self._closing:
                self._disconnected = True
            self._condition.notify_all()

    def __enter__(self) -> Self:
        return self.open()

    def __exit__(self, exc_type: object, exc_value: object, traceback: object) -> None:
        del exc_type, exc_value, traceback
        self.close()


__all__ = [
    "COORDINATE_NAMES",
    "DEFAULT_REBOCAP_PORT",
    "DEFAULT_REBOCAP_SDK_PATH",
    "REBOCAP_JOINT_NAMES",
    "ArmSide",
    "CoordinateName",
    "RebocapConnectionError",
    "RebocapDisconnected",
    "RebocapError",
    "RebocapFrame",
    "RebocapFrameError",
    "RebocapSdkNotFound",
    "RebocapSource",
    "RebocapStreamStats",
    "RebocapTimeout",
    "decode_rebocap_frame",
    "load_rebocap_sdk",
]
