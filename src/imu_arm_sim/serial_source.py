"""Polling serial source for one or more WT901C-485 sensors."""

from __future__ import annotations

import math
import threading
import time
from collections.abc import Callable, Iterator, Sequence
from dataclasses import dataclass
from typing import Literal, Protocol, Self, cast

from .modbus import (
    ANGLE_REGISTER_COUNT,
    ANGLE_START_REGISTER,
    QUATERNION_REGISTER_COUNT,
    QUATERNION_START_REGISTER,
    ModbusError,
    ModbusIOError,
    ModbusTimeout,
    build_read_holding_registers,
    decode_angles,
    decode_quaternion,
    parse_read_holding_response,
)

type Quaternion = tuple[float, float, float, float]
type EulerAngles = tuple[float, float, float]
type OrientationMode = Literal["quaternion", "angles"]


class SerialPort(Protocol):
    """The small pyserial-compatible surface used by the source."""

    timeout: float | None

    def write(self, data: bytes) -> int | None: ...

    def read(self, size: int = 1) -> bytes: ...

    def close(self) -> None: ...


type SerialFactory = Callable[..., SerialPort]


@dataclass(frozen=True, slots=True)
class OrientationSample:
    """One timestamped absolute orientation measurement from one IMU."""

    address: int
    timestamp: float
    quaternion: Quaternion | None = None
    angles_deg: EulerAngles | None = None

    @property
    def orientation(self) -> Quaternion | EulerAngles:
        """Return the populated orientation representation."""

        if self.quaternion is not None:
            return self.quaternion
        if self.angles_deg is not None:
            return self.angles_deg
        raise RuntimeError("orientation sample has no decoded orientation")


class WT901C485Source:
    """Synchronously poll WT901C-485 devices on one half-duplex bus.

    The source defaults to addresses 0x50 and 0x51, the WT901C factory baud
    rate of 9600, and quaternion registers 0x51..0x54.  Use ``mode="angles"``
    only for firmware/configurations where quaternion registers are not
    available.  Start commissioning at 9600; after both IMUs are verified and
    reconfigured to match, callers may explicitly select the currently
    verified 230400 baud.  Transactions
    are serialized by a lock, so callers may safely share one source between
    threads (although a single polling thread gives the most predictable
    sample timing).
    """

    def __init__(
        self,
        port: str,
        *,
        baudrate: int = 9600,
        addresses: Sequence[int] = (0x50, 0x51),
        mode: OrientationMode = "quaternion",
        timeout: float = 0.1,
        serial_factory: SerialFactory | None = None,
    ) -> None:
        if not isinstance(port, str) or not port.strip():
            raise ValueError("port must be a non-empty string")
        if isinstance(baudrate, bool) or not isinstance(baudrate, int) or baudrate <= 0:
            raise ValueError("baudrate must be a positive integer")
        if (
            isinstance(timeout, bool)
            or not isinstance(timeout, (int, float))
            or not math.isfinite(timeout)
            or timeout <= 0
        ):
            raise ValueError("timeout must be a positive number")
        if mode not in ("quaternion", "angles"):
            raise ValueError("mode must be 'quaternion' or 'angles'")

        checked_addresses = tuple(addresses)
        if not checked_addresses:
            raise ValueError("at least one Modbus address must be configured")
        if len(set(checked_addresses)) != len(checked_addresses):
            raise ValueError("configured Modbus addresses must be unique")
        for address in checked_addresses:
            if isinstance(address, bool) or not isinstance(address, int) or not 1 <= address <= 247:
                raise ValueError("each Modbus address must be in the range 1..247")

        self.port = port
        self.baudrate = baudrate
        self.addresses = checked_addresses
        self.mode = cast(OrientationMode, mode)
        self.timeout = float(timeout)
        self._lock = threading.Lock()
        self._closed = False

        factory = serial_factory if serial_factory is not None else _pyserial_factory()
        try:
            self._serial = factory(port=self.port, baudrate=self.baudrate, timeout=self.timeout)
        except Exception as exc:
            raise ModbusIOError(
                f"could not open serial port {self.port!r} at {self.baudrate} baud: {exc}"
            ) from exc

    @property
    def closed(self) -> bool:
        return self._closed

    def read_sensor(self, address: int) -> OrientationSample:
        """Read and decode one configured sensor."""

        if address not in self.addresses:
            configured = ", ".join(f"0x{item:02X}" for item in self.addresses)
            raise ValueError(f"address 0x{address:02X} is not configured ({configured})")

        if self.mode == "quaternion":
            start_register = QUATERNION_START_REGISTER
            register_count = QUATERNION_REGISTER_COUNT
        else:
            start_register = ANGLE_START_REGISTER
            register_count = ANGLE_REGISTER_COUNT

        registers = self._read_registers(address, start_register, register_count)
        timestamp = time.time()
        if self.mode == "quaternion":
            return OrientationSample(
                address=address,
                timestamp=timestamp,
                quaternion=decode_quaternion(registers),
            )
        return OrientationSample(
            address=address,
            timestamp=timestamp,
            angles_deg=decode_angles(registers),
        )

    def poll_once(self) -> tuple[OrientationSample, ...]:
        """Poll every configured address once, preserving configured order."""

        return tuple(self.read_sensor(address) for address in self.addresses)

    # Short integration-friendly alias.
    poll = poll_once

    def samples(self, *, interval: float = 0.0) -> Iterator[OrientationSample]:
        """Yield samples indefinitely, polling each address in bus order.

        ``interval`` is a delay after a complete two-device poll, not between
        individual devices, keeping the two arm segment measurements close in
        time.
        """

        if isinstance(interval, bool) or not isinstance(interval, (int, float)):
            raise TypeError("interval must be a number")
        if not math.isfinite(interval) or interval < 0:
            raise ValueError("interval must be finite and not negative")

        while not self._closed:
            yield from self.poll_once()
            if interval:
                time.sleep(interval)

    def __iter__(self) -> Iterator[OrientationSample]:
        return self.samples()

    def close(self) -> None:
        """Close the serial port.  The operation is idempotent."""

        if self._closed:
            return
        self._closed = True
        try:
            self._serial.close()
        except Exception as exc:
            raise ModbusIOError(f"failed to close serial port {self.port!r}: {exc}") from exc

    def __enter__(self) -> Self:
        self._ensure_open()
        return self

    def __exit__(self, exc_type: object, exc: object, traceback: object) -> None:
        self.close()

    def _read_registers(
        self, address: int, start_register: int, register_count: int
    ) -> tuple[int, ...]:
        request = build_read_holding_registers(address, start_register, register_count)

        with self._lock:
            self._ensure_open()
            try:
                reset_input_buffer = getattr(self._serial, "reset_input_buffer", None)
                if callable(reset_input_buffer):
                    reset_input_buffer()

                written = self._serial.write(request)
                if written is not None and written != len(request):
                    raise ModbusIOError(
                        f"short serial write on {self.port!r}: wrote {written} of "
                        f"{len(request)} bytes"
                    )
                flush = getattr(self._serial, "flush", None)
                if callable(flush):
                    flush()

                frame = self._read_response_frame(address, register_count)
            except ModbusError:
                raise
            except Exception as exc:
                raise ModbusIOError(
                    f"serial transaction with slave 0x{address:02X} failed: {exc}"
                ) from exc

        return parse_read_holding_response(
            frame,
            expected_address=address,
            expected_register_count=register_count,
        )

    def _read_response_frame(self, address: int, register_count: int) -> bytes:
        deadline = time.monotonic() + self.timeout
        header = self._read_exact(3, deadline, address)
        function = header[1]

        if function & 0x80:
            # Exception responses contain one exception-code byte (already in
            # header) followed only by the CRC.
            return header + self._read_exact(2, deadline, address)

        # For 0x03, byte 2 is the actual byte count.  Reading that declared
        # length lets the pure parser report a precise count mismatch.  Other
        # normal function codes share the same response shape in common cases
        # and will subsequently be rejected by the strict parser.
        byte_count = header[2]
        return header + self._read_exact(byte_count + 2, deadline, address)

    def _read_exact(self, size: int, deadline: float, address: int) -> bytes:
        received = bytearray()
        while len(received) < size:
            remaining_time = deadline - time.monotonic()
            if remaining_time <= 0:
                raise ModbusTimeout(
                    f"timed out waiting for slave 0x{address:02X}: received "
                    f"{len(received)} of {size} response bytes"
                )

            # Keep fragmented reads within the transaction-wide deadline when
            # the transport exposes pyserial's mutable timeout attribute.
            try:
                if hasattr(self._serial, "timeout"):
                    self._serial.timeout = remaining_time
                chunk = self._serial.read(size - len(received))
            except Exception as exc:
                raise ModbusIOError(
                    f"serial read from slave 0x{address:02X} failed: {exc}"
                ) from exc

            if chunk:
                received.extend(chunk)
                continue

            # Real pyserial waits for its timeout before returning b"".  A
            # non-blocking test or custom transport may not, so avoid spinning.
            time.sleep(min(0.001, max(0.0, remaining_time)))

        return bytes(received)

    def _ensure_open(self) -> None:
        if self._closed:
            raise ModbusIOError(f"serial source for {self.port!r} is closed")


def _pyserial_factory() -> SerialFactory:
    try:
        import serial  # type: ignore[import-not-found]
    except ImportError as exc:
        raise RuntimeError(
            "pyserial is required for a real WT901C-485 port; install the "
            "project's serial dependency or pass serial_factory for testing"
        ) from exc
    return cast(SerialFactory, serial.Serial)


__all__ = [
    "EulerAngles",
    "OrientationMode",
    "OrientationSample",
    "Quaternion",
    "SerialFactory",
    "SerialPort",
    "WT901C485Source",
]
