"""Small, dependency-free Modbus RTU helpers for the WT901C-485.

The WT901C-485 uses function 0x03 and standard Modbus register byte order:
register words are big-endian while the CRC is sent low byte first.  This
module deliberately implements only the read path needed by the simulator.
"""

from __future__ import annotations

from collections.abc import Sequence
from typing import ClassVar

READ_HOLDING_REGISTERS = 0x03

QUATERNION_START_REGISTER = 0x51
QUATERNION_REGISTER_COUNT = 4

ANGLE_START_REGISTER = 0x3D
ANGLE_REGISTER_COUNT = 3

_MAX_SLAVE_ADDRESS = 247
_MAX_READ_REGISTER_COUNT = 125
_CRC_POLYNOMIAL = 0xA001


class ModbusError(Exception):
    """Base class for errors produced by this Modbus implementation."""


class ModbusProtocolError(ModbusError):
    """The received bytes do not form the response that was requested."""


class ModbusCRCError(ModbusProtocolError):
    """A complete response has an invalid Modbus RTU CRC."""


class ModbusTimeout(TimeoutError, ModbusError):
    """A complete response was not received before the transaction deadline."""


# A discoverable spelling for callers accustomed to ``TimeoutError`` suffixes.
ModbusTimeoutError = ModbusTimeout


class ModbusIOError(ModbusError):
    """The serial transport failed while reading or writing a transaction."""


class ModbusExceptionResponse(ModbusError):
    """A slave returned a valid Modbus exception response."""

    _NAMES: ClassVar[dict[int, str]] = {
        0x01: "illegal function",
        0x02: "illegal data address",
        0x03: "illegal data value",
        0x04: "slave device failure",
        0x05: "acknowledge",
        0x06: "slave device busy",
        0x08: "memory parity error",
        0x0A: "gateway path unavailable",
        0x0B: "gateway target failed to respond",
    }

    def __init__(self, address: int, function: int, exception_code: int):
        self.address = address
        self.function = function
        self.exception_code = exception_code
        description = self._NAMES.get(exception_code, "unknown exception")
        super().__init__(
            f"Modbus slave 0x{address:02X} returned exception "
            f"0x{exception_code:02X} ({description}) for function "
            f"0x{function:02X}"
        )


def crc16_modbus(data: bytes | bytearray | memoryview) -> int:
    """Return the standard CRC-16/MODBUS value for *data*.

    The returned integer uses the conventional numeric representation.  Use
    :func:`append_crc` (or ``value.to_bytes(2, "little")``) for wire order.
    """

    crc = 0xFFFF
    for byte in bytes(data):
        crc ^= byte
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ _CRC_POLYNOMIAL
            else:
                crc >>= 1
    return crc & 0xFFFF


def append_crc(data: bytes | bytearray | memoryview) -> bytes:
    """Return *data* followed by its two-byte, low-byte-first RTU CRC."""

    packet = bytes(data)
    return packet + crc16_modbus(packet).to_bytes(2, "little")


def validate_crc(frame: bytes | bytearray | memoryview) -> None:
    """Raise :class:`ModbusCRCError` unless *frame* has a valid RTU CRC."""

    packet = bytes(frame)
    if len(packet) < 4:
        raise ModbusProtocolError(
            f"response length {len(packet)} is too short to contain a Modbus CRC"
        )
    received = int.from_bytes(packet[-2:], "little")
    expected = crc16_modbus(packet[:-2])
    if received != expected:
        raise ModbusCRCError(f"CRC mismatch: received 0x{received:04X}, expected 0x{expected:04X}")


def build_read_holding_registers(address: int, start_register: int, register_count: int) -> bytes:
    """Build a function-0x03 Modbus RTU request.

    ``register_count`` follows the Modbus limit of 1..125.  Register ranges
    that would pass 0xFFFF are rejected instead of silently wrapping.
    """

    _validate_integer("address", address, 1, _MAX_SLAVE_ADDRESS)
    _validate_integer("start_register", start_register, 0, 0xFFFF)
    _validate_integer("register_count", register_count, 1, _MAX_READ_REGISTER_COUNT)
    if start_register + register_count > 0x10000:
        raise ValueError("start_register + register_count must not pass register 0xFFFF")

    payload = bytes((address, READ_HOLDING_REGISTERS))
    payload += start_register.to_bytes(2, "big")
    payload += register_count.to_bytes(2, "big")
    return append_crc(payload)


# Concise compatibility name for integrations that call the transaction a request.
build_read_request = build_read_holding_registers


def parse_read_holding_response(
    frame: bytes | bytearray | memoryview,
    *,
    expected_address: int,
    expected_register_count: int,
) -> tuple[int, ...]:
    """Validate and decode one function-0x03 response.

    Address, function, declared byte count, exact frame length and CRC must all
    match.  A valid function-0x83 response is surfaced as
    :class:`ModbusExceptionResponse` rather than being treated as malformed.
    """

    _validate_integer("expected_address", expected_address, 1, _MAX_SLAVE_ADDRESS)
    _validate_integer(
        "expected_register_count",
        expected_register_count,
        1,
        _MAX_READ_REGISTER_COUNT,
    )

    packet = bytes(frame)
    if len(packet) < 5:
        raise ModbusProtocolError(
            f"response length {len(packet)} is shorter than the 5-byte minimum"
        )

    address, function = packet[0], packet[1]
    if function & 0x80:
        if len(packet) != 5:
            raise ModbusProtocolError(f"exception response length is {len(packet)}; expected 5")
        validate_crc(packet)
        if address != expected_address:
            raise ModbusProtocolError(
                f"response address 0x{address:02X} does not match requested "
                f"address 0x{expected_address:02X}"
            )
        expected_function = READ_HOLDING_REGISTERS | 0x80
        if function != expected_function:
            raise ModbusProtocolError(
                f"exception response function 0x{function:02X} does not match "
                f"requested function 0x{READ_HOLDING_REGISTERS:02X}"
            )
        raise ModbusExceptionResponse(address, READ_HOLDING_REGISTERS, packet[2])

    declared_byte_count = packet[2]
    declared_length = declared_byte_count + 5
    if len(packet) != declared_length:
        raise ModbusProtocolError(
            f"response length is {len(packet)}; byte-count field declares {declared_length}"
        )

    validate_crc(packet)

    if address != expected_address:
        raise ModbusProtocolError(
            f"response address 0x{address:02X} does not match requested "
            f"address 0x{expected_address:02X}"
        )
    if function != READ_HOLDING_REGISTERS:
        raise ModbusProtocolError(
            f"response function 0x{function:02X} does not match requested "
            f"function 0x{READ_HOLDING_REGISTERS:02X}"
        )

    expected_byte_count = expected_register_count * 2
    if declared_byte_count != expected_byte_count:
        raise ModbusProtocolError(
            f"response byte count is {declared_byte_count}; expected "
            f"{expected_byte_count} for {expected_register_count} registers"
        )

    data = packet[3:-2]
    return tuple(int.from_bytes(data[index : index + 2], "big") for index in range(0, len(data), 2))


def signed16(value: int) -> int:
    """Interpret an unsigned 16-bit register as a signed two's-complement value."""

    _validate_integer("register value", value, 0, 0xFFFF)
    return value - 0x10000 if value & 0x8000 else value


def decode_quaternion(registers: Sequence[int]) -> tuple[float, float, float, float]:
    """Decode q0..q3 (registers 0x51..0x54) using signed16 / 32768."""

    values = _require_register_count(registers, QUATERNION_REGISTER_COUNT, "quaternion")
    return tuple(signed16(value) / 32768.0 for value in values)  # type: ignore[return-value]


def decode_angles(registers: Sequence[int]) -> tuple[float, float, float]:
    """Decode roll, pitch and yaw (0x3D..0x3F) to degrees."""

    values = _require_register_count(registers, ANGLE_REGISTER_COUNT, "angle")
    return tuple(  # type: ignore[return-value]
        signed16(value) / 32768.0 * 180.0 for value in values
    )


decode_angles_degrees = decode_angles


def _validate_integer(name: str, value: int, minimum: int, maximum: int) -> None:
    if isinstance(value, bool) or not isinstance(value, int):
        raise TypeError(f"{name} must be an integer")
    if not minimum <= value <= maximum:
        raise ValueError(f"{name} must be in the range {minimum}..{maximum}")


def _require_register_count(registers: Sequence[int], expected: int, label: str) -> tuple[int, ...]:
    values = tuple(registers)
    if len(values) != expected:
        raise ValueError(f"{label} decoding requires {expected} registers; got {len(values)}")
    for value in values:
        _validate_integer("register value", value, 0, 0xFFFF)
    return values


__all__ = [
    "ANGLE_REGISTER_COUNT",
    "ANGLE_START_REGISTER",
    "QUATERNION_REGISTER_COUNT",
    "QUATERNION_START_REGISTER",
    "READ_HOLDING_REGISTERS",
    "ModbusCRCError",
    "ModbusError",
    "ModbusExceptionResponse",
    "ModbusIOError",
    "ModbusProtocolError",
    "ModbusTimeout",
    "ModbusTimeoutError",
    "append_crc",
    "build_read_holding_registers",
    "build_read_request",
    "crc16_modbus",
    "decode_angles",
    "decode_angles_degrees",
    "decode_quaternion",
    "parse_read_holding_response",
    "signed16",
    "validate_crc",
]
