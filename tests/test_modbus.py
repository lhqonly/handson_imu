from __future__ import annotations

import math
from collections.abc import Iterable

import pytest

from imu_arm_sim.modbus import (
    ANGLE_REGISTER_COUNT,
    ANGLE_START_REGISTER,
    QUATERNION_REGISTER_COUNT,
    QUATERNION_START_REGISTER,
    ModbusCRCError,
    ModbusExceptionResponse,
    ModbusProtocolError,
    ModbusTimeout,
    append_crc,
    build_read_holding_registers,
    crc16_modbus,
    decode_angles,
    decode_quaternion,
    parse_read_holding_response,
)
from imu_arm_sim.serial_source import WT901C485Source


def _response(address: int, registers: Iterable[int]) -> bytes:
    payload = b"".join(int(value).to_bytes(2, "big") for value in registers)
    return append_crc(bytes((address, 0x03, len(payload))) + payload)


class FakeSerial:
    def __init__(self, responses: Iterable[bytes], *, fragment_size: int = 4096):
        self._responses = iter(responses)
        self._rx = bytearray()
        self.fragment_size = fragment_size
        self.writes: list[bytes] = []
        self.closed = False
        self.reset_calls = 0

    def reset_input_buffer(self) -> None:
        self.reset_calls += 1

    def write(self, data: bytes) -> int:
        packet = bytes(data)
        self.writes.append(packet)
        try:
            self._rx.extend(next(self._responses))
        except StopIteration:
            pass
        return len(packet)

    def flush(self) -> None:
        pass

    def read(self, size: int) -> bytes:
        take = min(size, self.fragment_size, len(self._rx))
        if take == 0:
            return b""
        result = bytes(self._rx[:take])
        del self._rx[:take]
        return result

    def close(self) -> None:
        self.closed = True


def test_crc16_modbus_known_vector_and_wire_order() -> None:
    # Canonical Modbus example: CRC value 0xCDC5 is transmitted low byte first.
    message = bytes.fromhex("01 03 00 00 00 0A")

    assert crc16_modbus(message) == 0xCDC5
    assert append_crc(message) == bytes.fromhex("01 03 00 00 00 0A C5 CD")


def test_build_quaternion_read_request() -> None:
    request = build_read_holding_registers(
        0x50, QUATERNION_START_REGISTER, QUATERNION_REGISTER_COUNT
    )

    assert request == bytes.fromhex("50 03 00 51 00 04 18 59")
    assert request[-2:] == crc16_modbus(request[:-2]).to_bytes(2, "little")


@pytest.mark.parametrize(
    ("address", "register", "count"),
    [
        (0, 0x51, 4),
        (248, 0x51, 4),
        (0x50, -1, 4),
        (0x50, 0xFFFF, 2),
        (0x50, 0x51, 0),
        (0x50, 0x51, 126),
    ],
)
def test_build_read_request_rejects_invalid_fields(address: int, register: int, count: int) -> None:
    with pytest.raises(ValueError):
        build_read_holding_registers(address, register, count)


def test_parse_response_and_decode_signed_quaternion() -> None:
    frame = _response(0x50, (0x4000, 0xC000, 0x7FFF, 0x8000))

    registers = parse_read_holding_response(frame, expected_address=0x50, expected_register_count=4)

    assert registers == (0x4000, 0xC000, 0x7FFF, 0x8000)
    assert decode_quaternion(registers) == pytest.approx((0.5, -0.5, 32767 / 32768, -1.0))


def test_decode_angles_uses_witmotion_degree_scale() -> None:
    assert decode_angles((0x4000, 0xC000, 0x2000)) == pytest.approx((90.0, -90.0, 45.0))


def test_parse_response_rejects_bad_crc() -> None:
    frame = bytearray(_response(0x50, (1, 2, 3, 4)))
    frame[-1] ^= 0x01

    with pytest.raises(ModbusCRCError):
        parse_read_holding_response(frame, expected_address=0x50, expected_register_count=4)


@pytest.mark.parametrize(
    ("frame", "address", "count", "match"),
    [
        (_response(0x51, (1, 2, 3, 4)), 0x50, 4, "address"),
        (append_crc(bytes.fromhex("50 04 08 00 01 00 02 00 03 00 04")), 0x50, 4, "function"),
        (_response(0x50, (1, 2, 3)), 0x50, 4, "byte count"),
        (_response(0x50, (1, 2, 3, 4))[:-1], 0x50, 4, "length"),
    ],
)
def test_parse_response_strictly_validates_shape(
    frame: bytes, address: int, count: int, match: str
) -> None:
    with pytest.raises(ModbusProtocolError, match=match):
        parse_read_holding_response(frame, expected_address=address, expected_register_count=count)


def test_parse_response_surfaces_modbus_exception() -> None:
    frame = append_crc(bytes((0x50, 0x83, 0x02)))

    with pytest.raises(ModbusExceptionResponse) as caught:
        parse_read_holding_response(frame, expected_address=0x50, expected_register_count=4)

    assert caught.value.address == 0x50
    assert caught.value.exception_code == 0x02


def test_parse_response_rejects_exception_for_another_function() -> None:
    frame = append_crc(bytes((0x50, 0x84, 0x02)))

    with pytest.raises(ModbusProtocolError, match="function"):
        parse_read_holding_response(frame, expected_address=0x50, expected_register_count=4)


def test_source_defaults_to_9600_and_polls_both_quaternions_in_order() -> None:
    fake = FakeSerial(
        [
            _response(0x50, (0x7FFF, 0, 0, 0)),
            _response(0x51, (0x4000, 0xC000, 0, 0)),
        ],
        fragment_size=2,
    )
    factory_calls: list[dict[str, object]] = []

    def factory(**kwargs: object) -> FakeSerial:
        factory_calls.append(kwargs)
        return fake

    with WT901C485Source("COM7", serial_factory=factory) as source:
        samples = source.poll_once()

    assert factory_calls == [{"port": "COM7", "baudrate": 9600, "timeout": 0.1}]
    assert [sample.address for sample in samples] == [0x50, 0x51]
    assert samples[0].quaternion == pytest.approx((32767 / 32768, 0, 0, 0))
    assert samples[0].angles_deg is None
    assert samples[1].quaternion == pytest.approx((0.5, -0.5, 0, 0))
    assert fake.writes == [
        build_read_holding_registers(0x50, 0x51, 4),
        build_read_holding_registers(0x51, 0x51, 4),
    ]
    assert fake.reset_calls == 2
    assert fake.closed


def test_source_supports_explicit_angle_compatibility_mode() -> None:
    fake = FakeSerial([_response(0x50, (0x4000, 0xC000, 0x2000))])
    source = WT901C485Source(
        "COM7",
        addresses=(0x50,),
        mode="angles",
        serial_factory=lambda **_: fake,
    )

    sample = source.read_sensor(0x50)

    assert fake.writes == [
        build_read_holding_registers(0x50, ANGLE_START_REGISTER, ANGLE_REGISTER_COUNT)
    ]
    assert sample.quaternion is None
    assert sample.angles_deg == pytest.approx((90.0, -90.0, 45.0))


def test_source_raises_timeout_on_missing_response() -> None:
    fake = FakeSerial([])
    source = WT901C485Source(
        "COM7",
        addresses=(0x50,),
        timeout=0.002,
        serial_factory=lambda **_: fake,
    )

    with pytest.raises(ModbusTimeout, match="0x50"):
        source.read_sensor(0x50)


def test_source_surfaces_exception_response_without_waiting_for_normal_length() -> None:
    fake = FakeSerial([append_crc(bytes((0x50, 0x83, 0x02)))], fragment_size=1)
    source = WT901C485Source("COM7", addresses=(0x50,), serial_factory=lambda **_: fake)

    with pytest.raises(ModbusExceptionResponse) as caught:
        source.read_sensor(0x50)

    assert caught.value.exception_code == 0x02


def test_source_rejects_unconfigured_address_and_invalid_mode() -> None:
    fake = FakeSerial([])
    source = WT901C485Source("COM7", addresses=(0x50,), serial_factory=lambda **_: fake)

    with pytest.raises(ValueError, match="configured"):
        source.read_sensor(0x51)

    with pytest.raises(ValueError, match="mode"):
        WT901C485Source("COM7", mode="euler", serial_factory=lambda **_: fake)

    with pytest.raises(ValueError, match="timeout"):
        WT901C485Source("COM7", timeout=math.nan, serial_factory=lambda **_: fake)
