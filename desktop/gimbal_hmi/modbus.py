"""Modbus-RTU ADU。线上字节序与正点原子手册示例一致：CRC 低字节在前。"""

from __future__ import annotations


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


def _with_crc(pdu: bytes, high_first: bool) -> bytes:
    crc = crc16(pdu)
    lo = crc & 0xFF
    hi = (crc >> 8) & 0xFF
    if high_first:
        return pdu + bytes((hi, lo))
    return pdu + bytes((lo, hi))


def _read(station: int, function: int, reg: int, count: int, high_first: bool) -> bytes:
    pdu = bytes(
        (
            station & 0xFF,
            function & 0xFF,
            (reg >> 8) & 0xFF,
            reg & 0xFF,
            (count >> 8) & 0xFF,
            count & 0xFF,
        )
    )
    return _with_crc(pdu, high_first)


def read_holding(station: int, reg: int, count: int = 1, high_first: bool = False) -> bytes:
    return _read(station, 0x03, reg, count, high_first)


def read_input(station: int, reg: int, count: int = 1, high_first: bool = False) -> bytes:
    return _read(station, 0x04, reg, count, high_first)


def write_single(station: int, reg: int, value: int, high_first: bool = False) -> bytes:
    pdu = bytes(
        (
            station & 0xFF,
            0x06,
            (reg >> 8) & 0xFF,
            reg & 0xFF,
            (value >> 8) & 0xFF,
            value & 0xFF,
        )
    )
    return _with_crc(pdu, high_first)


def write_multiple(station: int, reg: int, data: bytes, high_first: bool = False) -> bytes:
    count = len(data) // 2
    pdu = bytes(
        (
            station & 0xFF,
            0x10,
            (reg >> 8) & 0xFF,
            reg & 0xFF,
            (count >> 8) & 0xFF,
            count & 0xFF,
            len(data) & 0xFF,
        )
    ) + data
    return _with_crc(pdu, high_first)


def stepper_absolute(station: int, direction: int, acc: int, speed_rpm: int, pulses: int) -> bytes:
    data = bytes(
        (
            direction & 0xFF,
            acc & 0xFF,
            (speed_rpm >> 8) & 0xFF,
            speed_rpm & 0xFF,
            (pulses >> 24) & 0xFF,
            (pulses >> 16) & 0xFF,
            (pulses >> 8) & 0xFF,
            pulses & 0xFF,
        )
    )
    return write_multiple(station, 0x00F2, data)
