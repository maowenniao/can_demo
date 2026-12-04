"""Modbus-RTU ADU。CRC 字节序可切换，默认低字节在前。"""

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


def read_holding(station: int, reg: int, count: int = 1, high_first: bool = False) -> bytes:
    pdu = bytes(
        (
            station & 0xFF,
            0x03,
            (reg >> 8) & 0xFF,
            reg & 0xFF,
            (count >> 8) & 0xFF,
            count & 0xFF,
        )
    )
    return _with_crc(pdu, high_first)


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
