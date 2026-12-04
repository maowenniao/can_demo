"""PDxxS1 私有协议组帧。位置帧保留官方例程里脉冲数后的 0 字节。"""

from __future__ import annotations

import struct

HEAD = 0xC5
TAIL = 0x5C
HOST_TX_EXT_ID = 0x1000

ABS_POS = 0xF2
REL_POS = 0xF3
SPEED = 0xF1
STOP = 0xFC
ENABLE = 0xFA


def checksum(data: bytes) -> int:
    return sum(data) & 0xFF


def build(addr: int, func: int, payload: bytes = b"") -> bytes:
    body = bytes((HEAD, addr & 0xFF, func & 0xFF)) + payload
    return body + bytes((checksum(body), TAIL))


def position_mode(func: int, addr: int, direction: int, acc: int, speed_rpm: int, pulses: int) -> bytes:
    payload = bytes(
        (
            direction & 0xFF,
            acc & 0xFF,
            (speed_rpm >> 8) & 0xFF,
            speed_rpm & 0xFF,
            (pulses >> 24) & 0xFF,
            (pulses >> 16) & 0xFF,
            (pulses >> 8) & 0xFF,
            pulses & 0xFF,
            0x00,
        )
    )
    return build(addr, func, payload)


def speed_mode(addr: int, direction: int, acc: int, speed_rpm: float) -> bytes:
    bits = struct.pack(">f", float(speed_rpm))
    payload = bytes((direction & 0xFF, acc & 0xFF)) + bits
    return build(addr, SPEED, payload)


def slice_can(frame: bytes, chunk: int = 8) -> list[bytes]:
    return [frame[i : i + chunk] for i in range(0, len(frame), chunk)]
