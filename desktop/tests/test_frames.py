from gimbal_hmi.modbus import crc16, read_holding
from gimbal_hmi.pd_frame import position_mode, slice_can


def test_absolute_frame_matches_vendor_example_layout():
    frame = position_mode(0xF2, 1, 0, 200, 6000, 10240000)
    assert frame.hex(" ").upper() == "C5 01 F2 00 C8 17 70 00 9C 40 00 00 E3 5C"
    parts = slice_can(frame)
    assert [len(part) for part in parts] == [8, 6]
    assert b"".join(parts) == frame


def test_modbus_crc_low_byte_first_is_not_the_wiki_column_order():
    adu = read_holding(1, 0x0080, 1, high_first=False)
    assert adu[:6] == bytes.fromhex("01 03 00 80 00 01")
    assert adu[6] == (crc16(adu[:6]) & 0xFF)
    swapped = read_holding(1, 0x0080, 1, high_first=True)
    assert swapped[6:] == adu[7:8] + adu[6:7]
