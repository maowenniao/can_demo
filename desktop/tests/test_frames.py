from gimbal_hmi.modbus import read_holding, read_input, stepper_absolute, write_multiple, write_single


def test_stepper_absolute_matches_manual_example():
    frame = stepper_absolute(1, 0, 100, 2000, 512000)
    assert frame.hex(" ").upper() == "01 10 00 F2 00 04 08 00 64 07 D0 00 07 D0 00 05 1E"


def test_stop_and_enable_match_manual():
    assert write_single(1, 0x00FC, 0x0001).hex(" ").upper() == "01 06 00 FC 00 01 88 3A"
    assert write_single(1, 0x00FA, 0x0000).hex(" ").upper() == "01 06 00 FA 00 00 A9 FB"


def test_limit_and_origin_frames():
    assert write_single(1, 0x0099, 1).hex(" ").upper() == "01 06 00 99 00 01 98 25"
    assert write_single(1, 0x00FC, 1).hex(" ").upper() == "01 06 00 FC 00 01 88 3A"
    left = write_multiple(1, 0x0090, bytes.fromhex("0000C800"))
    assert left.hex(" ").upper() == "01 10 00 90 00 02 04 00 00 C8 00 AD 03"
    assert read_input(1, 0x0030, 1).hex(" ").upper() == "01 04 00 30 00 01 31 C5"


def test_function_codes_stay_split():
    assert read_input(1, 0x002A, 2)[1] == 0x04
    assert read_holding(11, 0x0080, 1)[1] == 0x03
    assert read_holding(11, 0x0080, 1)[0] == 11
