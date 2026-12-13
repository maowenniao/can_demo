from gimbal_hmi.calibration_read import (
    REFERENCE_POSITION_REG,
    STEPPER_POSITION_REG,
    field_notes,
    read_block_reason,
    servo_position_probe,
)


def test_only_documented_values_are_readable():
    notes = {item["key"]: item for item in field_notes()}
    assert notes["lead_mm"]["auto"] is False
    assert "机械" in notes["lead_mm"]["reason"]
    assert notes["pulses_per_rev"]["auto"] is False
    assert notes["counts_per_mm"]["auto"] is False
    assert notes["counts_per_rev"]["auto"] is False
    assert notes["servo_station"]["auto"] is False
    assert "ID" in notes["servo_station"]["reason"]
    assert notes["zero_counts"]["auto"] is False
    assert "旧计数" in notes["zero_counts"]["reason"]
    assert "中位" in notes["zero_counts"]["reason"]
    for key in ("target_reg", "torque_reg", "speed_reg", "position_reg", "lock_reg", "fault_reset_reg"):
        assert notes[key]["auto"] is False
        assert "地址" in notes[key]["reason"]
    empty = servo_position_probe("")
    assert empty["reg"] == REFERENCE_POSITION_REG == 257
    assert empty["fc"] == 3
    assert empty["reference"] is True
    configured = servo_position_probe("257")
    assert configured["reference"] is False
    assert configured["reg"] == 257
    assert STEPPER_POSITION_REG == 0x2A
    assert read_block_reason(connected=False, platform_state="online") == "未连接，不能从设备读取"
    assert "未接入" in read_block_reason(connected=True, platform_state="absent")
    assert "异常" in read_block_reason(connected=True, platform_state="fault")
    assert read_block_reason(connected=True, platform_state="online") is None
