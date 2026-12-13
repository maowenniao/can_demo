import json

from gimbal_hmi.config_store import AppConfig, load_config


def test_fresh_config_uses_servo_memory_table():
    config = AppConfig()
    assert [cal.servo_station for cal in config.gimbals] == ["11", "12", "13", "14"]
    for cal in config.gimbals:
        assert cal.target_reg == "128"
        assert cal.torque_reg == "129"
        assert cal.position_reg == "257"
        assert cal.lock_reg == "133"
        assert cal.fault_reset_reg == "134"
        assert cal.speed_reg == "131"
        assert cal.mm_per_s == "100"
        assert cal.servo_speed == ""
        assert cal.counts_per_rev == "4096"
        assert cal.zero_counts == ""
        assert cal.arm_length_mm == ""
        assert cal.gap_mm == ""
        assert cal.theta_deg == ""
        assert cal.zero_set is False


def test_blank_old_config_fills_defaults_and_keeps_custom_values(tmp_path, monkeypatch):
    path = tmp_path / "hmi.json"
    path.write_text(
        json.dumps(
            {
                "gimbals": [
                    {
                        "servo_station": "",
                        "target_reg": "",
                        "torque_reg": "  ",
                        "position_reg": "",
                        "lock_reg": "",
                        "fault_reset_reg": "",
                        "counts_per_rev": "",
                        "zero_counts": "",
                        "arm_length_mm": "",
                        "gap_mm": "",
                        "theta_deg": "",
                        "zero_set": False,
                    },
                    {
                        "servo_station": "21",
                        "target_reg": "200",
                        "torque_reg": "201",
                        "position_reg": "300",
                        "lock_reg": "202",
                        "fault_reset_reg": "203",
                        "speed_reg": "140",
                        "mm_per_s": "30",
                        "servo_speed": "0",
                        "counts_per_rev": "3600",
                        "zero_counts": "1418",
                        "arm_length_mm": "100",
                        "gap_mm": "50",
                        "theta_deg": "30",
                        "zero_set": True,
                    },
                ]
            }
        ),
        encoding="utf-8",
    )
    monkeypatch.setenv("GIMBAL_CONFIG_PATH", str(path))
    loaded = load_config()
    first = loaded.gimbals[0]
    assert first.servo_station == "11"
    assert first.target_reg == "128"
    assert first.torque_reg == "129"
    assert first.position_reg == "257"
    assert first.lock_reg == "133"
    assert first.fault_reset_reg == "134"
    assert first.speed_reg == "131"
    assert first.mm_per_s == "100"
    assert first.servo_speed == ""
    assert first.counts_per_rev == "4096"
    assert first.zero_counts == ""
    assert first.arm_length_mm == ""
    assert first.gap_mm == ""
    assert first.theta_deg == ""
    assert first.zero_set is False
    second = loaded.gimbals[1]
    assert second.servo_station == "21"
    assert second.target_reg == "200"
    assert second.torque_reg == "201"
    assert second.position_reg == "300"
    assert second.lock_reg == "202"
    assert second.fault_reset_reg == "203"
    assert second.speed_reg == "140"
    assert second.mm_per_s == "30"
    assert second.servo_speed == "0"
    assert second.counts_per_rev == "3600"
    assert second.zero_counts == "1418"
    assert second.arm_length_mm == "100"
    assert second.gap_mm == "50"
    assert second.theta_deg == "30"
    assert second.zero_set is True
    assert loaded.gimbals[2].servo_station == "13"
    assert loaded.gimbals[3].servo_station == "14"
    assert loaded.gimbals[3].target_reg == "128"
    assert loaded.gimbals[3].zero_counts == ""
