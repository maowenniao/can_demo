from gimbal_hmi.app import CalibrationDialog, GimbalApp
from gimbal_hmi.geometry import parse_servo_speed


def test_parse_servo_speed_keeps_raw_register_units():
    assert parse_servo_speed("") == (None, None)
    assert parse_servo_speed(" 0 ") == (0, None)
    assert parse_servo_speed("65535") == (65535, None)
    value, error = parse_servo_speed("65536")
    assert value is None and error and "65535" in error
    value, error = parse_servo_speed("-1")
    assert value is None and error


def test_motion_writes_speed_register_before_the_move_and_blank_skips_it(monkeypatch, tmp_path):
    monkeypatch.setenv("GIMBAL_CONFIG_PATH", str(tmp_path / "hmi.json"))
    app = GimbalApp()
    try:
        assert app.cards[0].mm_s_var.get() == "100"
        app.connect_sim()
        app.arm()
        card = app.cards[0]
        card.home_limit(2)
        assert "50 mm/s" in card.status.get()
        card.cal.zero_set = True
        card.cal.zero_counts = "2048"
        card.l_var.set("100")
        card.d_var.set("50")
        card.servo_speed_var.set("200")
        card.send_distance()
        log = app.log.text.get("1.0", "end")
        write_at = log.find('"op": "write"')
        if write_at < 0:
            write_at = log.find('"op":"write"')
        distance_at = log.find('"op": "distance"')
        if distance_at < 0:
            distance_at = log.find('"op":"distance"')
        assert 0 <= write_at < distance_at
        assert '"reg": 131' in log or '"reg":131' in log
        assert '"value": 200' in log or '"value":200' in log
        assert app.link.servo_registers[0][131] == 200

        card.servo_speed_var.set("")
        before = log.count('"op": "write"') + log.count('"op":"write"')
        card.send_distance()
        log = app.log.text.get("1.0", "end")
        assert log.count('"op": "write"') + log.count('"op":"write"') == before

        card.servo_speed_var.set("0")
        card.return_servo_zero()
        log = app.log.text.get("1.0", "end")
        assert '"value": 0' in log or '"value":0' in log
        angle_at = max(log.rfind('"op": "angle"'), log.rfind('"op":"angle"'))
        zero_write = max(log.rfind('"value": 0'), log.rfind('"value":0'))
        assert 0 <= zero_write < angle_at
        assert app.link.servo_registers[0][131] == 0

        card.servo_speed_var.set("70000")
        card.send_distance()
        assert "65535" in card.status.get()

        dialog = CalibrationDialog(app, card)
        assert dialog.vars["speed_reg"].get() == "131"
        assert str(dialog.memory_entries["speed_reg"].cget("state")) == "readonly"
        dialog.read_from_device()
        assert dialog.memory_vars["speed_reg"].get() == "0"
        assert dialog.vars["speed_reg"].get() == "131"
        dialog.destroy()
    finally:
        app.destroy()
