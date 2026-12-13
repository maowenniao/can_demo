from gimbal_hmi.app import SERVO_MEMORY_KEYS, CalibrationDialog, GimbalApp


def test_calibration_memory_column_is_readonly_and_fills_by_station_and_reg():
    app = GimbalApp()
    try:
        dialog = CalibrationDialog(app, app.cards[0])
        assert "项目名称" in _all_text(dialog)
        assert "寄存器地址" in _all_text(dialog)
        assert "当前内存值" in _all_text(dialog)
        assert set(dialog.memory_entries) == set(SERVO_MEMORY_KEYS)
        for key in SERVO_MEMORY_KEYS:
            assert str(dialog.memory_entries[key].cget("state")) == "readonly"
            assert dialog.memory_vars[key].get() == "—"
        addresses = {
            "target_reg": "128",
            "torque_reg": "129",
            "speed_reg": "131",
            "position_reg": "257",
            "lock_reg": "133",
            "fault_reset_reg": "134",
        }
        for key, address in addresses.items():
            assert dialog.vars[key].get() == address

        app.connect_sim()
        dialog.read_from_device()
        log = app.log.text.get("1.0", "end")
        for address in addresses.values():
            assert f'"reg": {address}' in log or f'"reg":{address}' in log
        assert '"op": "read_pos"' in log or '"op":"read_pos"' in log
        for key, address in addresses.items():
            assert dialog.vars[key].get() == address
            assert dialog.memory_vars[key].get() == "1000"
            assert str(dialog.memory_entries[key].cget("state")) == "readonly"
        assert dialog.pending_position == 1000
        assert dialog.vars["zero_counts"].get() == ""

        samples = {
            "target_reg": (128, 11),
            "torque_reg": (129, 22),
            "speed_reg": (131, 400),
            "position_reg": (257, 3333),
            "lock_reg": (133, 0),
            "fault_reset_reg": (134, 4),
        }
        for key, (reg, value) in samples.items():
            dialog._on_reg_read(
                {"evt": "reg_read", "ok": True, "station": 11, "fc": 3, "reg": reg, "values": [value]}
            )
            assert dialog.memory_vars[key].get() == str(value)
            assert dialog.vars[key].get() == addresses[key]
        dialog._on_reg_read(
            {"evt": "reg_read", "ok": True, "station": 12, "fc": 3, "reg": 128, "values": [999]}
        )
        assert dialog.memory_vars["target_reg"].get() == "11"
        dialog._on_reg_read(
            {"evt": "reg_read", "ok": False, "station": 11, "fc": 3, "reg": 129, "code": "no_data"}
        )
        assert dialog.memory_vars["torque_reg"].get() == "失败"
        dialog._token += 1
        dialog._waiting = {"mem:lock_reg", "stepper"}
        dialog.memory_vars["lock_reg"].set("—")
        dialog._read_timeout(dialog._token)
        assert dialog.memory_vars["lock_reg"].get() == "超时"
        assert "没有等到应答" in dialog.read_report.get()
        assert dialog.vars["position_reg"].get() == "257"
        assert dialog.pending_position == 3333
        dialog.destroy()
    finally:
        app.destroy()


def _all_text(widget) -> str:
    chunks = []
    try:
        chunks.append(str(widget.cget("text")))
    except Exception:
        pass
    for child in widget.winfo_children():
        chunks.append(_all_text(child))
    return "\n".join(chunks)
