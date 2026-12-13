import json

from gimbal_hmi.config_store import (
    SERVO_DIRECTION_CCW,
    SERVO_DIRECTION_CW,
    AppConfig,
    load_config,
    save_config,
)
from gimbal_hmi.geometry import theta_to_counts
from gimbal_hmi.link import SimLink


def test_clockwise_positive_defaults_and_round_trips(tmp_path, monkeypatch):
    fresh = AppConfig()
    assert [cal.clockwise_positive for cal in fresh.gimbals] == [True, True, True, True]
    path = tmp_path / "hmi.json"
    path.write_text(
        json.dumps({"gimbals": [{"lead_mm": "75", "pulses_per_rev": "51200", "reduction_ratio": "2.5"}]}),
        encoding="utf-8",
    )
    monkeypatch.setenv("GIMBAL_CONFIG_PATH", str(path))
    loaded = load_config()
    assert loaded.gimbals[0].clockwise_positive is True
    loaded.gimbals[0].clockwise_positive = False
    loaded.gimbals[1].clockwise_positive = True
    save_config(loaded)
    again = load_config()
    assert again.gimbals[0].clockwise_positive is False
    assert again.gimbals[1].clockwise_positive is True
    assert json.loads(path.read_text(encoding="utf-8"))["gimbals"][0]["clockwise_positive"] is False


def test_calibration_save_sends_clockwise_positive_false(tmp_path, monkeypatch):
    monkeypatch.setenv("GIMBAL_CONFIG_PATH", str(tmp_path / "hmi.json"))
    from gimbal_hmi.app import CalibrationDialog, GimbalApp

    app = GimbalApp()
    try:
        dialog = CalibrationDialog(app, app.cards[0])
        dialog.geometry("640x420")
        dialog.update_idletasks()
        dialog.update()
        assert dialog.direction_var.get() == SERVO_DIRECTION_CW
        save_bottom = dialog.save_button.winfo_rooty() + dialog.save_button.winfo_height()
        assert save_bottom <= dialog.winfo_rooty() + dialog.winfo_height() + 4
        labels = []

        def walk(widget) -> None:
            try:
                labels.append(str(widget.cget("text")))
            except Exception:
                pass
            for child in widget.winfo_children():
                walk(child)

        walk(dialog)
        assert "取消" in labels
        assert "保存" in labels
        dialog.direction_var.set(SERVO_DIRECTION_CCW)
        dialog.save()
        assert app.config.gimbals[0].clockwise_positive is False
        log = app.log.text.get("1.0", "end")
        assert '"clockwise_positive": false' in log
        saved = json.loads((tmp_path / "hmi.json").read_text(encoding="utf-8"))
        assert saved["gimbals"][0]["clockwise_positive"] is False
    finally:
        app.destroy()


def test_sim_servo_counts_follow_clockwise_positive():
    lines = []
    link = SimLink(lines.append)
    link.armed = True
    link.calibration[0] = {
        "target_reg": 128,
        "zero_counts": 1000,
        "counts_per_rev": 3600,
        "clockwise_positive": False,
    }
    link.send({"cmd": "servo", "gimbal": 1, "op": "angle", "theta_deg": 90})
    ack = json.loads(lines[-1])
    assert ack["counts"] == theta_to_counts(90, 1000, 3600, clockwise_positive=False) == 100
    link.calibration[0]["clockwise_positive"] = True
    link.send({"cmd": "servo", "gimbal": 1, "op": "angle", "theta_deg": 90})
    ack = json.loads(lines[-1])
    assert ack["counts"] == 1900
