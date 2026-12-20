import json
import os
from pathlib import Path

_config_path = Path("/tmp/gimbal-hmi-test-config.json")
os.environ["GIMBAL_CONFIG_PATH"] = str(_config_path)
_config_path.unlink(missing_ok=True)

from gimbal_hmi.app import (
    LOG_LINE_KEEP,
    LOG_LINE_MAX,
    SERVO_SPEED_DIALOG_HINT,
    SERVO_SPEED_HINT,
    STEPPER_BG,
    CalibrationDialog,
    ConfirmDialog,
    GimbalApp,
)
from gimbal_hmi.presence import build_devices_event


def test_distance_mode_updates_four_gimbals_without_hardware():
    app = GimbalApp()
    try:
        assert len(app.cards) == 4
        assert [card.cget("text").strip().split()[0] for card in app.cards] == ["G1", "G2", "G3", "G4"]
        card = app.cards[0]
        card.l_var.set("100")
        card.d_var.set("50")
        card.compute_from_gap()
        assert card.geometry_ok
        assert abs(float(card.theta_var.get()) - 30) < 1e-6
        assert card.canvas.find_all()
        card.send_distance()
        log = app.log.text.get("1.0", "end")
        assert "未连接" in log
        app.connect_sim()
        card.send_distance()
        log = app.log.text.get("1.0", "end")
        assert "uncalibrated" in log
        assert "30" in log
        app.arm()
        assert "已解锁" in app.conn_var.get()
        visible = app.conn_var.get() + "\n" + app.log.text.get("1.0", "end")
        for child in app.winfo_children():
            visible += "\n" + str(child)
        def collect(widget):
            chunks = []
            try:
                chunks.append(str(widget.cget("text")))
            except Exception:
                pass
            for item in widget.winfo_children():
                chunks.extend(collect(item))
            return chunks
        visible += "\n".join(collect(app))
        assert "解锁" in visible
        assert "武装" not in visible
        assert "脚本" in visible
        assert "到位模式" in visible
        assert "运行" in visible and "中止" in visible
    finally:
        app.destroy()


def _texts(widget):
    chunks = []
    try:
        chunks.append(str(widget.cget("text")))
    except Exception:
        pass
    for child in widget.winfo_children():
        chunks.extend(_texts(child))
    return chunks


def test_cards_separate_motors_and_keep_status_visible():
    app = GimbalApp()
    try:
        app.update_idletasks()
        app.update()
        for card in app.cards:
            text = "\n".join(_texts(card))
            assert "直线导轨 / 步进" in text
            assert "摇臂 / 舵机" in text
            assert "运动到距零点 mm" in text
            assert "左有限位回零" in text
            assert "左归零方向" in text
            assert "当前位置: 未归零" in text
            assert "下发距离模式" in text
            assert "回零位" in text
            assert "开启两端限位" not in text
            assert "绝对位置" not in text
            assert "本台组合" in text
            assert "校准" in text
            assert "1–200" in text
            assert "速度 RPM" not in text
            assert card.acc_var.get() == "20"
            assert card.mm_s_var.get() == "100"
            assert card.servo_speed_var.get() == ""
            assert SERVO_SPEED_HINT in text
            assert "10 慢" in text
            assert "留空不改" in text
            assert card.hint_label.cget("text").endswith("加减速度必须是 1–200。")
            bottom = card.status_label.winfo_rooty() + card.status_label.winfo_height()
            window_bottom = app.winfo_rooty() + app.winfo_height()
            assert card.status_label.winfo_height() > 8
            # 设计高度 1760。屏幕更矮时窗口会被夹小，状态行仍在布局里，但不能要求它落在可见区域内。
            if app.winfo_height() >= 1700:
                assert bottom <= window_bottom
        dialog = CalibrationDialog(app, app.cards[0])
        dialog.update()
        body = "\n".join(_texts(dialog))
        assert "直线导轨 / 步进" in body
        assert "摇臂 / 舵机" in body
        assert SERVO_SPEED_DIALOG_HINT in body
        assert "10慢" in body
        assert "0最大" in body
        assert dialog.vars["lead_mm"].get() == "75"
        assert dialog.vars["pulses_per_rev"].get() == "51200"
        assert dialog.vars["reduction_ratio"].get() == "2.5"
        dialog.vars["reduction_ratio"].set("5")
        assert dialog.vars["lead_mm"].get() == "75"
        assert abs(float(dialog.vars["counts_per_mm"].get()) - (51200 * 5 / 75)) < 1e-6
        dialog.vars["reduction_ratio"].set("0")
        assert dialog.vars["counts_per_mm"].get() == ""
        assert "大于 0" in dialog.ratio_hint.get()
        dialog.vars["reduction_ratio"].set("2.5")
        assert "导程 75 mm/圈" in card.rail_var.get()
        assert "减速比 2.5" in card.rail_var.get()
        assert "1706.666" in card.rail_var.get()
        assert dialog.vars["target_reg"].get() == "128"
        assert dialog.vars["torque_reg"].get() == "129"
        assert dialog.vars["position_reg"].get() == "257"
        assert dialog.vars["lock_reg"].get() == "133"
        assert dialog.vars["fault_reset_reg"].get() == "134"
        assert dialog.vars["counts_per_rev"].get() == "4096"
        assert dialog.vars["servo_station"].get() == "11"
        assert dialog.vars["zero_counts"].get() == ""
        assert "恢复默认地址" in body
        assert "待实机核对" not in body
        dialog.vars["target_reg"].set("40")
        dialog.vars["zero_counts"].set("1500")
        dialog.vars["servo_station"].set("31")
        dialog.fill_reference()
        assert dialog.vars["target_reg"].get() == "128"
        assert dialog.vars["zero_counts"].get() == "1500"
        assert dialog.vars["servo_station"].get() == "31"
        dialog.fill_4096()
        assert dialog.vars["counts_per_rev"].get() == "4096"
        assert dialog.vars["servo_station"].get() == "11"
        assert dialog.vars["zero_counts"].get() == "1500"
        dialog.update_idletasks()
        dialog.update()
        save_bottom = dialog.save_button.winfo_rooty() + dialog.save_button.winfo_height()
        window_bottom = dialog.winfo_rooty() + dialog.winfo_height()
        assert dialog.save_button.winfo_height() > 8
        assert dialog.winfo_rooty() <= dialog.save_button.winfo_rooty()
        assert save_bottom <= window_bottom + 4
        assert dialog.winfo_height() <= int(dialog.winfo_screenheight() * 0.85) + 8
        dialog.destroy()
        confirm = ConfirmDialog(app, "设置零位", "只确认这一台")
        labels = _texts(confirm)
        assert "确定" in labels
        assert "取消" in labels
        assert "OK" not in labels
        confirm.destroy()
    finally:
        app.destroy()


def test_calibration_read_shows_sim_position_without_overwriting_zero():
    app = GimbalApp()
    try:
        app.connect_sim()
        dialog = CalibrationDialog(app, app.cards[0])
        dialog.update()
        assert "从设备读取" in "\n".join(_texts(dialog))
        assert "用作 θ0" in "\n".join(_texts(dialog))
        assert dialog.vars["zero_counts"].get() == ""
        dialog.read_from_device()
        report = dialog.read_report.get()
        assert "模拟" in report
        assert "1000" in report
        assert "257" in report
        assert "0x2A" in report or "42" in report
        assert "不能从设备自动填入" in report
        assert dialog.vars["zero_counts"].get() == ""
        assert str(dialog.use_zero_button.cget("state")) == "normal"
        dialog.apply_position_as_zero()
        assert dialog.vars["zero_counts"].get() == "1000"
        dialog.destroy()
        app.cards[1].show_platform("absent")
        blocked = CalibrationDialog(app, app.cards[1])
        blocked.read_from_device()
        assert "未接入" in blocked.read_report.get()
        assert blocked.pending_position is None
        blocked.destroy()
    finally:
        app.destroy()


def test_sim_servo_return_zero_sends_angle_zero():
    app = GimbalApp()
    try:
        card = app.cards[0]
        card.return_servo_zero()
        assert "未连接" in card.status.get()
        app.connect_sim()
        card.return_servo_zero()
        assert "请先解锁" in card.status.get()
        app.arm()
        card.cal.target_reg = "128"
        card.cal.zero_counts = "1000"
        card.cal.counts_per_rev = "4096"
        card.return_servo_zero()
        assert "请先设置零位" in card.status.get()
        card.cal.zero_set = True
        card.return_servo_zero()
        log = app.log.text.get("1.0", "end")
        assert '"op": "angle"' in log or '"op":"angle"' in log
        assert '"theta_deg": 0' in log or '"theta_deg":0' in log
        assert '"counts": 1000' in log or '"counts":1000' in log
        assert "2048" not in card.status.get()
        assert card.theta_var.get() == "0"
        app.cards[1].show_platform("absent")
        app.cards[1].cal.target_reg = "128"
        app.cards[1].cal.zero_counts = "1000"
        app.cards[1].cal.counts_per_rev = "4096"
        app.cards[1].cal.zero_set = True
        app.cards[1].return_servo_zero()
        assert "未接入" in app.cards[1].status.get()
    finally:
        app.destroy()


def test_distance_refuses_counts_past_one_turn():
    app = GimbalApp()
    try:
        app.connect_sim()
        app.arm()
        card = app.cards[0]
        card.cal.zero_counts = "3739"
        card.cal.counts_per_rev = "4096"
        card.cal.clockwise_positive = True
        card.l_var.set("100")
        card.d_var.set("20")
        card.send_distance()
        assert "4344" in card.status.get()
        assert "0–4095" in card.status.get()
        assert "标定" in card.status.get()
        assert '"op": "distance"' not in app.log.text.get("1.0", "end")
    finally:
        app.destroy()
    app = GimbalApp()
    try:
        app.connect_sim()
        app.arm()
        card = app.cards[0]
        card.acc_var.set("20")
        assert card.acc_var.get() == "20"
        card.mm_s_var.set("10")
        card.home_limit(2)
        assert card.position_var.get() == "当前位置: 0.0 mm"
        assert card.rail_homed
        card.acc_var.set("20")
        card.target_mm_var.set("30")
        card.mm_s_var.set("10")
        card.move_to_position()
        log = app.log.text.get("1.0", "end")
        assert '"op": "abs_mm"' in log or '"op":"abs_mm"' in log
        assert '"direction": "away"' in log or '"direction":"away"' in log
        assert card.position_var.get() == "当前位置: 0.0 mm"
        card._complete_pending_arrival(card._arrive_token)
        assert card.position_var.get() == "当前位置: 30.0 mm"
        assert "离开零点" in card.status.get()
        assert "请先解锁" not in card.status.get()
        card.rail_homed = False
        card.target_mm_var.set("40")
        card.move_to_position()
        assert "零点未知" in card.status.get()
        card.mm_s_var.set("80")
        card.home_limit(2)
        assert "50 mm/s" in card.status.get()
        assert '"speed_rpm": 100' in app.log.text.get("1.0", "end") or '"speed_rpm":100' in app.log.text.get("1.0", "end")
        card.mm_s_var.set("")
        card.home_limit(2)
        assert "大于 0" in card.status.get()
        card.rail_homed = True
        app.cards[1].show_platform("absent")
        app.cards[1].rail_homed = True
        app.cards[1].acc_var.set("20")
        app.cards[1].target_mm_var.set("30")
        app.cards[1].mm_s_var.set("10")
        app.cards[1].move_to_position()
        assert "未接入" in app.cards[1].status.get()
    finally:
        app.destroy()


def test_connected_devices_lock_absent_and_fault_cards():
    app = GimbalApp()
    try:
        app.update_idletasks()
        assert "已连接设备" in "\n".join(_texts(app))
        assert "刷新设备" in "\n".join(_texts(app))
        app.connect_sim()
        app.sim_online[1].set(False)
        app.sim_online[3].set(False)
        app.refresh_devices()
        app.update_idletasks()
        assert app.station_labels[1].cget("text") == "1 在线"
        assert app.station_labels[11].cget("text") == "11 在线"
        assert app.station_labels[2].cget("text") == "2 未接入"
        assert app.station_labels[14].cget("text") == "14 未接入"
        assert app.station_labels[1].cget("bg") == STEPPER_BG
        assert app.cards[0].platform_state == "online"
        assert app.cards[1].platform_state == "absent"
        assert app.cards[1].presence_locked
        assert str(app.cards[1].motion_buttons[0].cget("state")) == "disabled"
        assert str(app.cards[0].motion_buttons[0].cget("state")) == "normal"
        app.send({"cmd": "stepper", "gimbal": 2, "op": "stop"})
        assert "G2 未接入" not in app.cards[1].status.get()
        assert '"op": "stop"' in app.log.text.get("1.0", "end") or '"op":"stop"' in app.log.text.get("1.0", "end")
        app.cards[0].show_platform("fault")
        app.send({"cmd": "estop"})
        assert "已锁定" not in app.cards[0].status.get()
        assert '"cmd": "estop"' in app.log.text.get("1.0", "end") or '"cmd":"estop"' in app.log.text.get("1.0", "end")
        fault = build_devices_event({1: "online", 11: "offline", 2: "offline", 12: "offline", 3: "online", 13: "online", 4: "online", 14: "online"})
        app.apply_devices(fault)
        assert app.cards[0].platform_state == "fault"
        assert "异常" in app.cards[0].presence_var.get()
        assert str(app.cards[0].motion_buttons[0].cget("state")) == "disabled"
        assert app.station_labels[1].cget("text") == "1 在线"
        assert app.station_labels[11].cget("text") == "11 异常"
        app.send({"cmd": "servo", "gimbal": 1, "op": "set_center"})
        assert "已锁定" in app.cards[0].status.get()
    finally:
        app.destroy()


def test_set_center_readback_saves_zero_counts():
    app = GimbalApp()
    try:
        app.connect_sim()
        app.arm()
        card = app.cards[0]
        card.cal.zero_counts = "3739"
        card.cal.zero_set = False
        card.issue_set_center()
        assert card.cal.zero_counts == "2048"
        assert card.cal.zero_set is True
        assert "中位写入完成，读回当前位置 = 2048" in card.status.get()
        saved = json.loads(_config_path.read_text(encoding="utf-8"))
        assert saved["gimbals"][0]["zero_counts"] == "2048"
        assert saved["gimbals"][0]["zero_set"] is True
        log = app.log.text.get("1.0", "end")
        assert '"op": "set_center"' in log or '"op":"set_center"' in log
        card._awaiting_center = True
        card.note_center_read(
            {"evt": "reg_read", "ok": True, "station": 11, "reg": 257, "values": [3739]}
        )
        assert card.cal.zero_counts == "3739"
        assert "舵机寄存器可能未生效" in card.status.get()
        assert "3739" in card.status.get()
    finally:
        app.destroy()


def test_use_as_zero_writes_center_instead_of_copying_the_old_count(monkeypatch):
    app = GimbalApp()
    try:
        dialog = CalibrationDialog(app, app.cards[0])
        dialog.pending_position = 3739
        dialog.vars["zero_counts"].set("1500")
        dialog.use_as_zero()
        assert "请先连接并解锁" in dialog.read_report.get()
        assert dialog.vars["zero_counts"].get() == "1500"
        app.connect_sim()
        dialog.use_as_zero()
        assert "请先连接并解锁" in dialog.read_report.get()
        assert dialog.vars["zero_counts"].get() == "1500"
        app.arm()
        monkeypatch.setattr(ConfirmDialog, "ask", classmethod(lambda cls, parent, title, body: True))
        dialog.use_as_zero()
        assert dialog.vars["zero_counts"].get() == "2048"
        assert app.cards[0].cal.zero_counts == "2048"
        assert app.cards[0].cal.zero_set is True
        assert "中位写入完成，读回当前位置 = 2048" in dialog.read_report.get()
        assert "3739" not in dialog.vars["zero_counts"].get()
        dialog.destroy()
    finally:
        app.destroy()


def test_log_keeps_only_the_recent_lines():
    app = GimbalApp()
    try:
        for index in range(LOG_LINE_MAX + 40):
            app._write_log(f"line-{index}")
        text = app.log.text.get("1.0", "end")
        lines = [line for line in text.splitlines() if line]
        assert len(lines) <= LOG_LINE_MAX
        assert f"line-{LOG_LINE_MAX + 39}" in text
        assert "line-0" not in text
    finally:
        app.destroy()
