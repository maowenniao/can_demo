import os
from pathlib import Path

os.environ["GIMBAL_CONFIG_PATH"] = str(Path("/tmp/gimbal-hmi-test-config.json"))

from gimbal_hmi.app import CalibrationDialog, ConfirmDialog, GimbalApp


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
            assert "本台组合" in text
            assert "校准" in text
            assert "1–200" in text
            assert card.hint_label.cget("text").endswith("加减速度必须是 1–200。")
            bottom = card.status_label.winfo_rooty() + card.status_label.winfo_height()
            window_bottom = app.winfo_rooty() + app.winfo_height()
            assert card.status_label.winfo_height() > 8
            assert bottom <= window_bottom
        dialog = CalibrationDialog(app, app.cards[0])
        dialog.update()
        body = "\n".join(_texts(dialog))
        assert "直线导轨 / 步进" in body
        assert "摇臂 / 舵机" in body
        assert dialog.vars["lead_mm"].get() == "75"
        assert dialog.vars["pulses_per_rev"].get() == "51200"
        assert abs(float(dialog.vars["counts_per_mm"].get()) - (51200 / 75)) < 1e-9
        assert "导程 75 mm/圈" in card.rail_var.get()
        assert "682.666" in card.rail_var.get()
        assert dialog.vars["target_reg"].get() == ""
        assert dialog.winfo_height() + 8 >= dialog.winfo_reqheight()
        dialog.destroy()
        confirm = ConfirmDialog(app, "设置零位", "只确认这一台")
        labels = _texts(confirm)
        assert "确定" in labels
        assert "取消" in labels
        assert "OK" not in labels
        confirm.destroy()
    finally:
        app.destroy()
