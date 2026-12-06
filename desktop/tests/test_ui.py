import os
from pathlib import Path

os.environ["GIMBAL_CONFIG_PATH"] = str(Path("/tmp/gimbal-hmi-test-config.json"))

from gimbal_hmi.app import GimbalApp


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
    finally:
        app.destroy()
