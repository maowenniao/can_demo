from gimbal_hmi.bus_quality import LEVEL_COLORS, BusQuality
from gimbal_hmi.presence import build_devices_event


def _ok(rtt_at: int | None = None) -> dict:
    return {"evt": "reg_read", "ok": True, "station": 1, "fc": 4, "reg": 42, "values": [1, 0]}


def test_gray_when_disconnected_or_waiting_for_the_first_sample():
    quality = BusQuality()
    assert quality.level == "gray"
    assert quality.text() == "● 485 未连接"
    quality.connect()
    assert quality.level == "gray"
    assert quality.text() == "● 485 待检测"
    quality.disconnect()
    quality.observe(_ok(), now_ms=10)
    assert quality.level == "gray"
    assert quality.text() == "● 485 未连接"


def test_good_link_is_green_and_shows_rtt():
    quality = BusQuality()
    quality.connect()
    quality.note_outbound(1_000)
    quality.observe(_ok(), now_ms=1_016)
    assert quality.level == "green"
    assert quality.text() == "● 485 良好 · 成功率 100% · 16 ms"
    assert quality.consecutive_errors == 0


def test_occasional_timeout_is_yellow_and_three_timeouts_are_red():
    quality = BusQuality()
    quality.connect()
    for _ in range(8):
        quality.observe(_ok())
    quality.observe({"evt": "err", "ok": False, "code": "modbus_timeout", "msg": "这一笔没有等到应答"})
    quality.observe({"evt": "reg_read", "ok": False, "code": "modbus_timeout", "msg": "这一笔没有等到应答"})
    assert quality.level == "yellow"
    assert quality.consecutive_errors == 2
    assert quality.text() == "● 485 波动 · 成功率 80% · 超时 2"

    failed = BusQuality()
    failed.connect()
    for _ in range(3):
        failed.observe({"evt": "err", "ok": False, "code": "modbus_timeout", "msg": "这一笔没有等到应答"})
    assert failed.level == "red"
    assert failed.text() == "● 485 异常 · 连续超时 3"

    low = BusQuality()
    low.connect()
    for _ in range(4):
        low.observe(_ok())
    for _ in range(2):
        low.observe({"evt": "err", "ok": False, "code": "crc", "msg": "CRC 校验失败"})
    assert low.success_percent == 67
    assert low.level == "red"
    assert "成功率 67%" in low.text()


def test_successes_after_timeouts_return_to_green():
    quality = BusQuality()
    quality.connect()
    for _ in range(3):
        quality.observe({"evt": "err", "ok": False, "code": "modbus_timeout", "msg": "这一笔没有等到应答"})
    assert quality.level == "red"
    for _ in range(20):
        quality.observe(_ok())
    assert quality.level == "green"
    assert quality.consecutive_errors == 0
    assert quality.text().startswith("● 485 良好 · 成功率 100%")


def test_business_reject_and_absent_scan_do_not_lower_quality():
    quality = BusQuality()
    quality.connect()
    for _ in range(5):
        quality.observe(_ok())
    quality.observe({"evt": "err", "ok": False, "code": "not_armed", "msg": "请先解锁"})
    quality.observe({"evt": "err", "ok": False, "code": "counts_range", "msg": "目标计数 4344 超出舵机有效范围 0–4095"})
    quality.observe({"evt": "err", "ok": False, "code": "not_homed", "msg": "请先做左有限位回零"})
    quality.observe({"evt": "err", "ok": False, "code": "platform_offline", "msg": "G2 未接入，不下发"})
    absent = build_devices_event({1: "online", 11: "online", 2: "offline", 12: "offline", 3: "offline", 13: "offline", 4: "offline", 14: "offline"})
    quality.observe(absent)
    assert quality.level == "green"
    assert quality.success_percent == 100
    assert quality.offline_alert is False
    assert quality.consecutive_errors == 0


def test_previously_online_station_dropping_is_red_until_traffic_recovers():
    quality = BusQuality()
    quality.connect()
    quality.observe(build_devices_event({1: "online", 11: "online"}))
    assert quality.level == "gray"
    dropped = build_devices_event({1: "offline", 11: "offline"})
    quality.observe(dropped)
    assert quality.offline_alert is True
    assert quality.level == "red"
    assert quality.text() == "● 485 异常 · 设备掉线"
    for _ in range(20):
        quality.observe(_ok())
    assert quality.offline_alert is False
    assert quality.level == "green"


def test_badge_color_follows_the_live_link():
    from gimbal_hmi.app import GimbalApp

    app = GimbalApp()
    try:
        assert app.bus_quality_var.get() == "● 485 未连接"
        assert app.bus_lamp.itemcget(app.bus_lamp_id, "fill") == LEVEL_COLORS["gray"]
        app.connect_sim()
        assert app.bus_quality_var.get() == "● 485 待检测"
        app.send({"cmd": "stepper", "gimbal": 1, "op": "read_pos"})
        assert "485 良好" in app.bus_quality_var.get()
        assert app.bus_lamp.itemcget(app.bus_lamp_id, "fill") == LEVEL_COLORS["green"]
        app.send({"cmd": "servo", "gimbal": 1, "op": "angle", "theta_deg": 10})
        assert "485 良好" in app.bus_quality_var.get()
        app.disconnect()
        assert app.bus_quality_var.get() == "● 485 未连接"
        assert app.bus_quality.level == "gray"
    finally:
        app.destroy()
