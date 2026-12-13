import json

from gimbal_hmi.app import LIMIT_LAMP_COLORS, LIMIT_NOTE, GimbalApp
from gimbal_hmi.rail import inferred_limit_lamps
from gimbal_hmi.script import Pending


def _lamp(card, side: str) -> str:
    canvas = card.left_limit_canvas if side == "left" else card.right_limit_canvas
    oval = card.left_limit_oval if side == "left" else card.right_limit_oval
    state = card.left_limit_state if side == "left" else card.right_limit_state
    assert canvas.itemcget(oval, "fill") == LIMIT_LAMP_COLORS[state]
    return state


def test_limit_lamps_follow_connection_and_known_position():
    assert inferred_limit_lamps(connected=False, homed=True, position_mm=0) == ("inactive", "inactive")
    assert inferred_limit_lamps(connected=True, homed=False, position_mm=0) == ("inactive", "inactive")
    assert inferred_limit_lamps(connected=True, homed=True, position_mm=0) == ("active", "standby")
    assert inferred_limit_lamps(connected=True, homed=True, position_mm=1.0) == ("active", "standby")
    assert inferred_limit_lamps(connected=True, homed=True, position_mm=1000) == ("standby", "standby")
    assert inferred_limit_lamps(connected=True, homed=True, position_mm=1999) == ("standby", "active")
    assert inferred_limit_lamps(connected=True, homed=True, position_mm=2000) == ("standby", "active")

    app = GimbalApp()
    try:
        card = app.cards[0]
        assert _has_note(card)
        assert _lamp(card, "left") == "inactive"
        assert _lamp(card, "right") == "inactive"
        app.connect_sim()
        card.refresh_limit_lamps()
        assert _lamp(card, "left") == "inactive"
        assert _lamp(card, "right") == "inactive"

        card.apply_homed({"evt": "homed", "ok": True, "pos_counts": 0, "gimbal": 1})
        assert card.position_var.get() == "当前位置: 0.0 mm"
        assert _lamp(card, "left") == "active"
        assert _lamp(card, "right") == "standby"

        card.apply_rail_move({"evt": "rail_move", "ok": True, "mm": 1000, "direction": "away"})
        assert card.position_var.get() == "当前位置: 0.0 mm"
        assert _lamp(card, "left") == "standby"
        assert _lamp(card, "right") == "standby"

        per_mm = float(card.cal.counts_per_mm)
        counts = int(round(2000 * per_mm))
        app._write_log(
            json.dumps(
                {
                    "evt": "reg_read",
                    "ok": True,
                    "gimbal": 1,
                    "station": 1,
                    "fc": 4,
                    "reg": 0x2A,
                    "values": [(counts >> 16) & 0xFFFF, counts & 0xFFFF],
                }
            )
        )
        assert abs(card.last_rail_mm - 2000) < 0.05
        assert _lamp(card, "left") == "standby"
        assert _lamp(card, "right") == "active"

        card.note_rail_position(0)
        assert _lamp(card, "left") == "active"
        app.disconnect()
        assert app.link is None
        assert card.rail_homed
        assert _lamp(card, "left") == "inactive"
        assert _lamp(card, "right") == "inactive"
    finally:
        app.destroy()


def _home_at_zero(app: GimbalApp):
    app.connect_sim()
    card = app.cards[0]
    card.mm_s_var.set("100")
    card.apply_homed({"evt": "homed", "ok": True, "pos_counts": 0, "gimbal": 1})
    assert _lamp(card, "left") == "active"
    return card


def test_leaving_left_limit_turns_the_lamp_off_immediately():
    app = GimbalApp()
    try:
        card = _home_at_zero(app)
        card.apply_rail_move(
            {
                "evt": "rail_move",
                "ok": True,
                "gimbal": 1,
                "mm": 500,
                "current_counts": 0,
                "target_counts": 500,
                "delta_counts": 500,
                "direction": "away",
            }
        )
        assert card.position_var.get() == "当前位置: 0.0 mm"
        assert _lamp(card, "left") == "standby"
        assert _lamp(card, "right") == "standby"
        assert card.pending_target_mm == 500
    finally:
        app.destroy()


def test_arrived_flag_moves_the_lamp_to_the_target_end():
    app = GimbalApp()
    try:
        card = _home_at_zero(app)
        card.apply_rail_move({"evt": "rail_move", "ok": True, "gimbal": 1, "mm": 2000, "delta_counts": 2000})
        assert _lamp(card, "right") == "standby"
        app._write_log(
            json.dumps(
                {"evt": "reg_read", "ok": True, "gimbal": 1, "station": 1, "fc": 4, "reg": 48, "values": [1]}
            )
        )
        assert card.position_var.get() == "当前位置: 2000.0 mm"
        assert _lamp(card, "left") == "standby"
        assert _lamp(card, "right") == "active"
        assert card.pending_target_mm is None
    finally:
        app.destroy()


def test_estimated_arrival_lights_the_target_limit_without_a_poll():
    app = GimbalApp()
    try:
        card = _home_at_zero(app)
        card.apply_rail_move({"evt": "rail_move", "ok": True, "gimbal": 1, "mm": 2000, "delta_counts": 2000})
        assert _lamp(card, "right") == "standby"
        card._complete_pending_arrival(card._arrive_token)
        assert card.position_var.get() == "当前位置: 2000.0 mm"
        assert _lamp(card, "right") == "active"
    finally:
        app.destroy()


def test_stop_estop_and_disconnect_cancel_the_estimated_arrival():
    app = GimbalApp()
    try:
        card = _home_at_zero(app)
        card.apply_rail_move({"evt": "rail_move", "ok": True, "gimbal": 1, "mm": 2000, "delta_counts": 2000})
        token = card._arrive_token
        card.send_stop()
        card._complete_pending_arrival(token)
        assert card.position_var.get() == "当前位置: 0.0 mm"
        assert _lamp(card, "right") == "standby"

        card.apply_rail_move({"evt": "rail_move", "ok": True, "gimbal": 1, "mm": 2000, "delta_counts": 2000})
        token = card._arrive_token
        app.estop()
        card._complete_pending_arrival(token)
        assert card.position_var.get() == "当前位置: 0.0 mm"
        assert _lamp(card, "right") != "active"

        card.apply_rail_move({"evt": "rail_move", "ok": True, "gimbal": 1, "mm": 2000, "delta_counts": 2000})
        token = card._arrive_token
        app.disconnect()
        card._complete_pending_arrival(token)
        assert card.pending_target_mm is None
        assert _lamp(card, "right") == "inactive"
        assert _lamp(card, "left") == "inactive"
    finally:
        app.destroy()


def test_live_position_read_overrides_the_estimate():
    app = GimbalApp()
    try:
        card = _home_at_zero(app)
        card.apply_rail_move({"evt": "rail_move", "ok": True, "gimbal": 1, "mm": 2000, "delta_counts": 2000})
        token = card._arrive_token
        per_mm = float(card.cal.counts_per_mm)
        counts = int(round(500 * per_mm))
        app._write_log(
            json.dumps(
                {
                    "evt": "reg_read",
                    "ok": True,
                    "gimbal": 1,
                    "station": 1,
                    "fc": 4,
                    "reg": 0x2A,
                    "values": [(counts >> 16) & 0xFFFF, counts & 0xFFFF],
                }
            )
        )
        assert abs(card.last_rail_mm - 500) < 0.05
        assert _lamp(card, "right") == "standby"
        card._complete_pending_arrival(token)
        assert abs(card.last_rail_mm - 500) < 0.05
        assert _lamp(card, "right") == "standby"
    finally:
        app.destroy()


def test_home_limit_turns_off_a_lit_right_lamp():
    app = GimbalApp()
    try:
        card = _home_at_zero(app)
        card.note_rail_position(2000)
        assert _lamp(card, "right") == "active"
        card.home_limit(2)
        assert card.position_var.get() == "当前位置: 2000.0 mm"
        assert _lamp(card, "right") == "standby"
        assert card.pending_target_mm is None
    finally:
        app.destroy()


def test_live_position_lights_the_right_limit_before_the_timer():
    app = GimbalApp()
    try:
        card = _home_at_zero(app)
        card.apply_rail_move({"evt": "rail_move", "ok": True, "gimbal": 1, "mm": 2000, "delta_counts": 2000})
        token = card._arrive_token
        assert _lamp(card, "right") == "standby"
        per_mm = float(card.cal.counts_per_mm)
        counts = int(round(1999 * per_mm))
        app._write_log(
            json.dumps(
                {
                    "evt": "reg_read",
                    "ok": True,
                    "gimbal": 1,
                    "station": 1,
                    "fc": 4,
                    "reg": 0x2A,
                    "values": [(counts >> 16) & 0xFFFF, counts & 0xFFFF],
                }
            )
        )
        assert abs(card.last_rail_mm - 1999) < 0.05
        assert _lamp(card, "right") == "active"
        card._complete_pending_arrival(token)
        assert abs(card.last_rail_mm - 1999) < 0.05
    finally:
        app.destroy()


def test_home_status_lights_the_left_lamp_as_soon_as_the_switch_is_found():
    app = GimbalApp()
    try:
        card = _home_at_zero(app)
        card.note_rail_position(2000)
        card.begin_homing()
        assert _lamp(card, "right") == "active"
        card._right_released = True
        card.refresh_limit_lamps()
        assert _lamp(card, "right") == "standby"
        app._write_log(
            json.dumps(
                {
                    "evt": "reg_read",
                    "ok": True,
                    "station": 1,
                    "fc": 4,
                    "reg": 0x96,
                    "values": [2],
                }
            )
        )
        assert card.position_var.get() == "当前位置: 0.0 mm"
        assert _lamp(card, "left") == "active"
        assert card._homing
    finally:
        app.destroy()


def test_position_poll_waits_while_the_script_owns_the_bus():
    app = GimbalApp()
    try:
        card = _home_at_zero(app)
        card._track_target = 500.0
        card._track_token = 7
        app.player.state = "running"
        app.player._inflight = Pending(0, "rail")
        before = app.log.text.get("1.0", "end")
        card._poll_position(7)
        assert app.log.text.get("1.0", "end") == before
        assert card._track_after_id is not None
        app.player._inflight = None
        card._poll_position(card._track_token)
        assert "read_pos" in app.log.text.get("1.0", "end")
    finally:
        app.destroy()


def test_reconnect_shows_the_limit_from_the_known_position():
    app = GimbalApp()
    try:
        card = _home_at_zero(app)
        card.note_rail_position(2000)
        app.disconnect()
        assert _lamp(card, "right") == "inactive"
        app.connect_sim()
        assert "2000" in card.position_var.get()
        assert _lamp(card, "right") == "active"
    finally:
        app.destroy()


def test_estop_read_skips_absent_axes_and_is_not_sent_immediately():
    app = GimbalApp()
    try:
        app.connect_sim()
        online = app.cards[0]
        absent = app.cards[1]
        online.show_platform("online")
        online.rail_homed = True
        absent.show_platform("absent")
        absent.rail_homed = True
        app.estop()
        log = app.log.text.get("1.0", "end")
        assert "read_pos" not in log
        absent._send_position_sample(absent._sample_token)
        assert "read_pos" not in app.log.text.get("1.0", "end")
        online._send_position_sample(online._sample_token)
        log = app.log.text.get("1.0", "end")
        reads = [line for line in log.splitlines() if "read_pos" in line]
        assert reads
        assert all('"gimbal": 2' not in line and '"gimbal":2' not in line for line in reads)
    finally:
        app.destroy()


def _has_note(card) -> bool:
    found = []

    def walk(widget) -> None:
        try:
            found.append(str(widget.cget("text")))
        except Exception:
            pass
        for child in widget.winfo_children():
            walk(child)

    walk(card)
    assert LIMIT_NOTE in found
    return True
