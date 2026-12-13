import json

from gimbal_hmi.app import LIMIT_LAMP_COLORS, LIMIT_NOTE, GimbalApp
from gimbal_hmi.rail import inferred_limit_lamps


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
        assert card.position_var.get() == "当前位置: 1000.0 mm"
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
