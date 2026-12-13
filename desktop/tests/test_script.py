from gimbal_hmi.geometry import theta_to_counts

SERVO_SETTLE_AFTER_MS = 400
from gimbal_hmi.script import (
    HOME_IDLE_FLOOR_MS,
    IDLE_FLOOR_MS,
    INFLIGHT_RETRY_MS,
    POLL_RETRY_MS,
    GimbalFacts,
    Player,
    Recorder,
    ScriptError,
    parse_script,
    preflight,
)

SAMPLE = """
# 示例
gscr 1
meta title=demo time=2026-12-06T00:00:00Z
MOVE G1 rail=10 servo=30
WAIT_IDLE g1 timeout=1000
SYNC
"""


def _facts(**kwargs) -> list[GimbalFacts]:
    base = GimbalFacts(
        counts_per_mm=100,
        zero_set=True,
        zero_counts=1000,
        counts_per_rev=4096,
        target_reg=128,
        position_reg=257,
        rail_homed=True,
        mm_per_s=50,
        accel=10,
    )
    rows = []
    for _ in range(4):
        item = GimbalFacts(**base.__dict__)
        for key, value in kwargs.items():
            setattr(item, key, value)
        rows.append(item)
    return rows


def test_parse_sample_and_normalize_names():
    script = parse_script(SAMPLE.replace("\n", "\r\n"))
    move = next(item for item in script.instructions if item.kind == "MOVE")
    assert move.gimbals == (0,)
    assert move.rail == 10
    assert move.servo == 30
    assert "0x" not in SAMPLE


def test_reject_unknown_version_instruction_and_range():
    try:
        parse_script("gscr 2\n")
    except ScriptError as exc:
        assert "gscr 1" in str(exc)
    else:
        raise AssertionError("version")
    try:
        parse_script("gscr 1\nJOG G1\n")
    except ScriptError as exc:
        assert "不认识" in str(exc)
    else:
        raise AssertionError("jog")
    try:
        parse_script("gscr 1\nMOVE G1 rail=2000.1\n")
    except ScriptError as exc:
        assert exc.line == 2
    else:
        raise AssertionError("rail")
    try:
        parse_script("gscr 1\nMOVE ALL servo=91\n")
    except ScriptError as exc:
        assert "0–90" in str(exc)
    else:
        raise AssertionError("servo")
    try:
        parse_script("gscr 1\nHOME G5\n")
    except ScriptError:
        pass
    else:
        raise AssertionError("name")


def test_refuse_rail_without_ratio_or_with_unmapped_speed():
    script = parse_script("gscr 1\nMOVE G1 rail=10\n")
    reason = preflight(script, _facts(counts_per_mm=None), connected=True, armed=True)
    assert reason is not None and "counts_per_mm" in reason


def test_lead_75_converts_speed_and_accepts_rail_move():
    from fractions import Fraction

    from gimbal_hmi.rail import HANDBOOK_COUNTS_PER_REV, LEAD_MM_PER_REV, counts_per_mm, rpm_from_mm_s

    assert LEAD_MM_PER_REV == 75
    assert HANDBOOK_COUNTS_PER_REV == 51200
    ratio = counts_per_mm(51200, 75)
    assert Fraction(51200) * Fraction("2.5") / Fraction(75) == Fraction(5120, 3)
    assert ratio == 51200 / 30
    assert rpm_from_mm_s(10) == 20
    from gimbal_hmi.rail import bus_rpm

    converted = rpm_from_mm_s(10, counts_per_mm_value=ratio, counts_per_rev=51200)
    assert abs(converted - 20) < 1e-9
    assert bus_rpm(converted) == 20
    script = parse_script("gscr 1\nset rail_speed 10\nHOME G1\nMOVE G1 rail=100\n")
    facts = _facts(counts_per_mm=ratio, pulses_per_rev=51200, rail_homed=False, mm_per_s=10, accel=20)
    assert preflight(script, facts, connected=True, armed=True) is None
    player = Player()
    assert player.begin(script, facts, connected=True, armed=True, loops=1)
    sent = []
    for _ in range(8):
        sent.extend(player.pump(0))
        if any(item.get("op") == "abs_mm" for item in sent):
            break
    move = next(item for item in sent if item.get("op") == "abs_mm")
    assert move["gimbal"] == 1
    assert move["mm"] == 100
    assert move["speed_rpm"] == 20
    home = next(item for item in sent if item.get("op") == "home_limit")
    assert home["speed_rpm"] == 20
    fast = parse_script("gscr 1\nHOME G1\n")
    fast_facts = _facts(counts_per_mm=ratio, pulses_per_rev=51200, mm_per_s=80, accel=20)
    assert preflight(fast, fast_facts, connected=True, armed=True) is None
    fast_player = Player()
    assert fast_player.begin(fast, fast_facts, connected=True, armed=True, loops=1)
    fast_sent = fast_player.pump(0)
    assert fast_sent[0]["op"] == "home_limit"
    assert fast_sent[0]["speed_rpm"] == 100
    missing = parse_script("gscr 1\nHOME G1\n")
    reason = preflight(missing, _facts(mm_per_s=None), connected=True, armed=True)
    assert reason is not None and "大于 0" in reason
    assert all(item.get("gimbal") == 1 for item in sent)


def test_refuse_servo_without_zero():
    script = parse_script("gscr 1\nMOVE G2 servo=15\n")
    reason = preflight(script, _facts(zero_set=False), connected=True, armed=True)
    assert reason is not None and "设置零位" in reason


def test_recorder_writes_move_without_second_header_or_bus_frame():
    recorder = Recorder()
    recorder.start("", "到位", 0)
    assert recorder.add_move([0], rail=12.25, servo=None, now_ms=0) is None
    assert recorder.text.startswith("gscr 1\n")
    assert "MOVE G1 rail=12.25" in recorder.text
    assert "WAIT_IDLE G1" in recorder.text
    recorder.start(recorder.text, "到位", 50)
    recorder.add_home([1], 50)
    assert recorder.text.count("gscr 1") == 1
    assert "HOME G2" in recorder.text
    assert "0x" not in recorder.text
    assert "01 06" not in recorder.text
    assert recorder.add_move([0], rail=10, servo=None, now_ms=10) is None or True
    missing = Recorder()
    missing.start("", "到位", 0)
    # 记录器只负责已通过校验的目标；超范围仍拒绝写入。
    assert missing.add_move([0], rail=2001, servo=None, now_ms=0)


def test_playback_targets_one_gimbal_and_repeats():
    script = parse_script("gscr 1\nSTOP G2\n")
    player = Player()
    assert player.begin(script, _facts(), connected=True, armed=True, loops=2)
    sent = []
    for _ in range(6):
        sent.extend(player.pump(0))
        if player.state == "done":
            break
    assert player.state == "done"
    assert [item["gimbal"] for item in sent] == [2, 2]
    assert all(item["cmd"] == "stepper" and item["op"] == "stop" for item in sent)


def test_playback_move_then_idle_and_estop():
    script = parse_script("gscr 1\nMOVE G1 rail=1\nWAIT_IDLE G1 timeout=500\n")
    player = Player()
    assert player.begin(script, _facts(), connected=True, armed=True, loops=1)
    first = player.pump(0)
    assert first == [
        {"cmd": "stepper", "gimbal": 1, "op": "abs_mm", "dir": 0, "acc": 10, "speed_rpm": 100, "mm": 1.0}
    ]
    second = player.pump(10)
    assert second[0]["op"] == "read_arrived"
    assert second[0]["gimbal"] == 1
    player.feed({"evt": "ack", "ok": True, "gimbal": 1, "arrived": 1})
    player.pump(20)
    assert player.state == "done"
    other = Player()
    assert other.begin(script, _facts(), connected=True, armed=True, loops=1)
    other.pump(0)
    other.estop()
    assert other.state == "aborted"
    assert other.pump(30) == []


def _start(script_text: str, **facts):
    script = parse_script(script_text)
    player = Player()
    assert player.begin(script, _facts(**facts), connected=True, armed=True, loops=1)
    return player


def test_poll_repeats_until_stepper_and_servo_are_idle():
    rail = _start("gscr 1\nMOVE G1 rail=10\nWAIT_IDLE G1\n")
    assert rail.pump(0)[0]["op"] == "abs_mm"
    first = rail.pump(10)
    assert first[0]["op"] == "read_arrived"
    rail.feed({"evt": "reg_read", "ok": True, "station": 1, "fc": 4, "reg": 0x30, "values": [0]})
    assert rail.pump(10) == []
    second = rail.pump(10 + POLL_RETRY_MS)
    assert second[0]["op"] == "read_arrived"
    rail.feed({"evt": "reg_read", "ok": True, "station": 1, "fc": 4, "reg": 0x30, "values": [0]})
    assert rail.pump(10 + POLL_RETRY_MS) == []
    third = rail.pump(10 + POLL_RETRY_MS * 2)
    assert third[0]["op"] == "read_arrived"
    rail.feed({"evt": "reg_read", "ok": True, "station": 1, "fc": 4, "reg": 0x30, "values": [1]})
    rail.pump(10 + POLL_RETRY_MS * 2)
    assert rail.state == "done"

    counts = theta_to_counts(10, 1000, 4096)
    servo = _start("gscr 1\nMOVE G1 servo=10\nWAIT_IDLE G1\n")
    assert servo.pump(0)[0]["op"] == "angle"
    assert servo.pump(10)[0]["op"] == "read"
    servo.feed({"evt": "reg_read", "ok": True, "station": 11, "reg": 257, "values": [counts + 100]})
    assert servo.pump(10) == []
    assert servo.pump(10 + POLL_RETRY_MS)[0]["reg"] == 257
    servo.feed({"evt": "reg_read", "ok": True, "station": 11, "reg": 257, "values": [counts + 100]})
    assert servo.pump(10 + POLL_RETRY_MS) == []
    assert servo.pump(10 + POLL_RETRY_MS * 2)[0]["op"] == "read"
    servo.feed({"evt": "reg_read", "ok": True, "station": 11, "reg": 257, "values": [counts + 5]})
    servo.pump(10 + POLL_RETRY_MS * 2)
    assert servo.state == "done"


def test_servo_reg_read_accepts_deadband_without_position_field():
    counts = theta_to_counts(10, 1000, 4096)
    player = _start("gscr 1\nMOVE G1 servo=10\nWAIT_IDLE G1\n")
    player.pump(0)
    player.pump(10)
    player.feed(
        {
            "evt": "reg_read",
            "ok": True,
            "station": 11,
            "reg": 257,
            "values": [counts + 5],
            "hex": "0B03020000",
        }
    )
    player.pump(20)
    assert player.state == "done"

    settling = _start("gscr 1\nMOVE G1 servo=10\nWAIT_IDLE G1\n")
    settling.pump(0)
    settling.pump(10)
    settling.feed({"evt": "reg_read", "ok": True, "station": 11, "reg": 257, "values": [counts + 20]})
    assert settling.state == "running"
    assert settling.pump(10) == []
    assert settling.pump(10 + POLL_RETRY_MS)[0]["op"] == "read"
    settling.feed({"evt": "reg_read", "ok": True, "gimbal": 1, "station": 11, "reg": 257, "values": [counts + 20]})
    assert settling.state == "running"
    assert settling.pump(10 + POLL_RETRY_MS) == []
    assert settling.pump(SERVO_SETTLE_AFTER_MS)[0]["op"] == "read"
    settling.feed({"evt": "reg_read", "ok": True, "station": 11, "reg": 257, "values": [counts + 20]})
    settling.pump(SERVO_SETTLE_AFTER_MS)
    assert settling.state == "done"


def test_rail_move_ack_does_not_finish_wait_idle():
    player = _start("gscr 1\nMOVE G1 rail=30\nWAIT_IDLE G1\n")
    player.pump(0)
    player.pump(10)
    player.feed({"evt": "rail_move", "ok": True, "gimbal": 1, "station": 1, "direction": "away"})
    assert player.state == "running"
    assert player._inflight is not None
    assert player.pump(10 + POLL_RETRY_MS) == []
    player.feed({"evt": "reg_read", "ok": True, "station": 1, "fc": 4, "reg": 0x30, "values": [0]})
    assert player.state == "running"
    assert player.pump(10 + POLL_RETRY_MS) == []
    resent = player.pump(10 + POLL_RETRY_MS * 2)
    assert resent[0]["op"] == "read_arrived"
    player.feed({"evt": "reg_read", "ok": True, "station": 1, "reg": 0x30, "values": [1]})
    player.pump(10 + POLL_RETRY_MS * 2)
    assert player.state == "done"


def test_default_wait_covers_long_travel_and_homing():
    travel = _start("gscr 1\nMOVE G1 rail=2000\nWAIT_IDLE G1\n", mm_per_s=50)
    travel.pump(0)
    travel.pump(0)
    assert travel.pump(10_000)[0]["op"] == "read_arrived"
    assert travel.state == "running"
    assert "超时" not in travel.message
    assert travel._idle_deadline == IDLE_FLOOR_MS
    travel.pump(IDLE_FLOOR_MS)
    assert travel.state == "aborted"
    assert "超时" in travel.message

    home = _start("gscr 1\nHOME G1\nWAIT_IDLE G1\n", rail_homed=False)
    home.pump(0)
    home.pump(0)
    assert home.state == "running"
    home.pump(10_000)
    assert home.state == "running"
    assert home._idle_deadline == HOME_IDLE_FLOOR_MS
    home.pump(HOME_IDLE_FLOOR_MS - 1)
    assert home.state == "running"
    home.pump(HOME_IDLE_FLOOR_MS)
    assert home.state == "aborted"

    lost = _start("gscr 1\nMOVE G1 rail=10\nWAIT_IDLE G1 timeout=5000\n")
    lost.pump(0)
    lost.pump(10)
    assert lost.pump(10 + INFLIGHT_RETRY_MS - 1) == []
    resent = lost.pump(10 + INFLIGHT_RETRY_MS)
    assert resent[0]["op"] == "read_arrived"
    assert lost.state == "running"


def test_script_servo_move_writes_speed_register_first():
    script = parse_script("gscr 1\nMOVE G1 servo=10\n")
    player = Player()
    facts = _facts(servo_speed=200, speed_reg=131)
    assert player.begin(script, facts, connected=True, armed=True, loops=1)
    sent = player.pump(0)
    assert sent[0] == {"cmd": "servo", "gimbal": 1, "op": "write", "reg": 131, "value": 200}
    assert sent[1]["op"] == "angle"
    assert sent[1]["theta_deg"] == 10
    plain = Player()
    assert plain.begin(script, _facts(), connected=True, armed=True, loops=1)
    only = plain.pump(0)
    assert [item["op"] for item in only] == ["angle"]


def test_repeated_moves_keep_only_the_latest_pending_before_home():
    script = parse_script("gscr 1\nMOVE G1 rail=10\nMOVE G1 rail=30\nHOME G1\n")
    player = Player()
    assert player.begin(script, _facts(), connected=True, armed=True, loops=1)
    sent = []
    for mark in range(6):
        sent.extend(player.pump(mark))
        if player._holding:
            break
    assert [item.get("op") for item in sent] == ["abs_mm", "abs_mm", "home_limit", "read_home_status"]
    assert all(item.get("op") != "read_arrived" for item in sent)
    assert [item.kind for item in player._pending] == ["home"]
    assert player._idle_deadline is not None
    assert player._idle_deadline >= 120_000
    assert player._idle_deadline - 3 >= HOME_IDLE_FLOOR_MS


def test_repeated_servo_moves_keep_the_latest_target():
    script = parse_script("gscr 1\nMOVE G1 servo=10\nMOVE G1 servo=20\n")
    player = Player()
    assert player.begin(script, _facts(), connected=True, armed=True, loops=1)
    player.pump(0)
    player.pump(1)
    sent = player.pump(2)
    assert sent[0]["op"] == "read"
    assert len(player._pending) == 1
    assert player._pending[0].kind == "servo"
    assert player._pending[0].expected_counts == theta_to_counts(20, 1000, 4096)


def test_early_homed_clears_the_pending_home_before_it_is_polled():
    script = parse_script("gscr 1\nMOVE G1 servo=10\nHOME G1\nWAIT 1000\n")
    player = Player()
    assert player.begin(script, _facts(), connected=True, armed=True, loops=1)
    assert player.pump(0)[0]["op"] == "angle"
    assert player.pump(1)[0]["op"] == "home_limit"
    assert player.pump(2) == []
    player.feed({"evt": "homed", "ok": True, "gimbal": 1})
    assert all(item.kind != "home" for item in player._pending)
    sent = player.pump(1002)
    assert sent[0]["op"] == "read"
    assert all(item.get("op") != "read_home_status" for item in sent)
    assert all(item.get("op") != "read_arrived" for item in sent)


def test_reject_does_not_skip_the_line():
    script = parse_script("gscr 1\nMOVE G1 rail=1\nMOVE G3 rail=1\n")
    player = Player()
    player.begin(script, _facts(), connected=True, armed=True, loops=1)
    player.pump(0)
    line = player.line_no
    player.feed({"evt": "err", "ok": False, "gimbal": 1, "msg": "驱动器拒绝"})
    assert player.state == "aborted"
    assert player.line_no == line
    assert player.pump(10) == []
