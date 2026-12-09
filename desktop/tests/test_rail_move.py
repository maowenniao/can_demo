from gimbal_hmi.rail import HANDBOOK_COUNTS_PER_REV, LEAD_MM_PER_REV, counts_per_mm, plan_rail_move

RATIO = counts_per_mm(HANDBOOK_COUNTS_PER_REV, LEAD_MM_PER_REV)


def _plan(mm: str, speed: str = "10", **overrides):
    args = dict(
        acc=20,
        direction=0,
        counts_per_mm_value=RATIO,
        pulses_per_rev=float(HANDBOOK_COUNTS_PER_REV),
        homed=True,
        armed=True,
        platform_state="online",
    )
    args.update(overrides)
    return plan_rail_move(mm, speed, **args)


def test_move_converts_mm_with_existing_ratio_and_speed():
    planned, reason = _plan("30", "10")
    assert reason is None
    assert planned is not None
    assert planned["mm"] == 30
    assert planned["speed_rpm"] == 8
    assert planned["counts"] == 30 * (51200 / 75)
    assert planned["counts"] == 20480
    decimal, decimal_reason = _plan("30.5", "2.5")
    assert decimal_reason is None
    assert decimal is not None
    assert decimal["mm"] == 30.5
    assert decimal["speed_rpm"] == 2


def test_move_rejects_non_numeric_and_out_of_travel():
    for text in ("", "三十", "30mm", "nan"):
        planned, reason = _plan(text)
        assert planned is None
        assert reason is not None and "数字" in reason
    for text in ("-0.1", "-1", "2000.1", "2001"):
        planned, reason = _plan(text)
        assert planned is None
        assert reason is not None and "0–2000" in reason
    zero, zero_reason = _plan("0")
    end, end_reason = _plan("2000")
    assert zero_reason is None and zero is not None and zero["mm"] == 0
    assert end_reason is None and end is not None and end["mm"] == 2000


def test_move_refuses_offline_fault_locked_and_unknown_zero():
    offline, offline_reason = _plan("30", platform_state="absent")
    fault, fault_reason = _plan("30", platform_state="fault")
    locked, locked_reason = _plan("30", armed=False)
    lost, lost_reason = _plan("30", homed=False)
    assert offline is None and offline_reason is not None and "未接入" in offline_reason
    assert fault is None and fault_reason is not None and "异常" in fault_reason
    assert locked is None and locked_reason == "请先解锁"
    assert lost is None and lost_reason is not None and "零点未知" in lost_reason
    assert "武装" not in " ".join(item or "" for item in (offline_reason, fault_reason, locked_reason, lost_reason))
