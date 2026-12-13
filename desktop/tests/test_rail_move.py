from fractions import Fraction

from gimbal_hmi.config_store import GimbalCal, ensure_rail_defaults
from gimbal_hmi.rail import (
    HANDBOOK_COUNTS_PER_REV,
    LEAD_MM_PER_REV,
    MOTOR_REVS_PER_SCREW_REV,
    counts_per_mm,
    counts_text_from_inputs,
    format_counts_per_mm,
    plan_rail_move,
    rpm_from_mm_s,
)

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


def test_belt_ratio_keeps_lead_75_and_exact_fraction():
    assert LEAD_MM_PER_REV == 75
    assert MOTOR_REVS_PER_SCREW_REV == 2.5
    assert HANDBOOK_COUNTS_PER_REV == 51200
    assert Fraction(51200) * Fraction("2.5") / Fraction(75) == Fraction(5120, 3)
    ratio = counts_per_mm(51200, 75)
    assert ratio == 51200 / 30
    assert format_counts_per_mm(51200, 75) != "1707"
    assert format_counts_per_mm(51200, 75) != "1706"
    assert "1706.666" in format_counts_per_mm(51200, 75)
    assert rpm_from_mm_s(10) == 20
    kept = GimbalCal(lead_mm="75", pulses_per_rev="51200", counts_per_mm=format(51200 / 75, ".16g"))
    ensure_rail_defaults(kept)
    assert kept.reduction_ratio == "2.5"
    assert abs(float(kept.counts_per_mm) - (51200 / 30)) < 1e-9
    fresh = GimbalCal(lead_mm="75", pulses_per_rev="51200", counts_per_mm="")
    ensure_rail_defaults(fresh)
    assert abs(float(fresh.counts_per_mm) - (51200 / 30)) < 1e-9


def test_speed_follows_the_gimbal_reduction_not_a_fixed_ratio():
    wider = counts_per_mm(51200, 75, 5)
    assert wider == 51200 / 15
    assert abs(rpm_from_mm_s(10, counts_per_mm_value=wider, counts_per_rev=51200) - 40) < 1e-6
    planned, reason = plan_rail_move(
        "30",
        "10",
        acc=20,
        direction=0,
        counts_per_mm_value=wider,
        pulses_per_rev=51200,
        homed=True,
        armed=True,
        platform_state="online",
    )
    assert reason is None
    assert planned is not None
    assert planned["speed_rpm"] == 40
    assert abs(planned["counts"] - 30 * (51200 / 15)) < 1e-6


def test_old_config_recomputes_counts_and_defaults_missing_reduction(tmp_path, monkeypatch):
    import json

    from gimbal_hmi.config_store import load_config

    path = tmp_path / "hmi.json"
    path.write_text(
        json.dumps(
            {
                "gimbals": [
                    {
                        "lead_mm": "75",
                        "pulses_per_rev": "51200",
                        "counts_per_mm": format(51200 / 75, ".16g"),
                    }
                ]
            }
        ),
        encoding="utf-8",
    )
    monkeypatch.setenv("GIMBAL_CONFIG_PATH", str(path))
    loaded = load_config()
    first = loaded.gimbals[0]
    assert first.reduction_ratio == "2.5"
    assert first.lead_mm == "75"
    assert abs(float(first.counts_per_mm) - (51200 / 30)) < 1e-9
    assert abs(float(first.counts_per_mm) - (51200 / 75)) > 1
    bad = GimbalCal(lead_mm="75", pulses_per_rev="51200", reduction_ratio="0", counts_per_mm="682.6666666666666")
    ensure_rail_defaults(bad)
    assert bad.counts_per_mm == ""
    empty, error = counts_text_from_inputs("51200", "75", "")
    assert empty is None and error is not None and "大于 0" in error


def test_move_converts_mm_with_existing_ratio_and_speed():
    planned, reason = _plan("30", "10")
    assert reason is None
    assert planned is not None
    assert planned["mm"] == 30
    assert planned["speed_rpm"] == 20
    assert planned["counts"] == 30 * (51200 / 30)
    assert planned["counts"] == 51200
    decimal, decimal_reason = _plan("30.5", "2.5")
    assert decimal_reason is None
    assert decimal is not None
    assert decimal["mm"] == 30.5
    assert decimal["speed_rpm"] == 5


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


def test_homing_speed_caps_at_50_mm_s_and_rejects_bad_input():
    from gimbal_hmi.rail import HOMING_MAX_MM_S, plan_homing_speed

    assert HOMING_MAX_MM_S == 50.0
    as_written, reason = plan_homing_speed(
        "10",
        counts_per_mm_value=51200 / 30,
        pulses_per_rev=51200,
    )
    assert reason is None and as_written is not None
    assert as_written["capped"] is False
    assert as_written["speed_rpm"] == 20
    exact, exact_reason = plan_homing_speed(
        "50",
        counts_per_mm_value=51200 / 30,
        pulses_per_rev=51200,
    )
    assert exact_reason is None and exact is not None
    assert exact["capped"] is False
    assert exact["speed_rpm"] == 100
    capped, capped_reason = plan_homing_speed(
        "80",
        counts_per_mm_value=51200 / 30,
        pulses_per_rev=51200,
    )
    assert capped_reason is None and capped is not None
    assert capped["capped"] is True
    assert capped["mm_per_s"] == 50
    assert capped["speed_rpm"] == 100
    for text in ("", "快", "0", "-1", "nan"):
        planned, bad = plan_homing_speed(text, counts_per_mm_value=51200 / 30, pulses_per_rev=51200)
        assert planned is None
        assert bad is not None and "大于 0" in bad
