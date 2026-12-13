"""直线导轨换算。

导程 75 mm/圈是丝杆一圈，Chong 于 2026-12-07 确认，不改成 30。
2026-12-11 确认同步带：小齿轮在电机上，大齿轮在丝杆上，传动比 2.5。
电机转 2.5 圈，丝杆转 1 圈。51200 计数仍是电机 1 圈。
"""

from __future__ import annotations

import math
from fractions import Fraction

LEAD_MM_PER_REV = 75
HANDBOOK_COUNTS_PER_REV = 51200
# 电机转几圈，丝杆转 1 圈。Chong 2026-12-11 确认。
MOTOR_REVS_PER_SCREW_REV = 2.5
RAIL_MIN_MM = 0.0
RAIL_MAX_MM = 2000.0
HOMING_MAX_MM_S = 50.0
# PD57S1 协议没有 DIR/EN 限位电平寄存器。灯只按回零结果和已知位置推算。
LEFT_LIMIT_MM = 1.0
RIGHT_LIMIT_MM = 1999.0
ARRIVAL_MARGIN_MS = 250
DEFAULT_RAIL_MM_S = 100.0
# 运动过程中读 0x2A 的间隔。只在固件已经把相对运动发出去之后读，不插入回零状态机。
LIMIT_POLL_MS = 250
LIMIT_SETTLE_MM = 1.0
HOME_STATUS_REG = 0x96


def rail_mm_per_motor_rev(
    lead_mm_per_rev: float = LEAD_MM_PER_REV,
    motor_revs_per_screw_rev: float = MOTOR_REVS_PER_SCREW_REV,
) -> float:
    """丝杆导程除以减速比。75 / 2.5 = 30 mm，是电机转一圈时导轨走过的距离。"""
    if lead_mm_per_rev <= 0 or motor_revs_per_screw_rev <= 0:
        raise ValueError("导程和减速比必须大于 0")
    return lead_mm_per_rev / motor_revs_per_screw_rev


def counts_per_mm(
    pulses_per_rev: float,
    lead_mm_per_rev: float = LEAD_MM_PER_REV,
    motor_revs_per_screw_rev: float = MOTOR_REVS_PER_SCREW_REV,
) -> float:
    if pulses_per_rev <= 0:
        raise ValueError("每圈脉冲和导程必须大于 0")
    return pulses_per_rev / rail_mm_per_motor_rev(lead_mm_per_rev, motor_revs_per_screw_rev)


def rpm_from_mm_s(
    mm_per_s: float,
    *,
    counts_per_mm_value: float | None = None,
    counts_per_rev: float | None = None,
    lead_mm_per_rev: float = LEAD_MM_PER_REV,
    motor_revs_per_screw_rev: float = MOTOR_REVS_PER_SCREW_REV,
) -> float:
    """mm/s 到电机 RPM。导程 75、减速比 2.5 时，电机每圈 30 mm，RPM = mm/s × 2。

    若同时有 counts/mm 和每圈计数，则 RPM = mm/s × counts_per_mm × 60 / 每圈计数。
    在 counts/mm = 51200 / 30 时，两式相同。
    """
    if (
        counts_per_mm_value is not None
        and counts_per_rev is not None
        and counts_per_mm_value > 0
        and counts_per_rev > 0
    ):
        return mm_per_s * counts_per_mm_value * 60.0 / counts_per_rev
    return mm_per_s * 60.0 / rail_mm_per_motor_rev(lead_mm_per_rev, motor_revs_per_screw_rev)


def bus_rpm(exact_rpm: float) -> int:
    """Modbus 速度字段是整数 RPM。先按精确比值算出转速，再四舍五入到整数。"""
    return int(round(exact_rpm))


def plan_homing_speed(
    mm_per_s_text: str,
    *,
    counts_per_mm_value: float | None,
    pulses_per_rev: float | None,
) -> tuple[dict | None, str | None]:
    """回零和校准共用「速度 mm/s」，并封顶 50 mm/s。

    不超过 50 时按填写值换算。超过 50 时按 50 mm/s 换算。
    默认导程 75 mm、减速比 2.5 时，50 mm/s 是 100 RPM。
    换算结果必须落在 1–6000 RPM。空、非数字或不大于 0 时拒绝。
    """
    try:
        requested = float(str(mm_per_s_text).strip())
    except (TypeError, ValueError):
        return None, "回零速度 mm/s 需要是大于 0 的数字"
    if not math.isfinite(requested) or requested <= 0:
        return None, "回零速度 mm/s 需要是大于 0 的数字"
    capped = requested > HOMING_MAX_MM_S
    used = HOMING_MAX_MM_S if capped else requested
    speed = bus_rpm(
        rpm_from_mm_s(
            used,
            counts_per_mm_value=counts_per_mm_value,
            counts_per_rev=pulses_per_rev,
        )
    )
    if not 1 <= speed <= 6000:
        return None, f"由 mm/s 换算的回零转速 {speed} 超出 1–6000 RPM"
    return (
        {
            "requested_mm_per_s": requested,
            "mm_per_s": used,
            "speed_rpm": speed,
            "capped": capped,
        },
        None,
    )


def format_counts_per_mm(
    pulses_per_rev: float,
    lead_mm_per_rev: float,
    motor_revs_per_screw_rev: float = MOTOR_REVS_PER_SCREW_REV,
) -> str:
    """给界面看的比值。51200 / 30 保持为 5120/3，不收成 1707 或 1706。"""
    ratio = Fraction(str(pulses_per_rev)) * Fraction(str(motor_revs_per_screw_rev)) / Fraction(str(lead_mm_per_rev))
    return format(float(ratio), ".16g")


def counts_text_from_inputs(pulses: str, lead: str, reduction: str) -> tuple[str | None, str | None]:
    """counts/mm = 每圈脉冲 × 减速比 / 导程。三项缺一或不是正数时不算。"""

    def positive(text: str) -> float | None:
        try:
            value = float(str(text).strip())
        except (TypeError, ValueError):
            return None
        if not math.isfinite(value) or value <= 0:
            return None
        return value

    pulse_value = positive(pulses)
    lead_value = positive(lead)
    reduction_value = positive(reduction)
    if pulse_value is None or lead_value is None or reduction_value is None:
        return None, "减速比、导程和每圈脉冲都要是大于 0 的数字，才能计算 counts/mm"
    return format_counts_per_mm(pulse_value, lead_value, reduction_value), None


def handbook_counts_per_mm() -> float:
    return counts_per_mm(HANDBOOK_COUNTS_PER_REV, LEAD_MM_PER_REV, MOTOR_REVS_PER_SCREW_REV)


def plan_rail_move(
    mm_text: str,
    mm_per_s_text: str,
    *,
    acc: float | None,
    counts_per_mm_value: float | None,
    pulses_per_rev: float | None,
    homed: bool,
    armed: bool,
    platform_state: str,
    direction: int | None = None,
) -> tuple[dict | None, str | None]:
    """把「运动到距零点多少毫米」收成现有的 abs_mm。减速比用已确认的 2.5，不另编寄存器。

    速度用 rpm_from_mm_s。导程 75 mm/圈、减速比 2.5 时就是 mm/s × 2。
    行程 0–2000 mm 先在这里挡住；固件对 abs_mm 还有同一段软限位。
    """
    if platform_state == "absent":
        return None, "该平台未接入，不能运动到指定位置"
    if platform_state == "fault":
        return None, "该平台接线或站号异常，已锁定，不能运动到指定位置"
    if not armed:
        return None, "请先解锁"
    if not homed:
        return None, "请先做左有限位回零或本台校准，零点未知"
    try:
        mm = float(str(mm_text).strip())
    except (TypeError, ValueError):
        return None, "距零点的位置需要是数字，可以带小数"
    if not math.isfinite(mm):
        return None, "距零点的位置需要是数字，可以带小数"
    if mm < RAIL_MIN_MM or mm > RAIL_MAX_MM:
        return None, "目标必须在 0–2000 mm。0 是左限位零点，2000 是右限位"
    if counts_per_mm_value is None or counts_per_mm_value <= 0:
        return None, "导程/counts_per_mm 未标定，不能把毫米换成计数"
    try:
        mm_per_s = float(str(mm_per_s_text).strip())
    except (TypeError, ValueError):
        return None, "速度 mm/s 需要是数字。转速按这一台的导程和减速比换算"
    if not math.isfinite(mm_per_s):
        return None, "速度 mm/s 需要是数字。转速按这一台的导程和减速比换算"
    if mm_per_s < 0:
        return None, "速度 mm/s 不能为负"
    speed = bus_rpm(
        rpm_from_mm_s(
            mm_per_s,
            counts_per_mm_value=counts_per_mm_value,
            counts_per_rev=pulses_per_rev,
        )
    )
    if not 0 <= speed <= 6000:
        return None, f"由 mm/s 换算的转速 {speed} 超出 0–6000 RPM"
    if acc is None or not 1 <= acc <= 200:
        return None, "正常运行加减速度须为 1–200。0 是直接启动，不下发。"
    return (
        {
            "mm": mm,
            "speed_rpm": speed,
            "acc": int(acc),
            "counts": mm * counts_per_mm_value,
        },
        None,
    )


def inferred_limit_lamps(*, connected: bool, homed: bool, position_mm: float | None) -> tuple[str, str]:
    """左灯、右灯。取值是 inactive、standby、active。

    未连接或未归零时两灯都灭。已归零后，位置不超过 1 mm 点亮左灯，
    不少于 1999 mm 点亮右灯，其余行程两灯保持暗绿色待机。
    """
    if not connected or not homed:
        return ("inactive", "inactive")
    if position_mm is not None and position_mm <= LEFT_LIMIT_MM:
        return ("active", "standby")
    if position_mm is not None and position_mm >= RIGHT_LIMIT_MM:
        return ("standby", "active")
    return ("standby", "standby")


def arrival_delay_ms(*, distance_mm: float, mm_per_s: float | None) -> int:
    """按行程和速度估算到位时间，并加上加减速余量。速度未知时按 100 mm/s。"""
    speed = DEFAULT_RAIL_MM_S
    if mm_per_s is not None and math.isfinite(mm_per_s) and mm_per_s > 0:
        speed = mm_per_s
    travel_ms = abs(distance_mm) / speed * 1000.0
    return int(math.ceil(travel_ms)) + ARRIVAL_MARGIN_MS
