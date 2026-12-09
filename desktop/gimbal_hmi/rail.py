"""直线导轨换算。

导程 75 mm/圈由 Chong 于 2026-12-07 确认。电机到丝杠的减速比没有说明，按 1:1。
若实际有减速，导程和转速都要改。每圈计数沿用界面里已有的手册值 51200，不另设细分。
"""

from __future__ import annotations

import math
from fractions import Fraction

LEAD_MM_PER_REV = 75
HANDBOOK_COUNTS_PER_REV = 51200
RAIL_MIN_MM = 0.0
RAIL_MAX_MM = 2000.0
# 减速比未说明，按 1:1。若有减速需改。
ASSUMED_REDUCTION = "1:1"


def counts_per_mm(pulses_per_rev: float, lead_mm_per_rev: float = LEAD_MM_PER_REV) -> float:
    if pulses_per_rev <= 0 or lead_mm_per_rev <= 0:
        raise ValueError("每圈脉冲和导程必须大于 0")
    return pulses_per_rev / lead_mm_per_rev


def rpm_from_mm_s(
    mm_per_s: float,
    *,
    counts_per_mm_value: float | None = None,
    counts_per_rev: float | None = None,
    lead_mm_per_rev: float = LEAD_MM_PER_REV,
) -> float:
    """mm/s 到电机 RPM。1:1 时 RPM = mm/s / 导程 * 60 = mm/s * 0.8（导程 75）。

    若同时有 counts/mm 和每圈计数，则 RPM = mm/s * counts_per_mm * 60 / counts_per_rev。
    在 counts/mm = 每圈计数 / 75 时，两式相同。
    """
    if (
        counts_per_mm_value is not None
        and counts_per_rev is not None
        and counts_per_mm_value > 0
        and counts_per_rev > 0
    ):
        return mm_per_s * counts_per_mm_value * 60.0 / counts_per_rev
    return mm_per_s * 60.0 / lead_mm_per_rev


def bus_rpm(exact_rpm: float) -> int:
    """Modbus 速度字段是整数 RPM。先按精确比值算出转速，再四舍五入到整数。"""
    return int(round(exact_rpm))


def format_counts_per_mm(pulses_per_rev: float, lead_mm_per_rev: float) -> str:
    """给界面看的比值。51200/75 保持为 2048/3 的浮点，不收成 682 或 683。"""
    ratio = Fraction(str(pulses_per_rev)) / Fraction(str(lead_mm_per_rev))
    return format(float(ratio), ".16g")


def handbook_counts_per_mm() -> float:
    return counts_per_mm(HANDBOOK_COUNTS_PER_REV, LEAD_MM_PER_REV)


def plan_rail_move(
    mm_text: str,
    mm_per_s_text: str,
    *,
    acc: float | None,
    direction: int,
    counts_per_mm_value: float | None,
    pulses_per_rev: float | None,
    homed: bool,
    armed: bool,
    platform_state: str,
) -> tuple[dict | None, str | None]:
    """把「运动到距零点多少毫米」收成现有的 abs_mm。不新编减速比或寄存器。

    速度用 rpm_from_mm_s。导程 75 mm/圈、1:1 时就是 mm/s × 0.8。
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
        return None, "速度 mm/s 需要是数字。导程 75 mm/圈时 RPM = mm/s × 0.8"
    if not math.isfinite(mm_per_s):
        return None, "速度 mm/s 需要是数字。导程 75 mm/圈时 RPM = mm/s × 0.8"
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
    if direction not in (0, 1):
        return None, "方向只能是 0 正转或 1 反转"
    return (
        {
            "mm": mm,
            "speed_rpm": speed,
            "acc": int(acc),
            "direction": direction,
            "counts": mm * counts_per_mm_value,
        },
        None,
    )
