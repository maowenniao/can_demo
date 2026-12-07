"""直线导轨换算。

导程 75 mm/圈由 Chong 于 2026-12-07 确认。电机到丝杠的减速比没有说明，按 1:1。
若实际有减速，导程和转速都要改。每圈计数沿用界面里已有的手册值 51200，不另设细分。
"""

from __future__ import annotations

from fractions import Fraction

LEAD_MM_PER_REV = 75
HANDBOOK_COUNTS_PER_REV = 51200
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
