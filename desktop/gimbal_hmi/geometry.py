"""舷机摇臂距离模式。θ 为顺时针 0–90°。"""

from __future__ import annotations

import math


def theta_deg_from_gap(arm_length_mm: float, gap_mm: float) -> float:
    if not arm_length_mm > 0:
        raise ValueError("臂长 l 必须大于 0")
    if gap_mm < 0 or gap_mm > arm_length_mm:
        raise ValueError("剩余间隙 d 必须在 0 与臂长 l 之间")
    argument = 1.0 - (gap_mm / arm_length_mm)
    argument = max(-1.0, min(1.0, argument))
    return math.degrees(math.asin(argument))


def gap_mm_from_theta(arm_length_mm: float, theta_deg: float) -> float:
    if not arm_length_mm > 0:
        raise ValueError("臂长 l 必须大于 0")
    if theta_deg < 0 or theta_deg > 90:
        raise ValueError("θ 必须在顺时针 0–90°")
    return arm_length_mm * (1.0 - math.sin(math.radians(theta_deg)))


def theta_to_counts(
    theta_deg: float,
    zero_counts: float,
    counts_per_rev: float,
    clockwise_positive: bool = True,
) -> int:
    if theta_deg < 0 or theta_deg > 90:
        raise ValueError("θ 必须在顺时针 0–90°")
    if not counts_per_rev > 0:
        raise ValueError("每圈计数必须大于 0，且要由标定填入")
    delta = theta_deg / 360.0 * counts_per_rev
    if not clockwise_positive:
        delta = -delta
    return int(round(zero_counts + delta))
