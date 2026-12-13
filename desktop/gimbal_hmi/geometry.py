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


def parse_servo_speed(text: str) -> tuple[int | None, str | None]:
    """舵机速度是寄存器 131 的原始整数，不是 RPM。

    留空表示这次不写速度。0 表示最大速度。非法文本返回说明，不换算成转速。
    """
    stripped = str(text).strip()
    if stripped == "":
        return None, None
    if not stripped.isascii() or not stripped.isdigit() or int(stripped) > 65535:
        return None, "舵机速度须是 0–65535 的整数。0 表示寄存器 131 的最大速度，留空则这次不改速度。"
    return int(stripped), None


def plan_servo_return_zero(
    *,
    connected: bool,
    armed: bool,
    platform_state: str,
    zero_set: bool,
    target_reg: float | int | None,
    zero_counts: float | int | None,
    counts_per_rev: float | int | None,
) -> tuple[dict | None, str | None]:
    """回到项目零位 θ = 0°。目标计数就是这一台的 θ0，不使用 2048。

    下发的是已有绝对位置写入。帧里没有转向字段。
    """
    if not connected:
        return None, "未连接，回零位不会下发"
    if not armed:
        return None, "请先解锁"
    if platform_state == "absent":
        return None, "该平台未接入，不能回零位"
    if platform_state == "fault":
        return None, "该平台接线或站号异常，已锁定，不能回零位"
    reg = _whole_register(target_reg)
    try:
        per_rev = None if counts_per_rev is None else float(counts_per_rev)
    except (TypeError, ValueError):
        per_rev = None
    if reg is None or zero_counts is None or per_rev is None or not per_rev > 0:
        return None, "目标寄存器、θ0 计数或每圈计数未配置，不下发"
    if not zero_set:
        return None, "请先设置零位。回零位是运动到 θ = 0°，不是把当前位置写成中位"
    try:
        counts = theta_to_counts(0, float(zero_counts), float(counts_per_rev))
    except (TypeError, ValueError):
        return None, "目标寄存器、θ0 计数或每圈计数未配置，不下发"
    if counts < 0 or counts > 65535:
        return None, "换算后的寄存器值超出 0–65535"
    limited = servo_target_message(counts, float(zero_counts), per_rev)
    if limited:
        return None, limited
    return {"theta_deg": 0, "counts": counts, "target_reg": reg}, None


def _whole_register(value: float | int | None) -> int | None:
    if value is None or isinstance(value, bool):
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    if not number.is_integer() or not 0 <= number <= 65535:
        return None
    return int(number)


def servo_target_message(counts: int, zero_counts: float, counts_per_rev: float) -> str | None:
    """舵机有效计数是 0 到每圈计数减 1。默认每圈 4096 时上限是 4095。"""
    limit = int(counts_per_rev) - 1
    if limit < 0:
        limit = 0
    if 0 <= counts <= limit:
        return None
    return (
        f"目标计数 {counts} 超出舵机有效范围 0–{limit}（当前零位 {int(zero_counts)} 靠近上限），"
        "请到「标定」里切换「舵机运动方向」，或重新机械对中并把零位设在 2048 附近"
    )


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
