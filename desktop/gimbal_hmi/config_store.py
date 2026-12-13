"""界面标定存在用户目录，不写进仓库。实测项仍用空字符串表示还没标定。"""

from __future__ import annotations

import json
import os
from dataclasses import asdict, dataclass, field
from pathlib import Path

# 2026-12-11 实机内存表：固件 2008，舵机版本 2003，发布日期 2022-07-15。
# 地址 10 是 ID，11 是波特率（值 2 = 115200），13/14 是角度限制 0–4095，
# 403 是角度分辨率（值 1，所以一圈 4096）。128 目标位置，129 扭矩开关，
# 133 锁标志，134 故障复位，257 当前位置。
SERVO_DIRECTION_CW = "顺时针为正（角度增大计数加）"
SERVO_DIRECTION_CCW = "逆时针为正（角度增大计数减）"
SERVO_STATIONS = ("11", "12", "13", "14")
SERVO_MEMORY_NOTE = (
    "舵机默认值来自实机内存表（固件 2008，舵机版本 2003，发布日期 2022-07-15）。"
    "G1–G4 站号 11、12、13、14。每圈 4096。"
    "目标位置 128，扭矩开关 129，运行速度 131，当前位置 257，锁标志 133，故障复位 134。"
    "这些格可以改。θ0、臂长、间隙和角度仍要按台测量。"
)
SM2924_REFERENCE = {
    "target_reg": "128",
    "torque_reg": "129",
    "speed_reg": "131",
    "position_reg": "257",
    "lock_reg": "133",
    "fault_reset_reg": "134",
    "counts_per_rev": "4096",
    "source": SERVO_MEMORY_NOTE,
}


@dataclass
class GimbalCal:
    arm_length_mm: str = ""
    gap_mm: str = ""
    theta_deg: str = ""
    pulses_per_rev: str = "51200"
    lead_mm: str = "75"
    reduction_ratio: str = "2.5"
    servo_station: str = ""
    zero_counts: str = ""
    counts_per_rev: str = ""
    target_reg: str = ""
    torque_reg: str = ""
    position_reg: str = ""
    counts_per_mm: str = ""
    lock_reg: str = ""
    fault_reset_reg: str = ""
    speed_reg: str = ""
    mm_per_s: str = ""
    servo_speed: str = ""
    zero_set: bool = False
    clockwise_positive: bool = True
    reference_filled: bool = False


@dataclass
class AppConfig:
    crc_high_first: bool = False
    use_sm2924_reference: bool = False
    servo_baud: str = "115200"
    cdc_baud: str = "115200"
    com_voltage_note: str = ""
    gimbals: list[GimbalCal] = field(default_factory=lambda: default_gimbals())


def config_path() -> Path:
    """用户配置。冻结后的程序也不能写到 PyInstaller 的 _MEIPASS 临时目录。"""
    override = os.environ.get("GIMBAL_CONFIG_PATH")
    if override:
        return Path(override)
    return Path.home() / ".config" / "dual-axis-gimbal" / "hmi.json"


def _blank(value: object) -> bool:
    return value is None or not str(value).strip()


def ensure_servo_defaults(cal: GimbalCal, index: int) -> None:
    """空白的站号、每圈计数和寄存器地址用实机内存表。已经写过的值保持原样。"""
    if _blank(cal.servo_station) and 0 <= index < len(SERVO_STATIONS):
        cal.servo_station = SERVO_STATIONS[index]
    for key, value in (
        ("counts_per_rev", SM2924_REFERENCE["counts_per_rev"]),
        ("target_reg", SM2924_REFERENCE["target_reg"]),
        ("torque_reg", SM2924_REFERENCE["torque_reg"]),
        ("position_reg", SM2924_REFERENCE["position_reg"]),
        ("lock_reg", SM2924_REFERENCE["lock_reg"]),
        ("fault_reset_reg", SM2924_REFERENCE["fault_reset_reg"]),
        ("speed_reg", SM2924_REFERENCE["speed_reg"]),
    ):
        if _blank(getattr(cal, key)):
            setattr(cal, key, value)


def prepare_gimbal(cal: GimbalCal, index: int) -> GimbalCal:
    ensure_rail_defaults(cal)
    ensure_servo_defaults(cal, index)
    if not isinstance(cal.clockwise_positive, bool):
        cal.clockwise_positive = True
    return cal


def default_gimbals() -> list[GimbalCal]:
    return [prepare_gimbal(GimbalCal(), index) for index in range(4)]


def ensure_rail_defaults(cal: GimbalCal) -> None:
    """空的导程、每圈脉冲和减速比用 75、51200 和 2.5。counts/mm 一律按这三项重算。

    不再保留手填或旧版本写下的 counts/mm。没有减速比字段的旧文件按 2.5。
    """
    from gimbal_hmi.rail import (
        HANDBOOK_COUNTS_PER_REV,
        LEAD_MM_PER_REV,
        MOTOR_REVS_PER_SCREW_REV,
        counts_text_from_inputs,
    )

    if not cal.lead_mm.strip():
        cal.lead_mm = str(LEAD_MM_PER_REV)
    if not cal.pulses_per_rev.strip():
        cal.pulses_per_rev = str(HANDBOOK_COUNTS_PER_REV)
    if not cal.reduction_ratio.strip():
        cal.reduction_ratio = str(MOTOR_REVS_PER_SCREW_REV)
    if not cal.mm_per_s.strip():
        cal.mm_per_s = "100"
    text, _error = counts_text_from_inputs(cal.pulses_per_rev, cal.lead_mm, cal.reduction_ratio)
    cal.counts_per_mm = text or ""


def load_config() -> AppConfig:
    path = config_path()
    if not path.exists():
        return AppConfig()
    raw = json.loads(path.read_text(encoding="utf-8"))
    gimbals = [GimbalCal(**item) for item in raw.get("gimbals", [])]
    while len(gimbals) < 4:
        gimbals.append(GimbalCal())
    config = AppConfig(
        crc_high_first=bool(raw.get("crc_high_first", False)),
        use_sm2924_reference=bool(raw.get("use_sm2924_reference", False)),
        servo_baud=str(raw.get("servo_baud", "115200")),
        cdc_baud=str(raw.get("cdc_baud", "115200")),
        com_voltage_note=str(raw.get("com_voltage_note", "")),
        gimbals=gimbals[:4],
    )
    for index, cal in enumerate(config.gimbals):
        prepare_gimbal(cal, index)
    return config


def save_config(config: AppConfig) -> None:
    path = config_path()
    path.parent.mkdir(parents=True, exist_ok=True)
    payload = asdict(config)
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
