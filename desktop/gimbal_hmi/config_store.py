"""界面标定存在用户目录，不写进仓库。空字符串表示尚未标定。"""

from __future__ import annotations

import json
import os
from dataclasses import asdict, dataclass, field
from pathlib import Path

# SM2924BLMB 公开内存表里的地址。只在操作者点名加载时填入，并标成待实机核对。
SM2924_REFERENCE = {
    "target_reg": "128",
    "torque_reg": "129",
    "speed_reg": "131",
    "position_reg": "257",
    "lock_reg": "133",
    "fault_reset_reg": "134",
    "source": "SM2924BLMB 工作参考，尚待 C002 实机核对。40134 锁标志=DEC 133，40135 故障复位=DEC 134。置中写 4，不是地址 40 写 128。",
}


@dataclass
class GimbalCal:
    arm_length_mm: str = ""
    gap_mm: str = ""
    theta_deg: str = ""
    pulses_per_rev: str = ""
    lead_mm: str = ""
    servo_station: str = ""
    zero_counts: str = ""
    counts_per_rev: str = ""
    target_reg: str = ""
    torque_reg: str = ""
    position_reg: str = ""
    counts_per_mm: str = ""
    lock_reg: str = ""
    fault_reset_reg: str = ""
    zero_set: bool = False
    reference_filled: bool = False


@dataclass
class AppConfig:
    crc_high_first: bool = False
    use_sm2924_reference: bool = False
    servo_baud: str = "115200"
    cdc_baud: str = "115200"
    com_voltage_note: str = ""
    gimbals: list[GimbalCal] = field(default_factory=lambda: [GimbalCal() for _ in range(4)])


def config_path() -> Path:
    override = os.environ.get("GIMBAL_CONFIG_PATH")
    if override:
        return Path(override)
    return Path.home() / ".config" / "dual-axis-gimbal" / "hmi.json"


def load_config() -> AppConfig:
    path = config_path()
    if not path.exists():
        return AppConfig()
    raw = json.loads(path.read_text(encoding="utf-8"))
    gimbals = [GimbalCal(**item) for item in raw.get("gimbals", [])]
    while len(gimbals) < 4:
        gimbals.append(GimbalCal())
    return AppConfig(
        crc_high_first=bool(raw.get("crc_high_first", False)),
        use_sm2924_reference=bool(raw.get("use_sm2924_reference", False)),
        servo_baud=str(raw.get("servo_baud", "115200")),
        cdc_baud=str(raw.get("cdc_baud", "115200")),
        com_voltage_note=str(raw.get("com_voltage_note", "")),
        gimbals=gimbals[:4],
    )


def save_config(config: AppConfig) -> None:
    path = config_path()
    path.parent.mkdir(parents=True, exist_ok=True)
    payload = asdict(config)
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
