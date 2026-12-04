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
    "source": "SM2924BLMB 磁编码 Modbus-RTU 内存表，工作参考，尚待 C002 实机核对",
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
    reference_filled: bool = False


@dataclass
class AppConfig:
    crc_high_first: bool = False
    use_sm2924_reference: bool = False
    can_tx_id: str = "0x1000"
    can_reply_id: str = "0x6C"
    silence_ms: str = "5"
    servo_baud: str = "115200"
    cdc_baud: str = "115200"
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
        can_tx_id=str(raw.get("can_tx_id", "0x1000")),
        can_reply_id=str(raw.get("can_reply_id", "0x6C")),
        silence_ms=str(raw.get("silence_ms", "5")),
        servo_baud=str(raw.get("servo_baud", "115200")),
        cdc_baud=str(raw.get("cdc_baud", "115200")),
        gimbals=gimbals[:4],
    )


def save_config(config: AppConfig) -> None:
    path = config_path()
    path.parent.mkdir(parents=True, exist_ok=True)
    payload = asdict(config)
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
