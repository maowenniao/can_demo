"""标定对话框里哪些项可以从设备只读回来。

寄存器地址来自 2026-12-11 的实机内存表。没有记载的寄存器不读。
"""

from __future__ import annotations

from gimbal_hmi.config_store import SM2924_REFERENCE

# 手册：读位置是功能码 0x04、寄存器 0x2A、数量 2。
STEPPER_POSITION_REG = 0x2A
STEPPER_POSITION_COUNT = 2
# 实机内存表的当前位置。未配置 position_reg 时只拿它做只读探测。
REFERENCE_POSITION_REG = int(SM2924_REFERENCE["position_reg"])


def read_block_reason(*, connected: bool, platform_state: str) -> str | None:
    if not connected:
        return "未连接，不能从设备读取"
    if platform_state == "absent":
        return "该平台未接入，不读取"
    if platform_state == "fault":
        return "该平台接线或站号异常，已锁定，不读取"
    return None


def field_notes() -> list[dict]:
    """每一项能不能自动填进标定格，以及原因。"""
    return [
        {
            "key": "pulses_per_rev",
            "title": "步进每圈脉冲",
            "auto": False,
            "reason": "手册规格是 51200，仓库没有记载可回读的每圈脉冲寄存器",
        },
        {
            "key": "lead_mm",
            "title": "导程 mm/圈",
            "auto": False,
            "reason": "机械参数，已确认为 75 mm/圈，不在设备寄存器里",
        },
        {
            "key": "counts_per_mm",
            "title": "counts/mm",
            "auto": False,
            "reason": "由每圈脉冲、丝杆导程 75 mm/圈和减速比 2.5 算出，不是设备里的寄存器",
        },
        {
            "key": "servo_station",
            "title": "舵机站号",
            "auto": False,
            "reason": "内存表地址 10 是 ID。这一格是总线站号，G1–G4 默认 11–14。读取不会把 ID 数值写入这一格",
        },
        {
            "key": "zero_counts",
            "title": "θ0 计数",
            "auto": False,
            "reason": "点「用作 θ0」会把当前位置写成舵机中位并读回保存，不会把这次读到的旧计数直接抄进 θ0",
        },
        {
            "key": "counts_per_rev",
            "title": "舵机每圈计数",
            "auto": False,
            "reason": "角度限制地址 13/14 为 0–4095，角度分辨率地址 403 为 1，默认每圈 4096。读取不会改写这一格",
        },
        {
            "key": "target_reg",
            "title": "目标位置寄存器",
            "auto": False,
            "reason": "这一格存的是地址。实机内存表确认 128。空白配置会填入该地址，读取不会改写它",
        },
        {
            "key": "torque_reg",
            "title": "扭矩寄存器",
            "auto": False,
            "reason": "这一格存的是地址。实机内存表确认 129。空白配置会填入该地址，读取不会改写它",
        },
        {
            "key": "speed_reg",
            "title": "运行速度寄存器",
            "auto": False,
            "reason": "这一格存的是地址。实机内存表确认 131。空白配置会填入该地址，读取不会改写它",
        },
        {
            "key": "position_reg",
            "title": "当前位置寄存器",
            "auto": False,
            "reason": "这一格存的是地址。实机内存表确认 257。空白配置会填入该地址，读取不会改写它",
        },
        {
            "key": "lock_reg",
            "title": "锁标志寄存器",
            "auto": False,
            "reason": "这一格存的是地址。实机内存表确认 133。空白配置会填入该地址，读取不会改写它",
        },
        {
            "key": "fault_reset_reg",
            "title": "故障复位寄存器",
            "auto": False,
            "reason": "这一格存的是地址。实机内存表确认 134。空白配置会填入该地址，读取不会改写它",
        },
    ]


def servo_position_probe(position_reg_text: str) -> dict:
    text = (position_reg_text or "").strip()
    if text:
        try:
            reg = int(text, 0)
        except ValueError:
            reg = None
        if reg is not None and 0 <= reg <= 65535:
            return {
                "reg": reg,
                "fc": 3,
                "count": 1,
                "reference": False,
                "source": f"已配置的当前位置寄存器 {reg}，功能码 0x03",
            }
    return {
        "reg": REFERENCE_POSITION_REG,
        "fc": 3,
        "count": 1,
        "reference": True,
        "source": "实机内存表地址 257，功能码 0x03",
    }


def stepper_position_probe() -> dict:
    return {
        "reg": STEPPER_POSITION_REG,
        "fc": 4,
        "count": STEPPER_POSITION_COUNT,
        "source": "手册读位置 0x2A，功能码 0x04，数量 2。高字在前，与绝对位置帧的字节序相同。不能填入每圈脉冲、导程或 counts/mm",
    }


def notes_text() -> str:
    lines = ["这些项不能从设备自动填入："]
    for item in field_notes():
        lines.append(f"- {item['title']}：{item['reason']}")
    return "\n".join(lines)
