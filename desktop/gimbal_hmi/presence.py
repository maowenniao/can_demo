"""平台在线判定。同一台的步进和舵机成对接入。"""

from __future__ import annotations

STEPPER_STATIONS = (1, 2, 3, 4)
SERVO_STATIONS = (11, 12, 13, 14)
# 步进探测：手册使能状态 0x2F，功能码 0x04。固件 read_enable 已经在读这个寄存器。
STEPPER_PROBE_FC = 0x04
STEPPER_PROBE_REG = 0x2F
# 舵机探测：功能码 0x03，地址用该台已配置的当前位置寄存器，不在这里写死。
SERVO_PROBE_FC = 0x03


def classify(stepper: str, servo: str) -> str:
    known = {"online", "offline"}
    if stepper in known and servo in known:
        if stepper == "online" and servo == "online":
            return "online"
        if stepper == "offline" and servo == "offline":
            return "absent"
        return "fault"
    return "unknown"


def command_block_reason(gimbal: int, platform_state: str) -> str | None:
    if platform_state == "absent":
        return f"G{gimbal} 未接入，不下发运动、校准或设置零位"
    if platform_state == "fault":
        return f"G{gimbal} 只有一台设备应答，接线或站号异常，已锁定"
    return None


def build_devices_event(
    states: dict[int, str], servo_regs: dict[int, int | None] | None = None
) -> dict:
    regs = servo_regs or {}
    online: list[int] = []
    offline: list[int] = []
    unconfigured: list[int] = []
    stations: list[dict] = []
    platforms: list[dict] = []
    for gimbal in range(1, 5):
        step_id = gimbal
        servo_id = gimbal + 10
        step_state = states.get(step_id, "unknown")
        servo_state = states.get(servo_id, "unknown")
        stations.append({"id": step_id, "role": "stepper", "gimbal": gimbal, "state": step_state})
        stations.append(
            {
                "id": servo_id,
                "role": "servo",
                "gimbal": gimbal,
                "state": servo_state,
                "reg": regs.get(servo_id),
            }
        )
        for ident, state in ((step_id, step_state), (servo_id, servo_state)):
            if state == "online":
                online.append(ident)
            elif state == "offline":
                offline.append(ident)
            elif state == "unconfigured":
                unconfigured.append(ident)
        platforms.append(
            {
                "gimbal": gimbal,
                "state": classify(step_state, servo_state),
                "stepper": step_id,
                "servo": servo_id,
            }
        )
    return {
        "evt": "devices",
        "online": online,
        "offline": offline,
        "unconfigured": unconfigured,
        "stations": stations,
        "platforms": platforms,
        "probe": {
            "stepper_fc": STEPPER_PROBE_FC,
            "stepper_reg": STEPPER_PROBE_REG,
            "servo_fc": SERVO_PROBE_FC,
            "attempts": 2,
        },
    }


def event_for_online_platforms(online_gimbals: set[int]) -> dict:
    states: dict[int, str] = {}
    for gimbal in range(1, 5):
        state = "online" if gimbal in online_gimbals else "offline"
        states[gimbal] = state
        states[gimbal + 10] = state
    return build_devices_event(states)
