"""桌面端 .gscr 脚本。固件不读这个文件，只接收原有的单条 JSON。"""

from __future__ import annotations

import math
import re
from dataclasses import dataclass, field
from datetime import datetime, timezone

from gimbal_hmi.geometry import theta_to_counts
from gimbal_hmi.rail import bus_rpm, plan_homing_speed, rpm_from_mm_s

# 没写 timeout= 时的等待下限。长行程按距离和速度再加余量；HOME 单独至少 120 s。
IDLE_FLOOR_MS = 60_000
HOME_IDLE_FLOOR_MS = 120_000
POLL_RETRY_MS = 180
INFLIGHT_RETRY_MS = 1_500
SERVO_DEADBAND_COUNTS = 15
SERVO_SETTLE_COUNTS = 3
SERVO_SETTLE_ERROR_COUNTS = 30
SERVO_SETTLE_AFTER_MS = 400
RAIL_MIN_MM = 0.0
RAIL_MAX_MM = 2000.0
SERVO_MIN_DEG = 0.0
SERVO_MAX_DEG = 90.0

_HEX_FRAME = re.compile(r"(?:[0-9A-Fa-f]{2}\s+){3,}[0-9A-Fa-f]{2}")


class ScriptError(ValueError):
    def __init__(self, message: str, line: int | None = None) -> None:
        self.line = line
        if line is None:
            super().__init__(message)
        else:
            super().__init__(f"第 {line} 行：{message}")


@dataclass
class Instr:
    kind: str
    line: int
    gimbals: tuple[int, ...] = ()
    rail: float | None = None
    servo: float | None = None
    wait_ms: int | None = None
    timeout_ms: int | None = None
    values: dict[str, str] = field(default_factory=dict)


@dataclass
class Script:
    instructions: list[Instr]
    rail_speed: float | None = None
    servo_speed: float | None = None
    rail_accel: float | None = None
    meta: dict[str, str] = field(default_factory=dict)

    @property
    def has_motion(self) -> bool:
        return any(item.kind in {"HOME", "MOVE", "STOP"} for item in self.instructions)

    @property
    def needs_arm(self) -> bool:
        return any(item.kind in {"HOME", "MOVE"} for item in self.instructions)


@dataclass
class GimbalFacts:
    counts_per_mm: float | None = None
    pulses_per_rev: float | None = None
    zero_set: bool = False
    zero_counts: float | None = None
    counts_per_rev: float | None = None
    target_reg: int | None = None
    position_reg: int | None = None
    torque_reg: int | None = None
    servo_speed: int | None = None
    speed_reg: int | None = None
    rail_homed: bool = False
    mm_per_s: float | None = None
    accel: float | None = None
    direction: int = 0
    clockwise_positive: bool = True
    last_rail_mm: float | None = None
    last_servo_deg: float | None = None


def format_number(value: float) -> str:
    text = f"{value:.3f}".rstrip("0").rstrip(".")
    return "0" if text in {"", "-0"} else text


def new_header(title: str = "未命名") -> str:
    stamp = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    return f"gscr 1\nmeta title={title} time={stamp}\n"


def parse_script(text: str) -> Script:
    script = Script(instructions=[])
    saw_header = False
    for line_no, raw in enumerate(text.splitlines(), start=1):
        stripped = raw.strip()
        if not stripped or stripped.startswith("#"):
            continue
        if _HEX_FRAME.search(stripped) or "0x" in stripped.lower():
            raise ScriptError("脚本不能包含总线帧或寄存器地址", line_no)
        parts = stripped.split()
        op = parts[0].upper()
        if not saw_header:
            if op != "GSCR" or len(parts) != 2 or parts[1] != "1":
                raise ScriptError("第一条有效指令必须是 gscr 1", line_no)
            saw_header = True
            script.instructions.append(Instr("GSCR", line_no))
            continue
        if op == "GSCR":
            raise ScriptError("文件里只能有一条 gscr", line_no)
        if op == "META":
            values = _pairs(parts[1:], line_no)
            script.meta.update(values)
            script.instructions.append(Instr("META", line_no, values=values))
            continue
        if op == "SET":
            if len(parts) != 3:
                raise ScriptError("set 需要名字和数值", line_no)
            key = parts[1].lower()
            try:
                number = float(parts[2])
            except ValueError as exc:
                raise ScriptError("set 的值必须是数字", line_no) from exc
            if key == "rail_speed":
                script.rail_speed = number
            elif key == "servo_speed":
                script.servo_speed = number
            elif key == "rail_accel":
                script.rail_accel = number
            else:
                raise ScriptError("不认识的 set 项", line_no)
            script.instructions.append(Instr("SET", line_no, values={key: parts[2]}))
            continue
        if op == "HOME":
            gimbals = _targets(parts[1:], line_no)
            script.instructions.append(Instr("HOME", line_no, gimbals=gimbals))
            continue
        if op == "MOVE":
            gimbals, rail, servo = _move(parts[1:], line_no)
            script.instructions.append(Instr("MOVE", line_no, gimbals=gimbals, rail=rail, servo=servo))
            continue
        if op == "WAIT":
            if len(parts) != 2:
                raise ScriptError("WAIT 需要毫秒数", line_no)
            script.instructions.append(Instr("WAIT", line_no, wait_ms=_millis(parts[1], line_no)))
            continue
        if op == "WAIT_IDLE":
            timeout = None
            target_parts = []
            for part in parts[1:]:
                if part.lower().startswith("timeout="):
                    timeout = _millis(part.split("=", 1)[1], line_no)
                else:
                    target_parts.append(part)
            script.instructions.append(
                Instr("WAIT_IDLE", line_no, gimbals=_targets(target_parts, line_no), timeout_ms=timeout)
            )
            continue
        if op == "SYNC":
            if len(parts) != 1:
                raise ScriptError("SYNC 不带参数", line_no)
            script.instructions.append(Instr("SYNC", line_no))
            continue
        if op == "STOP":
            script.instructions.append(Instr("STOP", line_no, gimbals=_targets(parts[1:], line_no)))
            continue
        raise ScriptError("不认识的指令", line_no)
    if not saw_header:
        raise ScriptError("空文件，缺少 gscr 1")
    return script


def blocked_platforms(script: Script, platforms: dict[int, str]) -> str | None:
    used: set[int] = set()
    for instr in script.instructions:
        if instr.kind in {"HOME", "MOVE", "STOP", "WAIT_IDLE"}:
            used.update(index + 1 for index in instr.gimbals)
    parts: list[str] = []
    for gimbal in range(1, 5):
        if gimbal not in used:
            continue
        state = platforms.get(gimbal, "unknown")
        if state == "absent":
            parts.append(f"G{gimbal} 未接入")
        elif state == "fault":
            parts.append(f"G{gimbal} 异常")
    if not parts:
        return None
    return "、".join(parts) + "，拒绝开始脚本"


def preflight(
    script: Script,
    facts: list[GimbalFacts],
    *,
    connected: bool,
    armed: bool,
    platforms: dict[int, str] | None = None,
) -> str | None:
    if not connected and script.has_motion:
        return "未连接，脚本可以编辑，但不能运行"
    if not armed and script.needs_arm:
        return "请先解锁"
    if platforms is not None:
        blocked = blocked_platforms(script, platforms)
        if blocked:
            return blocked
    homed = [item.rail_homed for item in facts]
    for instr in script.instructions:
        if instr.kind == "HOME":
            for index in instr.gimbals:
                reason = _need_homing_speed(facts[index], index)
                if reason:
                    return reason
                homed[index] = True
        elif instr.kind == "MOVE":
            for index in instr.gimbals:
                if instr.rail is not None:
                    if not homed[index]:
                        return f"{_name(index)} 还没有做左限位回零或本台校准，拒绝毫米运动"
                    if facts[index].counts_per_mm is None or facts[index].counts_per_mm <= 0:
                        return "导程/counts_per_mm 未标定"
                    if script.rail_speed is not None:
                        reason = _need_rail_rpm(script.rail_speed, facts[index], index)
                    else:
                        reason = _need_move_speed(facts[index], index)
                    if reason:
                        return reason
                    if facts[index].accel is None or not 1 <= facts[index].accel <= 200:
                        return "卡片上的加速度须为 1–200。文件里的 rail_accel 不换算成这个范围"
                if instr.servo is not None:
                    reason = _need_servo(facts[index], index)
                    if reason:
                        return reason
                    if facts[index].servo_speed is not None and facts[index].speed_reg is None:
                        return f"{_name(index)} 填了舵机速度，但没有运行速度寄存器地址"
        elif instr.kind == "STOP":
            continue
    return None


def _need_move_speed(facts: GimbalFacts, index: int) -> str | None:
    if facts.mm_per_s is None or not math.isfinite(facts.mm_per_s) or facts.mm_per_s < 0:
        return f"{_name(index)} 的速度 mm/s 需要是大于或等于 0 的数字"
    sped = bus_rpm(
        rpm_from_mm_s(
            facts.mm_per_s,
            counts_per_mm_value=facts.counts_per_mm,
            counts_per_rev=facts.pulses_per_rev,
        )
    )
    if not 0 <= sped <= 6000:
        return f"{_name(index)} 由 mm/s 换算的转速 {sped} 超出 0–6000 RPM"
    return None


def _need_homing_speed(facts: GimbalFacts, index: int) -> str | None:
    _planned, reason = plan_homing_speed(
        "" if facts.mm_per_s is None else str(facts.mm_per_s),
        counts_per_mm_value=facts.counts_per_mm,
        pulses_per_rev=facts.pulses_per_rev,
    )
    if reason:
        return f"{_name(index)} {reason}"
    return None


def _need_rail_rpm(mm_per_s: float, facts: GimbalFacts, index: int) -> str | None:
    exact = rpm_from_mm_s(
        mm_per_s,
        counts_per_mm_value=facts.counts_per_mm,
        counts_per_rev=facts.pulses_per_rev,
    )
    sped = bus_rpm(exact)
    if not 0 <= sped <= 6000:
        return f"{_name(index)} 由 mm/s 换算的转速 {sped} 超出 0–6000 RPM"
    return None


def rail_move_rpm(script: Script, facts: GimbalFacts) -> int:
    mm_per_s = script.rail_speed if script.rail_speed is not None else facts.mm_per_s
    if mm_per_s is None:
        return 0
    exact = rpm_from_mm_s(
        mm_per_s,
        counts_per_mm_value=facts.counts_per_mm,
        counts_per_rev=facts.pulses_per_rev,
    )
    return bus_rpm(exact)


def _need_servo(facts: GimbalFacts, index: int) -> str | None:
    if not facts.zero_set:
        return f"{_name(index)} 请先设置零位"
    if (
        facts.target_reg is None
        or facts.position_reg is None
        or facts.zero_counts is None
        or facts.counts_per_rev is None
        or facts.counts_per_rev <= 0
    ):
        return f"{_name(index)} 的目标寄存器、当前位置寄存器、θ0 计数或每圈计数未填写"
    return None


def _name(index: int) -> str:
    return f"G{index + 1}"


def _pairs(parts: list[str], line: int) -> dict[str, str]:
    values = {}
    for part in parts:
        if "=" not in part:
            raise ScriptError("meta 需要 key=value", line)
        key, value = part.split("=", 1)
        if not key or not value or " " in value:
            raise ScriptError("meta 的值不能为空", line)
        values[key] = value
    return values


def _millis(text: str, line: int) -> int:
    try:
        value = int(text)
    except ValueError as exc:
        raise ScriptError("毫秒必须是整数", line) from exc
    if value < 0:
        raise ScriptError("毫秒不能为负", line)
    return value


def _targets(parts: list[str], line: int) -> tuple[int, ...]:
    if not parts:
        raise ScriptError("缺少目标", line)
    blob = "".join(parts).upper()
    if blob == "ALL":
        return (0, 1, 2, 3)
    found = []
    for piece in blob.split(","):
        if not piece:
            continue
        if not re.fullmatch(r"G[1-4]", piece):
            raise ScriptError("目标只能是 G1–G4、逗号列表或 ALL", line)
        index = int(piece[1]) - 1
        if index not in found:
            found.append(index)
    if not found:
        raise ScriptError("缺少目标", line)
    return tuple(found)


def _move(parts: list[str], line: int) -> tuple[tuple[int, ...], float | None, float | None]:
    targets = []
    rail = None
    servo = None
    for part in parts:
        lower = part.lower()
        if lower.startswith("rail="):
            rail = _range(part.split("=", 1)[1], RAIL_MIN_MM, RAIL_MAX_MM, "导轨必须在 0–2000 mm", line)
        elif lower.startswith("servo="):
            servo = _range(part.split("=", 1)[1], SERVO_MIN_DEG, SERVO_MAX_DEG, "舵机必须在 0–90°", line)
        else:
            targets.append(part)
    if rail is None and servo is None:
        raise ScriptError("MOVE 至少要有 rail 或 servo", line)
    return _targets(targets, line), rail, servo


def _range(text: str, low: float, high: float, message: str, line: int) -> float:
    try:
        value = float(text)
    except ValueError as exc:
        raise ScriptError(message, line) from exc
    if value < low or value > high:
        raise ScriptError(message, line)
    return value


class Recorder:
    def __init__(self) -> None:
        self.text = ""
        self.recording = False
        self.mode = "到位"
        self._last_ms: int | None = None

    def start(self, existing: str, mode: str, now_ms: int) -> None:
        self.recording = True
        self.mode = mode
        self._last_ms = now_ms
        body = existing.strip()
        if any(line.strip().startswith("gscr ") for line in body.splitlines()):
            self.text = existing if existing.endswith("\n") or existing == "" else existing + "\n"
            return
        header = new_header()
        self.text = header + (existing.strip() + "\n" if existing.strip() else "")

    def stop(self) -> str:
        self.recording = False
        return self.text

    def add_move(self, gimbals: list[int], *, rail: float | None, servo: float | None, now_ms: int) -> str | None:
        if rail is not None and not RAIL_MIN_MM <= rail <= RAIL_MAX_MM:
            return "导轨目标超出 0–2000 mm，这一笔不写入脚本"
        if servo is not None and not SERVO_MIN_DEG <= servo <= SERVO_MAX_DEG:
            return "舵机目标超出 0–90°，这一笔不写入脚本"
        fields = []
        if rail is not None:
            fields.append(f"rail={format_number(rail)}")
        if servo is not None:
            fields.append(f"servo={format_number(servo)}")
        self._gap(now_ms)
        names = ",".join(_name(index) for index in gimbals)
        self.text += f"MOVE {names} {' '.join(fields)}\n"
        if self.mode == "到位":
            self.text += f"WAIT_IDLE {names}\n"
        return None

    def add_home(self, gimbals: list[int], now_ms: int) -> None:
        self._gap(now_ms)
        names = ",".join(_name(index) for index in gimbals)
        self.text += f"HOME {names}\n"
        if self.mode == "到位":
            self.text += f"WAIT_IDLE {names}\n"

    def add_stop(self, gimbals: list[int], now_ms: int) -> None:
        self._gap(now_ms)
        names = ",".join(_name(index) for index in gimbals)
        self.text += f"STOP {names}\n"

    def _gap(self, now_ms: int) -> None:
        if self.mode == "间隔" and self._last_ms is not None:
            delta = max(0, int(now_ms - self._last_ms))
            if delta > 0:
                self.text += f"WAIT {delta}\n"
        self._last_ms = now_ms


@dataclass
class Pending:
    gimbal: int
    kind: str
    expected_counts: int | None = None
    issued_ms: int = 0
    travel_mm: float | None = None
    samples: list[int] = field(default_factory=list)


class Player:
    def __init__(self) -> None:
        self.state = "idle"
        self.message = ""
        self.line_no: int | None = None
        self.loop_index = 0
        self.loop_total: int | None = None
        self._script: Script | None = None
        self._facts: list[GimbalFacts] = []
        self._index = 0
        self._loops_left = 0
        self._until_stopped = False
        self._pending: list[Pending] = []
        self._wait_until: int | None = None
        self._idle_deadline: int | None = None
        self._holding = False
        self._inflight: Pending | None = None
        self._inflight_since: int | None = None
        self._poll_ready_at: int | None = None
        self._defer_poll = False
        self._now = 0
        self._touched: set[int] = set()

    def begin(
        self,
        script: Script,
        facts: list[GimbalFacts],
        *,
        connected: bool,
        armed: bool,
        loops: int | None,
        platforms: dict[int, str] | None = None,
    ) -> bool:
        reason = preflight(script, facts, connected=connected, armed=armed, platforms=platforms)
        self._script = script
        self._facts = facts
        self._index = 0
        self._pending.clear()
        self._inflight = None
        self._inflight_since = None
        self._poll_ready_at = None
        self._defer_poll = False
        self._now = 0
        self._holding = False
        self._wait_until = None
        self._idle_deadline = None
        self._touched.clear()
        self.line_no = None
        if reason:
            self.state = "idle"
            self.message = reason
            return False
        self._until_stopped = loops is None
        self._loops_left = 1 if loops is None else loops
        self.loop_total = None if loops is None else loops
        self.loop_index = 1
        self.state = "running"
        self.message = "脚本开始"
        return True

    def pause(self) -> None:
        if self.state == "running":
            self.state = "paused"
            self.message = "已暂停。已经发出的运动继续，不再发新的运动"

    def resume(self) -> None:
        if self.state == "paused":
            self.state = "running"
            self.message = "继续"

    def estop(self) -> None:
        if self.state in {"running", "paused"}:
            self.state = "aborted"
            self._pending.clear()
            self._clear_poll()
            self._holding = False
            self.message = "急停，脚本已中止"

    def abort(self) -> list[dict]:
        if self.state not in {"running", "paused"}:
            return []
        commands = []
        targets = set(self._touched)
        if self.line_no and self._script is not None:
            current = next((item for item in self._script.instructions if item.line == self.line_no), None)
            if current is not None:
                targets.update(current.gimbals)
        for index in sorted(targets):
            commands.extend(self._stop_commands(index))
        self.state = "aborted"
        self._pending.clear()
        self._clear_poll()
        self._holding = False
        self.message = "中止。停在当前行，不再继续后面的指令"
        return commands

    def feed(self, event: dict) -> None:
        if self.state not in {"running", "paused"}:
            return
        if event.get("evt") == "err" or event.get("ok") is False:
            self.state = "aborted"
            self._pending.clear()
            self._clear_poll()
            self.message = str(event.get("msg") or event.get("code") or "指令被拒绝")
            return
        self._complete_early_home(event)
        if self._inflight is None or not self._is_poll_reply(event, self._inflight):
            return
        pending = self._inflight
        if self._reply_done(event, pending):
            self._pending = [item for item in self._pending if item is not pending]
            self._inflight = None
            self._inflight_since = None
            return
        self._inflight = None
        self._inflight_since = None
        self._defer_poll = True

    def pump(self, now_ms: int, _depth: int = 0) -> list[dict]:
        self._now = now_ms
        if self.state != "running" or self._script is None or _depth > 32:
            return []
        if self._wait_until is not None:
            if now_ms < self._wait_until:
                return []
            self._wait_until = None
        if self._holding:
            return self._poll_pending(now_ms, _depth)
        if self._index >= len(self._script.instructions):
            if self._pending:
                self._holding = True
                self._idle_deadline = now_ms + self._default_idle_timeout()
                self.message = "这一轮还有运动未到位"
                return self._poll_pending(now_ms, _depth)
            self._loops_left -= 1
            if self._loops_left > 0 or self._until_stopped:
                self._index = 0
                self.loop_index += 1
                self.message = f"循环 {self.loop_index}"
                return self.pump(now_ms, _depth + 1)
            self.state = "done"
            self.message = "脚本结束"
            return []
        instr = self._script.instructions[self._index]
        self.line_no = instr.line
        self._index += 1
        if instr.kind in {"GSCR", "META", "SET"}:
            return self.pump(now_ms, _depth + 1)
        if instr.kind == "WAIT":
            self._wait_until = now_ms + int(instr.wait_ms or 0)
            self.message = f"第 {instr.line} 行：等待 {instr.wait_ms} ms"
            return []
        if instr.kind in {"WAIT_IDLE", "SYNC"}:
            if instr.kind == "WAIT_IDLE":
                self._pending = [item for item in self._pending if item.gimbal in instr.gimbals]
            self._holding = True
            timeout = self._default_idle_timeout() if instr.timeout_ms is None else int(instr.timeout_ms)
            self._idle_deadline = now_ms + timeout
            self.message = f"第 {instr.line} 行：等待到位"
            return self._poll_pending(now_ms, _depth)
        commands = self._motion(instr)
        self.message = f"第 {instr.line} 行：{instr.kind}"
        return commands

    def _poll_pending(self, now_ms: int, _depth: int) -> list[dict]:
        if self._idle_deadline is not None and now_ms >= self._idle_deadline:
            self.state = "aborted"
            self.message = "等待到位超时，脚本停在当前行"
            self._pending.clear()
            self._clear_poll()
            self._holding = False
            return []
        if self._defer_poll:
            self._poll_ready_at = now_ms + POLL_RETRY_MS
            self._defer_poll = False
        if self._poll_ready_at is not None and now_ms < self._poll_ready_at:
            return []
        self._poll_ready_at = None
        if self._inflight is not None:
            if self._inflight_since is not None and now_ms - self._inflight_since >= INFLIGHT_RETRY_MS:
                self._inflight = None
                self._inflight_since = None
            else:
                return []
        if not self._pending:
            self._holding = False
            self._idle_deadline = None
            return self.pump(now_ms, _depth + 1)
        self._inflight = self._pending[0]
        self._inflight_since = now_ms
        return [self._poll_command(self._inflight)]

    def _motion(self, instr: Instr) -> list[dict]:
        commands = []
        for index in instr.gimbals:
            facts = self._facts[index]
            self._touched.add(index)
            if instr.kind == "HOME":
                planned, _reason = plan_homing_speed(
                    "" if facts.mm_per_s is None else str(facts.mm_per_s),
                    counts_per_mm_value=facts.counts_per_mm,
                    pulses_per_rev=facts.pulses_per_rev,
                )
                commands.append(
                    {
                        "cmd": "stepper",
                        "gimbal": index + 1,
                        "op": "home_limit",
                        "kind": 2,
                        "dir": facts.direction,
                        "speed_rpm": 0 if planned is None else planned["speed_rpm"],
                    }
                )
                self._replace_pending(index, {"rail", "home"}, Pending(index, "home", issued_ms=self._now))
                facts.rail_homed = True
            elif instr.kind == "STOP":
                commands.extend(self._stop_commands(index))
                self._pending = [item for item in self._pending if item.gimbal != index]
            elif instr.kind == "MOVE":
                if instr.rail is not None:
                    commands.append(
                        {
                            "cmd": "stepper",
                            "gimbal": index + 1,
                            "op": "abs_mm",
                            "dir": facts.direction,
                            "acc": int(facts.accel or 0),
                            "speed_rpm": rail_move_rpm(self._script, facts),
                            "mm": instr.rail,
                        }
                    )
                    previous = 0.0 if facts.last_rail_mm is None else float(facts.last_rail_mm)
                    self._replace_pending(
                        index,
                        {"rail", "home"},
                        Pending(index, "rail", issued_ms=self._now, travel_mm=abs(float(instr.rail) - previous)),
                    )
                    facts.last_rail_mm = instr.rail
                if instr.servo is not None:
                    counts = theta_to_counts(
                        instr.servo,
                        float(facts.zero_counts or 0),
                        float(facts.counts_per_rev or 0),
                        clockwise_positive=facts.clockwise_positive,
                    )
                    if facts.servo_speed is not None and facts.speed_reg is not None:
                        commands.append(
                            {
                                "cmd": "servo",
                                "gimbal": index + 1,
                                "op": "write",
                                "reg": facts.speed_reg,
                                "value": facts.servo_speed,
                            }
                        )
                    commands.append(
                        {
                            "cmd": "servo",
                            "gimbal": index + 1,
                            "op": "angle",
                            "theta_deg": instr.servo,
                        }
                    )
                    self._replace_pending(
                        index,
                        {"servo"},
                        Pending(index, "servo", expected_counts=counts, issued_ms=self._now),
                    )
                    facts.last_servo_deg = instr.servo
        return commands

    def _replace_pending(self, index: int, kinds: set[str], fresh: Pending) -> None:
        removed = [item for item in self._pending if item.gimbal == index and item.kind in kinds]
        self._pending = [item for item in self._pending if not (item.gimbal == index and item.kind in kinds)]
        if self._inflight is not None and any(item is self._inflight for item in removed):
            self._inflight = None
            self._inflight_since = None
        self._pending.append(fresh)

    def _complete_early_home(self, event: dict) -> None:
        if event.get("evt") != "homed" or event.get("ok") is not True:
            return
        gimbal = event.get("gimbal")
        if not isinstance(gimbal, int) or not 1 <= gimbal <= 4:
            return
        index = gimbal - 1
        removed = [item for item in self._pending if item.gimbal == index and item.kind == "home"]
        if not removed:
            return
        self._pending = [item for item in self._pending if not (item.gimbal == index and item.kind == "home")]
        if self._inflight is not None and any(item is self._inflight for item in removed):
            self._inflight = None
            self._inflight_since = None

    def stepper_poll_busy(self, index: int) -> bool:
        """这一台的到位查询还在等应答时，限位灯不要再插一帧 0x2A。"""
        inflight = self._inflight
        if self.state != "running" or inflight is None:
            return False
        return inflight.gimbal == index and inflight.kind in {"rail", "home"}

    def _poll_command(self, pending: Pending) -> dict:
        if pending.kind == "home":
            return {"cmd": "stepper", "gimbal": pending.gimbal + 1, "op": "read_home_status"}
        if pending.kind == "rail":
            return {"cmd": "stepper", "gimbal": pending.gimbal + 1, "op": "read_arrived"}
        reg = self._facts[pending.gimbal].position_reg
        return {"cmd": "servo", "gimbal": pending.gimbal + 1, "op": "read", "reg": reg, "count": 1}

    def _clear_poll(self) -> None:
        self._inflight = None
        self._inflight_since = None
        self._poll_ready_at = None
        self._defer_poll = False

    def _default_idle_timeout(self) -> int:
        timeout = IDLE_FLOOR_MS
        for item in self._pending:
            if item.kind == "home":
                timeout = max(timeout, HOME_IDLE_FLOOR_MS)
                continue
            if item.kind != "rail" or item.travel_mm is None:
                continue
            facts = self._facts[item.gimbal]
            speed = self._script.rail_speed if self._script and self._script.rail_speed is not None else facts.mm_per_s
            if speed is None or speed <= 0:
                continue
            estimate = int(math.ceil(float(item.travel_mm) / float(speed) * 1000.0)) + 20_000
            timeout = max(timeout, estimate)
        return timeout

    def _is_poll_reply(self, event: dict, pending: Pending) -> bool:
        expected = pending.gimbal + 1
        gimbal = event.get("gimbal")
        station = event.get("station")
        if gimbal is None and station is None:
            return False
        try:
            if gimbal is not None and int(gimbal) != expected:
                return False
            if station is not None:
                station_i = int(station)
                if pending.kind == "servo" and station_i != expected + 10:
                    return False
                if pending.kind != "servo" and station_i != expected:
                    return False
        except (TypeError, ValueError):
            return False
        reg = _event_reg(event)
        if pending.kind == "home":
            if "home_status" in event or event.get("evt") == "homed":
                return True
            if event.get("evt") == "reg_read" and reg == 0x96:
                return True
            return isinstance(event.get("hex"), str) and _status_byte(event["hex"]) is not None
        if pending.kind == "rail":
            if "arrived" in event:
                return True
            if event.get("evt") == "rail_move":
                return False
            if event.get("evt") == "reg_read" and reg == 0x30:
                return True
            return isinstance(event.get("hex"), str) and _status_byte(event["hex"]) is not None
        position_reg = self._facts[pending.gimbal].position_reg
        if event.get("position") is not None:
            return True
        return event.get("evt") == "reg_read" and position_reg is not None and reg == int(position_reg)

    def _reply_done(self, event: dict, pending: Pending) -> bool:
        if pending.kind == "home":
            if event.get("home_status") == 2:
                return True
            if event.get("evt") == "homed" and event.get("ok") is True:
                return True
            value = _first_value(event)
            if _event_reg(event) == 0x96 and value is not None and (value & 0xFF) == 2:
                return True
            return _status_byte(event.get("hex") or "") == 2
        if pending.kind == "rail":
            if event.get("evt") == "rail_move":
                return False
            if event.get("arrived") == 1:
                return True
            value = _first_value(event)
            if _event_reg(event) == 0x30 and value is not None and (value & 0xFF) == 1:
                return True
            return _status_byte(event.get("hex") or "") == 1
        actual = _servo_counts(event, self._facts[pending.gimbal].position_reg)
        if actual is None or pending.expected_counts is None:
            return False
        pending.samples.append(actual)
        del pending.samples[:-3]
        if abs(actual - pending.expected_counts) <= SERVO_DEADBAND_COUNTS:
            return True
        if len(pending.samples) < 2:
            return False
        recent = pending.samples[-2:]
        stable = max(recent) - min(recent) <= SERVO_SETTLE_COUNTS
        age = self._now - pending.issued_ms
        return stable and age >= SERVO_SETTLE_AFTER_MS and abs(actual - pending.expected_counts) <= SERVO_SETTLE_ERROR_COUNTS

    def _stop_commands(self, index: int) -> list[dict]:
        commands = [{"cmd": "stepper", "gimbal": index + 1, "op": "stop"}]
        reg = self._facts[index].torque_reg
        if reg is not None:
            commands.append({"cmd": "servo", "gimbal": index + 1, "op": "torque", "reg": reg, "value": 0})
        return commands


def _event_reg(event: dict) -> int | None:
    try:
        return int(event["reg"])
    except (KeyError, TypeError, ValueError):
        return None


def _first_value(event: dict) -> int | None:
    values = event.get("values") or []
    if not values:
        return None
    try:
        return int(values[0])
    except (TypeError, ValueError):
        return None


def _servo_counts(event: dict, position_reg: int | None) -> int | None:
    if event.get("position") is not None:
        try:
            return int(event["position"])
        except (TypeError, ValueError):
            return None
    if event.get("evt") != "reg_read" or position_reg is None or _event_reg(event) != int(position_reg):
        return None
    return _first_value(event)


def _status_byte(hex_text: str) -> int | None:
    compact = hex_text.replace(" ", "")
    try:
        raw = bytes.fromhex(compact)
    except ValueError:
        return None
    if len(raw) >= 5 and raw[1] in {0x03, 0x04} and raw[2] >= 2:
        return raw[4]
    return None
