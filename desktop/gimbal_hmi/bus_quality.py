"""RS485 通讯质量。只统计已经发生的真实应答，不额外发总线帧。

扫描发现从未在线的站号、以及未解锁、超限、未归零这类本地拒绝，都不算通讯失败。
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass

WINDOW = 20

# 控制器还没把帧送到总线上就拒绝的错误。不是 485 质量问题。
BUSINESS_CODES = {
    "not_armed",
    "counts_range",
    "uncalibrated",
    "bad_geometry",
    "not_homed",
    "soft_limit",
    "bad_motion",
    "unlimited_home",
    "platform_offline",
    "platform_fault",
    "bad_cmd",
    "bad_json",
    "bad_reg",
    "bad_write",
    "bad_value",
    "bad_station",
    "bad_gimbal",
    "bad_op",
    "bad_home",
    "bad_addr",
    "bad_ratio",
    "bad_cpr",
    "scan_busy",
    "calib_busy",
    "crc_order",
    "no_mm",
    "line_too_long",
}

LEVEL_COLORS = {
    "gray": "#9aa0a6",
    "green": "#3ddc84",
    "yellow": "#f5c542",
    "red": "#ff5a5a",
}


@dataclass
class Sample:
    ok: bool
    kind: str | None = None
    rtt_ms: int | None = None


class BusQuality:
    def __init__(self) -> None:
        self.connected = False
        self.offline_alert = False
        self.consecutive_errors = 0
        self._samples: deque[Sample] = deque(maxlen=WINDOW)
        self._pending: deque[int] = deque()
        self._online: set[int] = set()
        self._last_kind: str | None = None
        self._last_rtt_ms: int | None = None

    def connect(self) -> None:
        self._reset()
        self.connected = True

    def disconnect(self) -> None:
        self._reset()
        self.connected = False

    def note_outbound(self, now_ms: int | None) -> None:
        if self.connected and now_ms is not None:
            self._pending.append(now_ms)

    def record_failure(self, kind: str, *, now_ms: int | None = None) -> None:
        if not self.connected:
            return
        self._push(False, kind, self._take_rtt(now_ms))

    def observe(self, event: dict, *, now_ms: int | None = None) -> None:
        if not self.connected or not isinstance(event, dict):
            return
        if event.get("evt") == "devices":
            self._observe_devices(event)
            return
        verdict = _verdict(event)
        if verdict is None:
            if _is_business_reject(event):
                self._drop_pending()
            return
        if verdict == "ok":
            self._push(True, None, self._take_rtt(now_ms))
            return
        self._push(False, verdict, self._take_rtt(now_ms))

    @property
    def level(self) -> str:
        if not self.connected:
            return "gray"
        if not self._samples and not self.offline_alert:
            return "gray"
        rate = self.success_ratio
        if self.consecutive_errors >= 3 or self.offline_alert or (rate is not None and rate < 0.80):
            return "red"
        has_error = self.consecutive_errors > 0 or any(not sample.ok for sample in self._samples)
        if has_error and (
            self.consecutive_errors in {1, 2} or (rate is not None and rate < 0.95)
        ):
            return "yellow"
        return "green"

    @property
    def success_ratio(self) -> float | None:
        if not self._samples:
            return None
        return sum(1 for sample in self._samples if sample.ok) / len(self._samples)

    @property
    def success_percent(self) -> int | None:
        ratio = self.success_ratio
        if ratio is None:
            return None
        return int(round(ratio * 100))

    def text(self) -> str:
        if not self.connected:
            return "● 485 未连接"
        if self.level == "gray":
            return "● 485 待检测"
        rate = self.success_percent
        rate_text = f"{rate}%" if rate is not None else "—"
        if self.level == "green":
            text = f"● 485 良好 · 成功率 {rate_text}"
            if self._last_rtt_ms is not None:
                text += f" · {self._last_rtt_ms} ms"
            return text
        if self.level == "yellow":
            timeouts = self._count("timeout")
            text = f"● 485 波动 · 成功率 {rate_text}"
            if timeouts:
                text += f" · 超时 {timeouts}"
            return text
        if self.consecutive_errors >= 3 and self._last_kind == "timeout":
            return f"● 485 异常 · 连续超时 {self.consecutive_errors}"
        if self.offline_alert:
            return "● 485 异常 · 设备掉线"
        return f"● 485 异常 · 成功率 {rate_text}"

    def _observe_devices(self, event: dict) -> None:
        stations = event.get("stations") or []
        for item in stations:
            if not isinstance(item, dict) or "id" not in item:
                continue
            try:
                station = int(item["id"])
            except (TypeError, ValueError):
                continue
            state = str(item.get("state") or "")
            if state == "online":
                self._online.add(station)
                continue
            if state != "offline" or station not in self._online:
                continue
            self._online.discard(station)
            self.offline_alert = True
            self._push(False, "offline", None)

    def _push(self, ok: bool, kind: str | None, rtt_ms: int | None) -> None:
        self._samples.append(Sample(ok=ok, kind=kind, rtt_ms=rtt_ms))
        if ok:
            self.consecutive_errors = 0
            self.offline_alert = False
            if rtt_ms is not None:
                self._last_rtt_ms = rtt_ms
            return
        self.consecutive_errors += 1
        self._last_kind = kind

    def _count(self, kind: str) -> int:
        return sum(1 for sample in self._samples if sample.kind == kind)

    def _take_rtt(self, now_ms: int | None) -> int | None:
        if now_ms is None or not self._pending:
            return None
        sent = self._pending.popleft()
        delta = now_ms - sent
        if delta < 0 or delta > 3000:
            return None
        return delta

    def _drop_pending(self) -> None:
        if self._pending:
            self._pending.popleft()

    def _reset(self) -> None:
        self.offline_alert = False
        self.consecutive_errors = 0
        self._samples.clear()
        self._pending.clear()
        self._online.clear()
        self._last_kind = None
        self._last_rtt_ms = None


def expects_bus_reply(payload: dict) -> bool:
    return payload.get("cmd") in {"stepper", "servo"}


def _is_business_reject(event: dict) -> bool:
    code = str(event.get("code") or "")
    if code in BUSINESS_CODES:
        return True
    if event.get("ok") is False and code and code not in {"modbus_timeout", "bad_reply", "write_timeout"}:
        if not code.startswith("rs485") and "crc" not in code and "timeout" not in code:
            return True
    return False


def _verdict(event: dict) -> str | None:
    """返回 ok / timeout / crc / offline / other。与通讯无关时返回 None。"""
    if _is_business_reject(event):
        return None
    evt = event.get("evt")
    code = str(event.get("code") or "")
    message = str(event.get("msg") or "")
    if evt == "reg_read":
        if event.get("ok") is True:
            return "ok"
        return _failure_kind(code, message)
    if evt in {"homed", "rail_move"} and event.get("ok") is True:
        return "ok"
    if evt == "err" or event.get("ok") is False:
        kind = _failure_kind(code, message)
        if kind == "other" and not _looks_like_bus_failure(code, message):
            return None
        return kind
    return None


def _failure_kind(code: str, message: str) -> str:
    blob = f"{code} {message}".lower()
    if "crc" in blob and "crc_order" not in blob:
        return "crc"
    if "timeout" in blob or "没有等到" in message or "无应答" in message:
        return "timeout"
    if "掉线" in message or "离线" in message:
        return "offline"
    return "other"


def _looks_like_bus_failure(code: str, message: str) -> bool:
    blob = f"{code} {message}".lower()
    if code.startswith("rs485"):
        return True
    markers = ("timeout", "crc", "modbus", "rs485", "没有等到", "无应答", "掉线")
    return any(marker in blob for marker in markers)
