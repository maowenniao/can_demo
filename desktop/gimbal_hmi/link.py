"""USB CDC JSON Lines。无硬件时用仿真链路，界面仍可操作。"""

from __future__ import annotations

import json
import queue
import threading
import time
from typing import Callable

import serial
from serial.tools import list_ports

from gimbal_hmi.geometry import theta_deg_from_gap, theta_to_counts
from gimbal_hmi.modbus import stepper_absolute
from gimbal_hmi.presence import event_for_online_platforms

# 读超时只决定读线程多久醒一次。写超时限制 Windows 上 USB-CDC 发不出去时 WriteFile 的阻塞。
READ_TIMEOUT_S = 0.2
WRITE_TIMEOUT_S = 1.0
SEND_QUEUE_MAX = 32
RX_BUFFER_MAX = 65536
THREAD_JOIN_S = 0.3
# ESP32-S3 Arduino USB-CDC 默认接收缓冲大约 256 字节。已烧录的固件在 loop() 里
# 才从 Serial 逐字节读走，来不及消化连在一起的多行 JSON。每行留出余量，并在写线程里隔开。
MAX_HOST_LINE = 180
LINE_PACE_S = 0.04

WRITE_TIMEOUT_MSG = "串口写入超时。请检查 COM 口，确认控制器已上电再连接，并确认固件正在运行。"
SERIAL_LOST_MSG = "串口已断开或无法继续写入。请重新选择 COM 口并连接。"
QUEUE_FULL_MSG = "串口发送队列已满，控制器可能没有在接收。请检查连接后重试。"


def list_serial_ports() -> list[str]:
    return [port.device for port in list_ports.comports()]


def _dumps(payload: dict) -> str:
    return json.dumps(payload, ensure_ascii=False, separators=(",", ":"))


def encode_host_lines(payload: dict) -> list[str]:
    """压成短 JSON 行。config 里的 null 仍保留，用来清空固件里对应项；一行超长就拆成多条 config。"""
    if payload.get("cmd") != "config":
        body = {key: value for key, value in payload.items() if value is not None}
        return [_dumps(body)]
    base = {key: payload[key] for key in ("cmd", "target", "gimbal") if key in payload}
    extras: list[tuple[str, object]] = []
    for key, value in payload.items():
        if key in base:
            continue
        if key == "crc_high_first" and value is False:
            continue
        extras.append((key, value))
    if not extras:
        return [_dumps(base)]
    lines: list[str] = []
    current = dict(base)
    for key, value in extras:
        trial = dict(current)
        trial[key] = value
        if len(_dumps(trial).encode("utf-8")) > MAX_HOST_LINE and len(current) > len(base):
            lines.append(_dumps(current))
            current = dict(base)
            current[key] = value
        else:
            current = trial
    lines.append(_dumps(current))
    return lines


class SerialLink:
    """串口读写都在后台线程。send() 只入队，不在界面线程里写端口。"""

    def __init__(self, on_line: Callable[[str], None]) -> None:
        self._on_line = on_line
        self._ser: serial.Serial | None = None
        self._stop = threading.Event()
        self._out: queue.Queue[bytes | None] = queue.Queue(maxsize=SEND_QUEUE_MAX)
        self._out_lock = threading.Lock()
        self._reader: threading.Thread | None = None
        self._writer: threading.Thread | None = None
        self._rx_lines = 0
        self._rx_lock = threading.Lock()

    @property
    def connected(self) -> bool:
        port = self._ser
        return port is not None and bool(getattr(port, "is_open", False)) and not self._stop.is_set()

    def open(self, port: str, baud: int) -> None:
        self.close()
        opened = serial.Serial(
            port,
            baudrate=baud,
            timeout=READ_TIMEOUT_S,
            write_timeout=WRITE_TIMEOUT_S,
        )
        self._adopt(opened)

    def attach(self, port: serial.Serial) -> None:
        """测试用：接手一个已经打开的端口对象。"""
        self.close()
        self._adopt(port)

    def _adopt(self, port: serial.Serial) -> None:
        self._stop.clear()
        self._ser = port
        self._out = queue.Queue(maxsize=SEND_QUEUE_MAX)
        self._reader = threading.Thread(target=self._reader_loop, name="gimbal-serial-read", daemon=True)
        self._writer = threading.Thread(target=self._writer_loop, name="gimbal-serial-write", daemon=True)
        self._reader.start()
        self._writer.start()

    def close(self) -> None:
        self._stop.set()
        port = self._ser
        self._ser = None
        if port is not None:
            for name in ("cancel_write", "cancel_read"):
                cancel = getattr(port, name, None)
                if cancel is None:
                    continue
                try:
                    cancel()
                except (serial.SerialException, OSError, AttributeError):
                    pass
            try:
                port.close()
            except (serial.SerialException, OSError):
                pass
        current = threading.current_thread()
        for thread in (self._writer, self._reader):
            if thread is not None and thread.is_alive() and thread is not current:
                thread.join(timeout=THREAD_JOIN_S)
        self._writer = None
        self._reader = None

    def send(self, payload: dict) -> None:
        if not self.connected:
            raise RuntimeError("串口未连接")
        data_lines = [(line + "\n").encode("utf-8") for line in encode_host_lines(payload)]
        with self._out_lock:
            if self._out.maxsize and self._out.qsize() + len(data_lines) > self._out.maxsize:
                raise RuntimeError(QUEUE_FULL_MSG)
            try:
                for data in data_lines:
                    self._out.put_nowait(data)
            except queue.Full as exc:
                raise RuntimeError(QUEUE_FULL_MSG) from exc

    def _writer_loop(self) -> None:
        while not self._stop.is_set():
            try:
                item = self._out.get(timeout=0.1)
            except queue.Empty:
                continue
            if item is None or self._stop.is_set():
                return
            port = self._ser
            if port is None:
                return
            try:
                port.write(item)
                flush = getattr(port, "flush", None)
                if flush is not None:
                    flush()
            except serial.SerialTimeoutException:
                self._report("write_timeout", WRITE_TIMEOUT_MSG)
            except (serial.SerialException, OSError):
                self._report("serial_lost", SERIAL_LOST_MSG)
                self._stop.set()
                return
            self._pace_after_line()

    def _pace_after_line(self) -> None:
        """等固件 loop() 把这一行从 USB 缓冲读走，再发下一行。已烧录固件不会加大接收缓冲。"""
        before = self._rx_count()
        deadline = time.monotonic() + LINE_PACE_S
        while time.monotonic() < deadline and not self._stop.is_set():
            if self._rx_count() != before:
                remain = deadline - time.monotonic()
                if remain > 0.012:
                    time.sleep(0.012)
                return
            time.sleep(0.005)

    def _rx_count(self) -> int:
        with self._rx_lock:
            return self._rx_lines

    def _reader_loop(self) -> None:
        buffer = b""
        while not self._stop.is_set():
            port = self._ser
            if port is None:
                return
            try:
                chunk = port.read(256)
            except (serial.SerialException, OSError):
                if not self._stop.is_set():
                    self._report("serial_lost", "串口读取中断。请重新连接。")
                return
            if not chunk:
                continue
            buffer += chunk
            if b"\n" not in buffer and len(buffer) > RX_BUFFER_MAX:
                buffer = b""
                self._report("rx_overflow", "串口收到过长且没有换行的数据，已丢弃。")
                continue
            while b"\n" in buffer:
                line, buffer = buffer.split(b"\n", 1)
                text = line.decode("utf-8", errors="replace").strip()
                if text:
                    with self._rx_lock:
                        self._rx_lines += 1
                    self._on_line(text)
            if len(buffer) > RX_BUFFER_MAX:
                buffer = b""
                self._report("rx_overflow", "串口收到过长且没有换行的数据，已丢弃。")

    def _report(self, code: str, message: str) -> None:
        self._on_line(json.dumps({"evt": "err", "code": code, "msg": message}, ensure_ascii=False))


class SimLink:
    """本地回放已拍板的组帧结果。不假装驱动器已经应答。"""

    def __init__(self, on_line: Callable[[str], None]) -> None:
        self._on_line = on_line
        self.armed = False
        self.queue: queue.Queue[str] = queue.Queue()
        self.calibration: list[dict] = [{} for _ in range(4)]
        self.servo_station = (11, 12, 13, 14)
        self.zero_set = [False, False, False, False]
        self.rail_homed = [False, False, False, False]
        self.home_dir = [0, 0, 0, 0]
        self.raw_pos = [0, 0, 0, 0]
        self.servo_counts = [None, None, None, None]
        self.servo_registers = [dict() for _ in range(4)]
        self.online_gimbals = {1, 2, 3, 4}
        self.scanned = False

    def set_online_gimbals(self, gimbals: set[int]) -> None:
        self.online_gimbals = {gimbal for gimbal in gimbals if gimbal in {1, 2, 3, 4}}

    @property
    def connected(self) -> bool:
        return True

    def close(self) -> None:
        return None

    def send(self, payload: dict) -> None:
        text = json.dumps(payload, ensure_ascii=False)
        self._on_line(">> " + text)
        cmd = payload.get("cmd")
        if cmd == "ping":
            self._emit(
                {
                    "evt": "ack",
                    "cmd": "ping",
                    "ok": True,
                    "sim": True,
                    "armed": self.armed,
                    "bus": "rs485",
                    "fw_version": "2026.12.12",
                    "fw_commit": "sim",
                }
            )
        elif cmd == "arm":
            self.armed = True
            self._emit({"evt": "ack", "cmd": "arm", "ok": True, "armed": True, "sim": True})
        elif cmd == "disarm":
            self.armed = False
            self._emit({"evt": "ack", "cmd": "disarm", "ok": True, "armed": False, "sim": True})
        elif cmd == "estop":
            self.armed = False
            self._emit({"evt": "ack", "cmd": "estop", "ok": True, "armed": False, "sim": True, "note": "仿真只记录急停，没有总线"})
        elif cmd == "config":
            gimbal = payload.get("gimbal")
            if isinstance(gimbal, int) and 1 <= gimbal <= 4:
                self.calibration[gimbal - 1] = payload
            self._emit({"evt": "ack", "cmd": "config", "ok": True, "sim": True})
        elif cmd == "scan":
            self.scanned = True
            self._emit({"evt": "ack", "cmd": "scan", "ok": True, "sim": True})
            self._emit(event_for_online_platforms(self.online_gimbals))
        elif cmd == "stepper":
            self._stepper(payload)
        elif cmd == "servo":
            self._servo(payload)
        else:
            self._emit({"evt": "err", "code": "bad_cmd", "sim": True})

    def _reject_offline(self, gimbal: int) -> bool:
        if not self.scanned or gimbal in self.online_gimbals:
            return False
        self._emit(
            {
                "evt": "err",
                "ok": False,
                "code": "platform_offline",
                "sim": True,
                "gimbal": gimbal,
                "msg": f"G{gimbal} 未接入，不下发运动、校准或设置零位",
            }
        )
        return True

    def _stepper(self, payload: dict) -> None:
        gimbal = int(payload.get("gimbal", 0))
        op = payload.get("op")
        if self._reject_offline(gimbal):
            return
        if op == "calibrate":
            if not self.armed:
                self._emit({"evt": "err", "code": "not_armed", "sim": True, "gimbal": gimbal, "msg": "请先解锁"})
                return
            direction = int(payload.get("dir") or 0)
            self.rail_homed[gimbal - 1] = True
            self.home_dir[gimbal - 1] = direction
            self.raw_pos[gimbal - 1] = 0
            servo_note = "请先设置零位" if not self.zero_set[gimbal - 1] else "同台舵机回零"
            self._emit(
                {
                    "evt": "ack",
                    "cmd": "stepper",
                    "op": "calibrate",
                    "ok": True,
                    "sim": True,
                    "gimbal": gimbal,
                    "station": gimbal,
                    "servo_moved": self.zero_set[gimbal - 1],
                    "msg": f"只校准这一台。{servo_note}",
                }
            )
            self._emit(
                {
                    "evt": "homed",
                    "ok": True,
                    "sim": True,
                    "gimbal": gimbal,
                    "station": gimbal,
                    "home_dir": direction,
                    "away_dir": direction ^ 1,
                    "pos_counts": 0,
                }
            )
            return
        if op in {"abs", "rel", "abs_mm", "abs_rev"} and payload.get("acc") == 0:
            self._emit({"evt": "err", "code": "bad_motion", "sim": True, "msg": "正常运行禁止加减速度 0"})
            return
        if op == "home_limit" and payload.get("kind") not in (2, 3):
            self._emit({"evt": "err", "code": "unlimited_home", "sim": True, "msg": "只用有限位回零"})
            return
        if op == "home_limit" and payload.get("kind") == 2:
            if not self.armed:
                self._emit({"evt": "err", "code": "not_armed", "sim": True, "gimbal": gimbal, "msg": "请先解锁"})
                return
            direction = int(payload.get("dir") or 0) & 1
            self.rail_homed[gimbal - 1] = True
            self.home_dir[gimbal - 1] = direction
            self.raw_pos[gimbal - 1] = 0
            self._emit(
                {
                    "evt": "homed",
                    "ok": True,
                    "sim": True,
                    "gimbal": gimbal,
                    "station": gimbal,
                    "home_dir": direction,
                    "away_dir": direction ^ 1,
                    "pos_counts": 0,
                }
            )
            return
        if op == "abs_mm":
            cal = self.calibration[gimbal - 1] if 1 <= gimbal <= 4 else {}
            per_mm = cal.get("counts_per_mm")
            if not per_mm:
                self._emit({"evt": "err", "code": "no_mm", "sim": True, "gimbal": gimbal, "msg": "仿真未提供毫米传动比"})
                return
            if not self.armed:
                self._emit({"evt": "err", "code": "not_armed", "sim": True, "gimbal": gimbal, "msg": "请先解锁"})
                return
            if not self.rail_homed[gimbal - 1]:
                self._emit(
                    {
                        "evt": "err",
                        "code": "not_homed",
                        "sim": True,
                        "gimbal": gimbal,
                        "msg": "请先做左有限位回零，当前位置还没有清零",
                    }
                )
                return
            mm = payload.get("mm")
            if not isinstance(mm, (int, float)) or isinstance(mm, bool) or mm < 0 or mm > 2000:
                self._emit(
                    {
                        "evt": "err",
                        "code": "soft_limit",
                        "sim": True,
                        "gimbal": gimbal,
                        "msg": "毫米目标必须在 0–2000。0 是左限位，2000 是右限位",
                    }
                )
                return
            home_dir = self.home_dir[gimbal - 1] & 1
            away_dir = home_dir ^ 1
            raw = self.raw_pos[gimbal - 1]
            current = raw if away_dir == 0 else -raw
            target = int(round(float(mm) * float(per_mm)))
            delta = target - current
            if delta == 0:
                direction_name = "stay"
            elif delta > 0:
                direction_name = "away"
            else:
                direction_name = "toward"
            self.raw_pos[gimbal - 1] = target if away_dir == 0 else -target
            self._emit(
                {
                    "evt": "rail_move",
                    "ok": True,
                    "sim": True,
                    "gimbal": gimbal,
                    "station": gimbal,
                    "current_counts": current,
                    "target_counts": target,
                    "delta_counts": delta,
                    "direction": direction_name,
                    "mm": mm,
                    "speed_rpm": payload.get("speed_rpm"),
                }
            )
            return
        if op == "read_arrived":
            self._emit({"evt": "ack", "cmd": "stepper", "op": "read_arrived", "ok": True, "sim": True, "gimbal": gimbal, "arrived": 1})
            return
        if op == "read_home_status":
            self._emit(
                {
                    "evt": "ack",
                    "cmd": "stepper",
                    "op": "read_home_status",
                    "ok": True,
                    "sim": True,
                    "gimbal": gimbal,
                    "home_status": 2,
                }
            )
            return
        motion = op in {"abs", "rel", "abs_rev", "home", "home_limit"} or (op == "enable" and payload.get("en") == 0)
        if motion and not self.armed:
            self._emit({"evt": "err", "code": "not_armed", "msg": "运动被拒绝：请先解锁", "sim": True})
            return
        if op in {"abs", "rel"}:
            frame = stepper_absolute(
                gimbal,
                int(payload["dir"]),
                int(payload["acc"]),
                int(payload["speed_rpm"]),
                int(payload["pulses"]),
            )
            self._emit(
                {
                    "evt": "ack",
                    "cmd": "stepper",
                    "ok": True,
                    "sim": True,
                    "gimbal": gimbal,
                    "station": gimbal,
                    "adu": frame.hex().upper(),
                    "note": "仿真组帧，未上 RS485",
                }
            )
            return
        if op == "read_pos":
            raw = int(self.raw_pos[gimbal - 1]) if 1 <= gimbal <= 4 else 0
            bits = raw & 0xFFFFFFFF
            self._emit(
                {
                    "evt": "reg_read",
                    "ok": True,
                    "sim": True,
                    "gimbal": gimbal,
                    "station": gimbal,
                    "fc": 4,
                    "reg": 0x2A,
                    "values": [(bits >> 16) & 0xFFFF, bits & 0xFFFF],
                }
            )
        self._emit({"evt": "ack", "cmd": "stepper", "ok": True, "sim": True, "op": op, "gimbal": gimbal})

    def _servo(self, payload: dict) -> None:
        op = payload.get("op")
        gimbal = int(payload.get("gimbal", 0))
        if self._reject_offline(gimbal):
            return
        if op == "set_center":
            if not self.armed:
                self._emit({"evt": "err", "code": "not_armed", "sim": True, "gimbal": gimbal, "msg": "请先解锁"})
                return
            cal = self.calibration[gimbal - 1] if 1 <= gimbal <= 4 else {}
            try:
                midpoint = int(round(float(cal.get("counts_per_rev") or 4096) / 2))
            except (TypeError, ValueError):
                midpoint = 2048
            try:
                reg = int(cal.get("position_reg") or 257)
            except (TypeError, ValueError):
                reg = 257
            self.zero_set[gimbal - 1] = True
            if 1 <= gimbal <= 4:
                self.servo_counts[gimbal - 1] = midpoint
            self._emit(
                {
                    "evt": "ack",
                    "cmd": "servo",
                    "op": "set_center",
                    "ok": True,
                    "sim": True,
                    "gimbal": gimbal,
                    "station": self.servo_station[gimbal - 1],
                    "msg": "只写这一台的置中",
                }
            )
            self._emit(
                {
                    "evt": "reg_read",
                    "ok": True,
                    "sim": True,
                    "gimbal": gimbal,
                    "station": self.servo_station[gimbal - 1],
                    "fc": 3,
                    "reg": reg,
                    "values": [midpoint],
                }
            )
            return
        if op == "write":
            if not self.armed:
                self._emit({"evt": "err", "code": "not_armed", "sim": True, "gimbal": gimbal, "msg": "写寄存器需要先解锁"})
                return
            try:
                reg = int(payload.get("reg"))
                value = int(payload.get("value"))
            except (TypeError, ValueError):
                self._emit({"evt": "err", "code": "bad_write", "sim": True, "gimbal": gimbal, "msg": "写寄存器需要 reg 与 value"})
                return
            if not 0 <= reg <= 65535 or not 0 <= value <= 65535 or not 1 <= gimbal <= 4:
                self._emit({"evt": "err", "code": "bad_write", "sim": True, "gimbal": gimbal, "msg": "速度须是 0–65535"})
                return
            self.servo_registers[gimbal - 1][reg] = value
            self._emit(
                {
                    "evt": "ack",
                    "cmd": "servo",
                    "op": "write",
                    "ok": True,
                    "sim": True,
                    "gimbal": gimbal,
                    "station": self.servo_station[gimbal - 1],
                    "reg": reg,
                    "value": value,
                }
            )
            return
        if op == "read":
            position = self.servo_counts[gimbal - 1] if 1 <= gimbal <= 4 else None
            self._emit(
                {
                    "evt": "ack",
                    "cmd": "servo",
                    "op": "read",
                    "ok": True,
                    "sim": True,
                    "gimbal": gimbal,
                    "position": position,
                }
            )
            reg = int(payload.get("reg", 0))
            stored = self.servo_registers[gimbal - 1].get(reg) if 1 <= gimbal <= 4 else None
            shown = stored if stored is not None else (1000 if position is None else int(position))
            station = self.servo_station[gimbal - 1] if 1 <= gimbal <= 4 else 0
            self._emit(
                {
                    "evt": "reg_read",
                    "ok": True,
                    "sim": True,
                    "gimbal": gimbal,
                    "station": station,
                    "fc": 3,
                    "reg": reg,
                    "values": [shown & 0xFFFF],
                }
            )
            return
        if op == "distance":
            theta = theta_deg_from_gap(float(payload["l_mm"]), float(payload["d_mm"]))
        elif op == "angle":
            theta = float(payload["theta_deg"])
            if theta < 0 or theta > 90:
                raise ValueError("θ 必须在顺时针 0–90°")
        else:
            self._emit({"evt": "ack", "cmd": "servo", "ok": True, "sim": True, "op": op})
            return
        cal = self.calibration[gimbal - 1] if 1 <= gimbal <= 4 else {}
        ready = all(cal.get(key) not in (None, "") for key in ("target_reg", "zero_counts", "counts_per_rev"))
        if not ready or not self.armed:
            self._emit(
                {
                    "evt": "ack",
                    "cmd": "servo",
                    "ok": False,
                    "sim": True,
                    "gimbal": gimbal,
                    "station": self.servo_station[gimbal - 1],
                    "theta_deg": round(theta, 6),
                    "counts": None,
                    "code": "uncalibrated" if not ready else "not_armed",
                    "msg": "角度已算出，未满足下发条件",
                }
            )
            return
        clockwise = cal.get("clockwise_positive", True)
        counts = theta_to_counts(
            theta,
            float(cal["zero_counts"]),
            float(cal["counts_per_rev"]),
            clockwise_positive=clockwise is not False,
        )
        per_rev = float(cal["counts_per_rev"])
        limit = int(per_rev) - 1
        if counts < 0 or counts > limit:
            self._emit(
                {
                    "evt": "err",
                    "ok": False,
                    "code": "counts_range",
                    "sim": True,
                    "gimbal": gimbal,
                    "msg": (
                        f"目标计数 {counts} 超出舵机有效范围 0–{limit}"
                        f"（当前零位 {int(float(cal['zero_counts']))} 靠近上限），"
                        "请到「标定」里切换「舵机运动方向」，或重新机械对中并把零位设在 2048 附近"
                    ),
                }
            )
            return
        if 1 <= gimbal <= 4:
            self.servo_counts[gimbal - 1] = counts
        self._emit(
            {
                "evt": "ack",
                "cmd": "servo",
                "ok": True,
                "sim": True,
                "gimbal": gimbal,
                "theta_deg": round(theta, 6),
                "counts": counts,
            }
        )

    def _emit(self, payload: dict) -> None:
        self._on_line(json.dumps(payload, ensure_ascii=False))
