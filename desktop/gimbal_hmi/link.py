"""USB CDC JSON Lines。无硬件时用仿真链路，界面仍可操作。"""

from __future__ import annotations

import json
import queue
import threading
from typing import Callable

import serial
from serial.tools import list_ports

from gimbal_hmi.geometry import theta_deg_from_gap, theta_to_counts
from gimbal_hmi.modbus import stepper_absolute
from gimbal_hmi.presence import event_for_online_platforms


def list_serial_ports() -> list[str]:
    return [port.device for port in list_ports.comports()]


class SerialLink:
    def __init__(self, on_line: Callable[[str], None]) -> None:
        self._on_line = on_line
        self._ser: serial.Serial | None = None
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    @property
    def connected(self) -> bool:
        return self._ser is not None and self._ser.is_open

    def open(self, port: str, baud: int) -> None:
        self.close()
        self._ser = serial.Serial(port, baudrate=baud, timeout=0.2)
        self._stop.clear()
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()

    def close(self) -> None:
        self._stop.set()
        if self._ser is not None:
            try:
                self._ser.close()
            except serial.SerialException:
                pass
        self._ser = None

    def send(self, payload: dict) -> None:
        if not self.connected or self._ser is None:
            raise RuntimeError("串口未连接")
        line = json.dumps(payload, ensure_ascii=False) + "\n"
        self._ser.write(line.encode("utf-8"))

    def _reader(self) -> None:
        assert self._ser is not None
        buffer = b""
        while not self._stop.is_set():
            try:
                chunk = self._ser.read(256)
            except serial.SerialException:
                self._on_line('{"evt":"err","msg":"串口读取中断"}')
                return
            if not chunk:
                continue
            buffer += chunk
            while b"\n" in buffer:
                line, buffer = buffer.split(b"\n", 1)
                text = line.decode("utf-8", errors="replace").strip()
                if text:
                    self._on_line(text)


class SimLink:
    """本地回放已拍板的组帧结果。不假装驱动器已经应答。"""

    def __init__(self, on_line: Callable[[str], None]) -> None:
        self._on_line = on_line
        self.armed = False
        self.queue: queue.Queue[str] = queue.Queue()
        self.calibration: list[dict] = [{} for _ in range(4)]
        self.servo_station = (11, 12, 13, 14)
        self.zero_set = [False, False, False, False]
        self.servo_counts = [None, None, None, None]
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
            self._emit({"evt": "ack", "cmd": "ping", "ok": True, "sim": True, "armed": self.armed})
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
            return
        if op in {"abs", "rel", "abs_mm", "abs_rev"} and payload.get("acc") == 0:
            self._emit({"evt": "err", "code": "bad_motion", "sim": True, "msg": "正常运行禁止加减速度 0"})
            return
        if op == "home_limit" and payload.get("kind") not in (2, 3):
            self._emit({"evt": "err", "code": "unlimited_home", "sim": True, "msg": "只用有限位回零"})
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
            self._emit(
                {
                    "evt": "ack",
                    "cmd": "stepper",
                    "op": "abs_mm",
                    "ok": True,
                    "sim": True,
                    "gimbal": gimbal,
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
            self._emit(
                {
                    "evt": "reg_read",
                    "ok": True,
                    "sim": True,
                    "gimbal": gimbal,
                    "station": gimbal,
                    "fc": 4,
                    "reg": 0x2A,
                    "values": [0, 0],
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
            self.zero_set[gimbal - 1] = True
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
            shown = 1000 if position is None else int(position)
            reg = int(payload.get("reg", 0))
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
        counts = theta_to_counts(theta, float(cal["zero_counts"]), float(cal["counts_per_rev"]))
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
