"""四台双轴云台操作台。技术栈对齐 tkinter + ttkbootstrap + pyserial，界面是本项目自己的。"""

from __future__ import annotations

import json
import math
import queue
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox

import ttkbootstrap as ttk
from ttkbootstrap.constants import BOTH, END, LEFT, RIGHT, X
from ttkbootstrap.widgets.scrolled import ScrolledText

from gimbal_hmi.bus_quality import LEVEL_COLORS, BusQuality, expects_bus_reply
from gimbal_hmi.calibration_read import (
    notes_text,
    read_block_reason,
    servo_position_probe,
    stepper_position_probe,
)
from gimbal_hmi.config_store import (
    SERVO_DIRECTION_CCW,
    SERVO_DIRECTION_CW,
    SERVO_STATIONS,
    SM2924_REFERENCE,
    AppConfig,
    GimbalCal,
    load_config,
    save_config,
)
from gimbal_hmi.firmware_update import FirmwareUpdateDialog
from gimbal_hmi.software_update import SoftwareUpdateDialog
from gimbal_hmi.geometry import (
    gap_mm_from_theta,
    parse_servo_speed,
    plan_servo_return_zero,
    servo_target_message,
    theta_deg_from_gap,
    theta_to_counts,
)
from gimbal_hmi.link import SerialLink, SimLink, list_serial_ports
from gimbal_hmi.presence import SERVO_STATIONS, STEPPER_STATIONS, command_block_reason
from gimbal_hmi.rail import (
    MOTOR_REVS_PER_SCREW_REV,
    LEFT_LIMIT_MM,
    RIGHT_LIMIT_MM,
    HOME_STATUS_REG,
    LIMIT_POLL_MS,
    LIMIT_SETTLE_MM,
    arrival_delay_ms,
    counts_text_from_inputs,
    inferred_limit_lamps,
    plan_homing_speed,
    plan_rail_move,
)
from gimbal_hmi.script import GimbalFacts, Player, Recorder, ScriptError, format_number, parse_script
from gimbal_hmi.theme import apply_ui_fonts, drop_tk_roots, ensure_tcl_msgcat, polish_buttons

NAMES = ("G1", "G2", "G3", "G4")
STEPPER_BG = "#1d4e89"
SERVO_MEMORY_KEYS = ("target_reg", "torque_reg", "speed_reg", "position_reg", "lock_reg", "fault_reset_reg")
LIMIT_LAMP_COLORS = {"inactive": "#6b7280", "standby": "#166534", "active": "#ea580c"}
LIMIT_NOTE = "按回零/位置推算（PD57S1 协议无硬件限位电平寄存器）"
LOG_LINE_MAX = 2500
LOG_LINE_KEEP = 2000
UI_QUEUE_MS = 20
SERVO_SPEED_HINT = "寄存器 131（50步/秒≈0.732RPM）：10 慢(90°约2s) · 30 中慢 · 50 中 · 100 快 · 0 最大 · 留空不改"
SERVO_SPEED_DIALOG_HINT = "50步/秒，例: 10慢/30中慢/50中/100快/0最大"
STEPPER_FG = "#e7f1ff"
SERVO_BG = "#e09a2b"
SERVO_FG = "#2b1d08"
def _dim(color: str) -> str:
    red = int(color[1:3], 16)
    green = int(color[3:5], 16)
    blue = int(color[5:7], 16)
    return f"#{red // 2:02x}{green // 2:02x}{blue // 2:02x}"


PULSE_HINT = (
    "51200 计数 = 电机一圈。\n"
    "导程 75 mm/圈（丝杆）。减速比 2.5：电机 2.5 圈，丝杆 1 圈，导轨 30 mm。\n"
    "加减速度必须是 1–200。"
)


class ConfirmDialog(tk.Toplevel):
    """二次确认。按钮用「确定」「取消」，不走系统 OK/Cancel。"""

    def __init__(self, parent: tk.Misc, title: str, body: str) -> None:
        super().__init__(parent)
        self.title(title)
        self.resizable(False, False)
        self.transient(parent)
        self.result = False
        frame = ttk.Frame(self, padding=16)
        frame.pack(fill=BOTH, expand=True)
        ttk.Label(frame, text=body, wraplength=380, justify="left").pack(anchor="w")
        row = ttk.Frame(frame)
        row.pack(fill=X, pady=(14, 0))
        ttk.Button(row, text="取消", command=self._cancel).pack(side=RIGHT)
        ttk.Button(row, text="确定", command=self._ok, bootstyle="warning").pack(side=RIGHT, padx=(0, 8))
        self.bind("<Escape>", lambda _event: self._cancel())
        self.protocol("WM_DELETE_WINDOW", self._cancel)
        self.grab_set()
        self.update_idletasks()
        self.geometry(f"+{parent.winfo_rootx() + 80}+{parent.winfo_rooty() + 120}")
        polish_buttons(self)

    def _ok(self) -> None:
        self.result = True
        self.destroy()

    def _cancel(self) -> None:
        self.result = False
        self.destroy()

    @classmethod
    def ask(cls, parent: tk.Misc, title: str, body: str) -> bool:
        dialog = cls(parent, title, body)
        parent.wait_window(dialog)
        return dialog.result


def _is_number(value: object) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def _reported_mm(value: object) -> float | None:
    if _is_number(value):
        return float(value)
    return None


def _register_address(text: str) -> int | None:
    stripped = text.strip()
    if stripped == "":
        return None
    try:
        value = int(stripped, 0)
    except ValueError:
        return None
    if 0 <= value <= 65535:
        return value
    return None


def _blank_number(text: str):
    stripped = text.strip()
    if stripped == "":
        return None
    return float(stripped) if any(ch in stripped for ch in ".eE") and not stripped.lower().startswith("0x") else int(stripped, 0)


def rail_counts_for(cal: GimbalCal) -> tuple[float | None, float | None, str | None]:
    """用这一台保存的每圈脉冲、导程和减速比算 counts/mm。非法时不下发。"""
    text, error = counts_text_from_inputs(cal.pulses_per_rev, cal.lead_mm, cal.reduction_ratio)
    if error or text is None:
        return None, None, error or "不能计算 counts/mm"
    return float(text), float(cal.pulses_per_rev), None


class GimbalCard(ttk.Labelframe):
    def __init__(self, master, index: int, cal: GimbalCal, app: "GimbalApp") -> None:
        super().__init__(
            master,
            text=f"  {NAMES[index]}    步进站号 {index + 1}    舵机站号 {index + 11}  ",
            padding=10,
        )
        self.index = index
        self.cal = cal
        self.app = app
        self.platform_state = "unknown"
        self.script_locked = False
        self.presence_locked = False
        self.l_var = tk.StringVar(value=cal.arm_length_mm)
        self.d_var = tk.StringVar(value=cal.gap_mm)
        self.theta_var = tk.StringVar(value=cal.theta_deg)
        self.servo_speed_var = tk.StringVar(value=cal.servo_speed)
        self.status = tk.StringVar(value="角度可在本地计算。下发前要有站号、寄存器和零点。")
        self.geometry_ok = False
        self.motion_buttons: list[ttk.Button] = []
        self.motion_entries: list[ttk.Entry] = []
        self.rail_homed = False
        self.last_rail_mm: float | None = None
        self.last_servo_deg: float | None = None

        self.status_label = ttk.Label(self, textvariable=self.status, justify="left", wraplength=640)
        self.status_label.pack(side="bottom", fill=X, pady=(8, 0))
        self.presence_var = tk.StringVar(value="未扫描")
        self.presence_label = ttk.Label(self, textvariable=self.presence_var)

        combo = ttk.Frame(self)
        combo.pack(side="bottom", fill=X, pady=(8, 0))
        ttk.Label(combo, text="本台组合").pack(side=LEFT)
        calibrate = ttk.Button(combo, text="校准", command=self.calibrate_this, bootstyle="warning")
        calibrate.pack(side=LEFT, padx=6)
        self.motion_buttons.append(calibrate)
        ttk.Label(combo, text="只动这一台：先步进，再同台舵机").pack(side=LEFT, padx=(0, 8))
        ttk.Button(combo, text="标定", command=self.open_calibration, bootstyle="link").pack(side=RIGHT)

        self.presence_label.pack(fill=X, pady=(0, 6))
        self._retitle()
        columns = ttk.Frame(self)
        columns.pack(fill=BOTH, expand=True)
        columns.columnconfigure(0, weight=1)
        columns.columnconfigure(1, weight=1)

        servo = self._block(columns, "摇臂 / 舵机", SERVO_BG, SERVO_FG)
        servo.grid(row=0, column=0, sticky="nsew", padx=(0, 4))
        servo_body = tk.Frame(servo, bg=SERVO_BG)
        servo_body.pack(fill=X)
        self.canvas = tk.Canvas(servo_body, width=168, height=96, highlightthickness=0, bg="#2a2118")
        self.canvas.pack(side=LEFT, padx=(0, 8))
        fields = tk.Frame(servo_body, bg=SERVO_BG)
        fields.pack(side=LEFT, fill=BOTH, expand=True)
        self._field(fields, "臂长 l mm", self.l_var, 0, SERVO_BG, SERVO_FG)
        self._field(fields, "间隙 d mm", self.d_var, 1, SERVO_BG, SERVO_FG)
        self._field(fields, "θ °", self.theta_var, 2, SERVO_BG, SERVO_FG)
        servo_buttons = tk.Frame(servo, bg=SERVO_BG)
        servo_buttons.pack(fill=X, pady=(8, 0))
        self._flat_button(servo_buttons, "由间隙算角度", self.compute_from_gap, 0, 0)
        self._flat_button(servo_buttons, "由角度算间隙", self.compute_from_theta, 0, 1)
        self._flat_button(servo_buttons, "设置零位", self.set_servo_zero, 1, 0)
        speed_row = tk.Frame(servo, bg=SERVO_BG)
        speed_row.pack(fill=X, pady=(8, 0))
        tk.Label(speed_row, text="速度", bg=SERVO_BG, fg=SERVO_FG).pack(side=LEFT)
        speed_entry = ttk.Entry(speed_row, textvariable=self.servo_speed_var, width=8)
        speed_entry.pack(side=LEFT, padx=4)
        self.motion_entries.append(speed_entry)
        self.servo_speed_hint = tk.Label(
            servo,
            text=SERVO_SPEED_HINT,
            justify="left",
            anchor="w",
            bg=SERVO_BG,
            fg=SERVO_FG,
            font=(self.app.font[0], 9),
            wraplength=420,
        )
        self.servo_speed_hint.pack(anchor="w", fill=X, pady=(2, 0))
        servo.bind("<Configure>", self._fit_servo_speed_hint, add="+")
        self._prominent_button(servo, "下发距离模式", self.send_distance, "#fff4e0", "#3d2a12")
        self._prominent_button(servo, "回零位", self.return_servo_zero, "#f3d7a1", "#3d2a12")

        step = self._block(columns, "直线导轨 / 步进", STEPPER_BG, STEPPER_FG)
        step.grid(row=0, column=1, sticky="nsew", padx=(4, 0))
        self.dir_var = tk.StringVar(value="0 正转")
        self.acc_var = tk.StringVar(value="20")
        self.target_mm_var = tk.StringVar()
        self.mm_s_var = tk.StringVar(value=cal.mm_per_s or "100")
        self.position_var = tk.StringVar(value="当前位置: 未归零")
        self.hint_label = tk.Label(
            step,
            text=PULSE_HINT,
            justify="left",
            anchor="w",
            bg=STEPPER_BG,
            fg=STEPPER_FG,
            wraplength=300,
        )
        self.hint_label.pack(anchor="w", fill=X)
        self.rail_var = tk.StringVar()
        self.refresh_rail_label()
        self.rail_label = tk.Label(
            step,
            textvariable=self.rail_var,
            justify="left",
            anchor="w",
            bg=STEPPER_BG,
            fg=STEPPER_FG,
            wraplength=300,
        )
        self.rail_label.pack(anchor="w", fill=X, pady=(2, 0))
        step.bind("<Configure>", self._fit_hint, add="+")
        dir_row = tk.Frame(step, bg=STEPPER_BG)
        dir_row.pack(fill=X, pady=2)
        tk.Label(dir_row, text="左归零方向", bg=STEPPER_BG, fg=STEPPER_FG).pack(side=LEFT)
        ttk.Combobox(
            dir_row, textvariable=self.dir_var, values=("0 正转", "1 反转"), width=10, state="readonly"
        ).pack(side=LEFT, padx=4)
        self._inline(step, "加速度", self.acc_var, STEPPER_BG, STEPPER_FG)
        self._inline(step, "速度 mm/s", self.mm_s_var, STEPPER_BG, STEPPER_FG)
        move = tk.Frame(step, bg=STEPPER_BG)
        move.pack(fill=X, pady=(6, 0))
        tk.Label(move, text="距零点 mm", bg=STEPPER_BG, fg=STEPPER_FG).pack(side=LEFT)
        target_entry = ttk.Entry(move, textvariable=self.target_mm_var, width=8)
        target_entry.pack(side=LEFT, padx=4)
        self.motion_entries.append(target_entry)
        self.position_label = tk.Label(
            step,
            textvariable=self.position_var,
            justify="left",
            anchor="w",
            bg=STEPPER_BG,
            fg="#fff8e8",
            font=(self.app.font[0], 12, "bold"),
        )
        self.position_label.pack(anchor="w", fill=X, pady=(8, 2))
        limits = tk.Frame(step, bg=STEPPER_BG)
        limits.pack(anchor="w", fill=X, pady=(2, 0))
        self.left_limit_canvas, self.left_limit_oval = self._limit_badge(limits, "左限位")
        self.right_limit_canvas, self.right_limit_oval = self._limit_badge(limits, "右限位")
        self.left_limit_state = "inactive"
        self.right_limit_state = "inactive"
        self.away_dir: int | None = None
        self.pending_target_mm: float | None = None
        self._left_released = False
        self._right_released = False
        self._arrive_after_id = None
        self._arrive_token = 0
        self._track_target: float | None = None
        self._track_after_id = None
        self._track_token = 0
        self._sample_token = 0
        self._homing = False
        tk.Label(
            step,
            text=LIMIT_NOTE,
            justify="left",
            anchor="w",
            bg=STEPPER_BG,
            fg="#d6e4f5",
            font=(self.app.font[0], 9),
            wraplength=300,
        ).pack(anchor="w", fill=X, pady=(2, 4))
        self.refresh_limit_lamps()
        self._prominent_button(step, "运动到距零点 mm", self.move_to_position, "#f4f8ff", "#10233f")
        self._prominent_button(step, "左有限位回零", lambda: self.home_limit(2), "#d7e6fb", "#10233f")
        self._prominent_button(step, "停止", self.send_stop, "#8f1d1d", "#fff8f6")
        step_buttons = tk.Frame(step, bg=STEPPER_BG)
        step_buttons.pack(fill=X, pady=(4, 0))
        self._flat_button(step_buttons, "读到位", self.read_arrived, 0, 0)
        self.bind("<Configure>", self._fit_status, add="+")
        self.draw()

    def _limit_badge(self, parent, title: str) -> tuple[tk.Canvas, int]:
        box = tk.Frame(parent, bg=STEPPER_BG)
        box.pack(side=LEFT, padx=(0, 12))
        canvas = tk.Canvas(box, width=22, height=22, highlightthickness=0, bg=STEPPER_BG)
        canvas.pack(side=LEFT)
        oval = canvas.create_oval(3, 3, 19, 19, fill=LIMIT_LAMP_COLORS["inactive"], outline="#e5e7eb", width=1)
        tk.Label(box, text=title, bg=STEPPER_BG, fg=STEPPER_FG, font=(self.app.font[0], 11, "bold")).pack(
            side=LEFT, padx=(4, 0)
        )
        return canvas, oval

    def refresh_limit_lamps(self) -> None:
        left, right = inferred_limit_lamps(
            connected=self.app.link is not None,
            homed=self.rail_homed,
            position_mm=self.last_rail_mm,
        )
        if self._left_released and left == "active":
            left = "standby"
        if self._right_released and right == "active":
            right = "standby"
        self.left_limit_state = left
        self.right_limit_state = right
        self.left_limit_canvas.itemconfigure(self.left_limit_oval, fill=LIMIT_LAMP_COLORS[left])
        self.right_limit_canvas.itemconfigure(self.right_limit_oval, fill=LIMIT_LAMP_COLORS[right])

    def _cancel_arrival(self) -> None:
        self._arrive_token += 1
        after_id = self._arrive_after_id
        self._arrive_after_id = None
        self.pending_target_mm = None
        self._track_target = None
        self._sample_token += 1
        if after_id is not None:
            try:
                self.app.after_cancel(after_id)
            except tk.TclError:
                pass
        self._stop_poll()

    def _stop_poll(self) -> None:
        self._track_token += 1
        after_id = self._track_after_id
        self._track_after_id = None
        if after_id is not None:
            try:
                self.app.after_cancel(after_id)
            except tk.TclError:
                pass

    def _start_tracking(self, target_mm: float) -> None:
        self._homing = False
        self._track_target = target_mm
        self._arm_poll()

    def _arm_poll(self) -> None:
        self._stop_poll()
        if self._track_target is None:
            return
        token = self._track_token
        self._track_after_id = self.app.after(LIMIT_POLL_MS, lambda mark=token: self._poll_position(mark))

    def _poll_position(self, token: int) -> None:
        if token != self._track_token:
            return
        self._track_after_id = None
        if self.app.link is None or self._homing or self._track_target is None:
            return
        if getattr(self.app, "_scan_after_id", None):
            self._arm_poll()
            return
        player = getattr(self.app, "player", None)
        if player is not None and player.stepper_poll_busy(self.index):
            self._arm_poll()
            return
        self.app.send({"cmd": "stepper", "gimbal": self.index + 1, "op": "read_pos"})
        if self._track_target is not None:
            self._arm_poll()

    def begin_homing(self) -> None:
        """回零期间固件自己轮询 0x96。这时再读 0x2A 会把应答抢进状态机。"""
        self._stop_poll()
        self._track_target = None
        self._homing = True

    def abandon_homing(self) -> None:
        self._homing = False

    def stop_motion_watch(self, *, read_back: bool) -> None:
        self._homing = False
        self._cancel_arrival()
        if read_back and self.app.link is not None:
            self.request_position_sample()

    def request_position_sample(self, delay_ms: int = 80) -> None:
        self._sample_token += 1
        token = self._sample_token
        self.app.after(max(1, delay_ms), lambda mark=token: self._send_position_sample(mark))

    def _send_position_sample(self, token: int) -> None:
        if token != self._sample_token:
            return
        if self.app.link is None or not self.rail_homed or self._homing:
            return
        # 未接入的站读 0x2A 不会有应答，固件会报「这一笔只读没有得到可用数据」。
        if self.platform_state != "online":
            return
        self.app.send({"cmd": "stepper", "gimbal": self.index + 1, "op": "read_pos"})

    def note_live_rail_mm(self, mm: float) -> None:
        """运动中的 0x2A。更新灯，取消猜到位的定时器，接近目标后停止轮询。"""
        if self._left_released and mm > LEFT_LIMIT_MM:
            self._left_released = False
        if self._right_released and mm < RIGHT_LIMIT_MM:
            self._right_released = False
        self.last_rail_mm = mm
        self.rail_homed = True
        self.position_var.set(f"当前位置: {mm:.1f} mm")
        self.refresh_limit_lamps()
        self._arrive_token += 1
        after_id = self._arrive_after_id
        self._arrive_after_id = None
        if after_id is not None:
            try:
                self.app.after_cancel(after_id)
            except tk.TclError:
                pass
        target = self._track_target
        if target is not None and abs(mm - target) <= LIMIT_SETTLE_MM:
            self._stop_poll()
            self._track_target = None
            self.pending_target_mm = None

    def _schedule_arrival(self, target_mm: float, distance_mm: float) -> None:
        self._cancel_arrival()
        self.pending_target_mm = target_mm
        try:
            speed = float(self.mm_s_var.get())
        except (TypeError, ValueError):
            speed = None
        delay = arrival_delay_ms(distance_mm=distance_mm, mm_per_s=speed)
        token = self._arrive_token
        self._arrive_after_id = self.app.after(max(1, delay), lambda mark=token: self._complete_pending_arrival(mark))

    def _complete_pending_arrival(self, token: int) -> None:
        if token != self._arrive_token or self.pending_target_mm is None:
            return
        target = self.pending_target_mm
        self._arrive_after_id = None
        self.pending_target_mm = None
        self._left_released = False
        self._right_released = False
        if self.rail_homed and self.app.link is not None:
            self.note_rail_position(target)

    def _event_for_this_stepper(self, event: dict) -> bool:
        gimbal = event.get("gimbal")
        station = event.get("station")
        if gimbal is not None:
            try:
                if int(gimbal) != self.index + 1:
                    return False
            except (TypeError, ValueError):
                return False
        if station is not None:
            try:
                if int(station) != self.index + 1:
                    return False
            except (TypeError, ValueError):
                return False
        return gimbal is not None or station is not None

    def note_rail_arrived(self, event: dict) -> None:
        if not self._event_for_this_stepper(event) or self.pending_target_mm is None:
            return
        arrived = event.get("arrived") == 1
        if event.get("evt") == "reg_read" and event.get("ok"):
            try:
                reg = int(event.get("reg"))
                function = event.get("fc")
                value = int((event.get("values") or [None])[0])
            except (TypeError, ValueError, IndexError):
                reg = None
                function = None
                value = None
            if reg == 0x30 and value is not None and (function in (None, 4)) and (value & 0xFF) == 1:
                arrived = True
        if not arrived:
            return
        target = self.pending_target_mm
        self._cancel_arrival()
        self._left_released = False
        self._right_released = False
        self.note_rail_position(target)

    def note_stepper_reg_read(self, event: dict) -> None:
        if event.get("evt") != "reg_read":
            return
        try:
            reg = int(event.get("reg"))
            function = int(event.get("fc"))
        except (TypeError, ValueError):
            return
        if not self._event_for_this_stepper(event):
            return
        if function == 4 and reg == HOME_STATUS_REG and self._homing and event.get("ok"):
            try:
                status = int((event.get("values") or [None])[0]) & 0xFF
            except (TypeError, ValueError, IndexError):
                return
            if status == 2:
                self.note_rail_position(0.0)
            return
        if function != 4 or reg != 0x2A:
            return
        if not event.get("ok"):
            self.refresh_limit_lamps()
            return
        values = event.get("values") or []
        if len(values) < 2:
            self.refresh_limit_lamps()
            return
        try:
            raw = ((int(values[0]) & 0xFFFF) << 16) | (int(values[1]) & 0xFFFF)
        except (TypeError, ValueError):
            return
        if raw >= 0x80000000:
            raw -= 0x100000000
        current = -raw if self.away_dir == 1 else raw
        per_mm = _blank_number(self.cal.counts_per_mm)
        if self.rail_homed and per_mm is not None and float(per_mm) > 0:
            mm = current / float(per_mm)
        elif self.rail_homed and current == 0:
            mm = 0.0
        else:
            self.refresh_limit_lamps()
            return
        if self._track_target is not None:
            self.note_live_rail_mm(mm)
            return
        self.note_rail_position(mm)

    def _block(self, parent, title: str, bg: str, fg: str) -> tk.Frame:
        block = tk.Frame(parent, bg=bg, padx=8, pady=8, highlightthickness=1, highlightbackground=fg)
        tk.Label(block, text=title, bg=bg, fg=fg, font=(self.app.font[0], 11, "bold")).pack(anchor="w", pady=(0, 4))
        return block

    def _prominent_button(self, parent, text: str, command, bg: str, fg: str) -> None:
        button = tk.Button(
            parent,
            text=text,
            command=command,
            font=(self.app.font[0], 13, "bold"),
            bg=bg,
            fg=fg,
            activebackground=bg,
            activeforeground=fg,
            disabledforeground="#ece7e1",
            relief="raised",
            bd=2,
            padx=8,
            pady=4,
        )
        button._gimbal_face = {"bg": bg, "fg": fg, "disabled_bg": "#6e675f", "disabled_fg": "#ece7e1"}
        button.pack(fill=X, pady=3, ipady=2)
        self.motion_buttons.append(button)

    def _flat_button(self, parent, text: str, command, row: int, column: int) -> None:
        bg, fg = "#fff6e4", "#2b1d08"
        button = tk.Button(
            parent,
            text=text,
            command=command,
            font=(self.app.font[0], 11, "bold"),
            bg=bg,
            fg=fg,
            activebackground="#ffe3b8",
            activeforeground=fg,
            disabledforeground="#ece7e1",
            relief="raised",
            bd=2,
            padx=6,
            pady=3,
        )
        button._gimbal_face = {"bg": bg, "fg": fg, "disabled_bg": "#6e675f", "disabled_fg": "#ece7e1"}
        button.grid(row=row, column=column, sticky="ew", padx=2, pady=2)
        parent.columnconfigure(column, weight=1)
        self.motion_buttons.append(button)

    def refresh_rail_label(self) -> None:
        self.rail_var.set(
            f"导程 {self.cal.lead_mm} mm/圈（丝杆）。每圈 {self.cal.pulses_per_rev} 计数（电机）。"
            f"减速比 {self.cal.reduction_ratio}。counts/mm = {self.cal.counts_per_mm}。"
        )

    def _fit_hint(self, _event=None) -> None:
        width = max(180, self.hint_label.master.winfo_width() - 20)
        self.hint_label.configure(wraplength=width)
        if hasattr(self, "rail_label"):
            self.rail_label.configure(wraplength=width)

    def _fit_servo_speed_hint(self, _event=None) -> None:
        if not hasattr(self, "servo_speed_hint"):
            return
        width = max(220, self.servo_speed_hint.master.winfo_width() - 20)
        self.servo_speed_hint.configure(wraplength=width)

    def _fit_status(self, _event=None) -> None:
        width = max(240, self.winfo_width() - 24)
        self.status_label.configure(wraplength=width)

    def _field(self, parent, label: str, variable: tk.StringVar, column: int, bg: str, fg: str) -> None:
        box = tk.Frame(parent, bg=bg)
        box.grid(row=0, column=column, padx=(0, 6), sticky="ew")
        parent.columnconfigure(column, weight=1)
        tk.Label(box, text=label, bg=bg, fg=fg).pack(anchor="w")
        entry = ttk.Entry(box, textvariable=variable, width=8)
        entry.pack(fill=X)
        self.motion_entries.append(entry)

    def _inline(self, parent, label: str, variable: tk.StringVar, bg: str, fg: str) -> None:
        row = tk.Frame(parent, bg=bg)
        row.pack(fill=X, pady=1)
        tk.Label(row, text=label, width=10, anchor="w", bg=bg, fg=fg).pack(side=LEFT)
        entry = ttk.Entry(row, textvariable=variable, width=12)
        entry.pack(side=LEFT, fill=X, expand=True)
        self.motion_entries.append(entry)

    def set_locked(self, locked: bool) -> None:
        self.script_locked = locked
        self._apply_enabled()

    def show_platform(self, state: str) -> None:
        self.platform_state = state
        if state == "online":
            self.presence_var.set("在线")
        elif state == "absent":
            self.presence_var.set("未接入。运动、校准和设置零位已锁住。")
        elif state == "fault":
            self.presence_var.set("异常。步进和舵机只有一台应答，已锁住。")
        else:
            self.presence_var.set("未扫描")
        self.presence_locked = state in {"absent", "fault"}
        self._retitle()
        self._apply_enabled()

    def _retitle(self) -> None:
        short = {"online": "在线", "absent": "未接入", "fault": "异常"}.get(self.platform_state, "未扫描")
        self.configure(
            text=f"  {NAMES[self.index]} · {short}    步进站号 {self.index + 1}    舵机站号 {self.index + 11}  "
        )

    def _apply_enabled(self) -> None:
        state = "disabled" if self.script_locked or self.presence_locked else "normal"
        for widget in self.motion_buttons + self.motion_entries:
            widget.configure(state=state)
            face = getattr(widget, "_gimbal_face", None)
            if not face:
                continue
            if state == "disabled":
                widget.configure(bg=face["disabled_bg"], fg=face["disabled_fg"])
            else:
                widget.configure(bg=face["bg"], fg=face["fg"])

    def remember_geometry(self) -> None:
        self.cal.arm_length_mm = self.l_var.get().strip()
        self.cal.gap_mm = self.d_var.get().strip()
        self.cal.theta_deg = self.theta_var.get().strip()
        self.cal.mm_per_s = self.mm_s_var.get().strip()
        self.cal.servo_speed = self.servo_speed_var.get().strip()

    def _servo_speed_write(self) -> tuple[dict | None, str | None]:
        value, error = parse_servo_speed(self.servo_speed_var.get())
        if error or value is None:
            return None, error
        reg = _register_address(self.cal.speed_reg)
        if reg is None:
            return None, "没有运行速度寄存器地址，不能下发速度。请在标定里确认 131。"
        return (
            {"cmd": "servo", "gimbal": self.index + 1, "op": "write", "reg": reg, "value": value},
            None,
        )

    def compute_from_gap(self) -> None:
        try:
            theta = theta_deg_from_gap(float(self.l_var.get()), float(self.d_var.get()))
        except (ValueError, TypeError) as exc:
            self.geometry_ok = False
            self.status.set(str(exc) if "必须" in str(exc) or "之间" in str(exc) else "臂长和间隙需要是数字")
            self.draw()
            return
        self.geometry_ok = True
        self.theta_var.set(f"{theta:.6f}".rstrip("0").rstrip("."))
        self.status.set(f"θ = arcsin(1 − d/l) = {self.theta_var.get()}°，顺时针。")
        self.remember_geometry()
        self.draw()

    def compute_from_theta(self) -> None:
        try:
            gap = gap_mm_from_theta(float(self.l_var.get()), float(self.theta_var.get()))
        except (ValueError, TypeError) as exc:
            self.geometry_ok = False
            self.status.set(str(exc) if "必须" in str(exc) or "0–90" in str(exc) else "臂长和角度需要是数字")
            self.draw()
            return
        self.geometry_ok = True
        self.d_var.set(f"{gap:.6f}".rstrip("0").rstrip("."))
        self.status.set(f"d = l·(1 − sin θ) = {self.d_var.get()} mm。")
        self.remember_geometry()
        self.draw()

    def draw(self) -> None:
        canvas = self.canvas
        canvas.delete("all")
        width, height = 210, 112
        try:
            theta = float(self.theta_var.get())
            if theta < 0 or theta > 90:
                raise ValueError
        except ValueError:
            canvas.create_text(width / 2, height / 2, text="待计算", fill="#c4c7ce", font=(self.app.font[0], 10))
            return
        span = 72
        origin_x, origin_y = 24, 12
        line_y = origin_y + span
        canvas.create_line(12, line_y, width - 12, line_y, fill="#8ab4f8", width=2)
        canvas.create_text(width - 46, line_y - 12, text="直线 n", fill="#8ab4f8", font=(self.app.font[0], 9))
        radians = math.radians(theta)
        end_x = origin_x + span * math.cos(radians)
        end_y = origin_y + span * math.sin(radians)
        canvas.create_line(origin_x, origin_y, end_x, end_y, fill="#f0c674", width=3)
        canvas.create_line(end_x, end_y, end_x, line_y, fill="#81c995", dash=(3, 2))
        canvas.create_oval(origin_x - 3, origin_y - 3, origin_x + 3, origin_y + 3, fill="#e8eaed", outline="")
        canvas.create_oval(end_x - 3, end_y - 3, end_x + 3, end_y + 3, fill="#81c995", outline="")
        canvas.create_text(
            12, height - 10, text="0° 平行直线，顺时针摆向直线", fill="#9aa0a6", anchor="w", font=(self.app.font[0], 8)
        )

    def send_distance(self) -> None:
        self.compute_from_gap()
        if not self.geometry_ok:
            return
        self.app.send_gimbal_config(self.index)
        try:
            theta = float(self.theta_var.get())
            zero = _blank_number(self.cal.zero_counts)
            per_rev = _blank_number(self.cal.counts_per_rev)
            if zero is not None and per_rev is not None and float(per_rev) > 0:
                counts = theta_to_counts(theta, float(zero), float(per_rev), self.cal.clockwise_positive)
                limited = servo_target_message(counts, float(zero), float(per_rev))
                if limited:
                    self.status.set(limited)
                    return
        except (TypeError, ValueError) as exc:
            self.status.set(str(exc))
            return
        speed_write, speed_error = self._servo_speed_write()
        if speed_error:
            self.status.set(speed_error)
            return
        self.remember_geometry()
        if self.app.link is not None and self.app.armed.get():
            self.app.record_servo(self.index, float(self.theta_var.get()))
        if speed_write is not None:
            self.app.send(speed_write)
        self.app.send(
            {
                "cmd": "servo",
                "gimbal": self.index + 1,
                "op": "distance",
                "l_mm": float(self.l_var.get()),
                "d_mm": float(self.d_var.get()),
            }
        )

    def note_rail_position(self, mm: float) -> None:
        self._cancel_arrival()
        self._left_released = False
        self._right_released = False
        self.last_rail_mm = mm
        self.rail_homed = True
        self.position_var.set(f"当前位置: {mm:.1f} mm")
        self.refresh_limit_lamps()

    def apply_homed(self, event: dict) -> None:
        self._homing = False
        self._cancel_arrival()
        self._left_released = False
        self._right_released = False
        if event.get("ok"):
            self.rail_homed = True
            if "away_dir" in event:
                try:
                    self.away_dir = int(event.get("away_dir")) & 1
                except (TypeError, ValueError):
                    self.away_dir = None
            elif "home_dir" in event:
                try:
                    self.away_dir = int(event.get("home_dir")) & 1 ^ 1
                except (TypeError, ValueError):
                    self.away_dir = None
            self.last_rail_mm = 0.0
            self.position_var.set("当前位置: 0.0 mm")
            self.status.set("左限位回零完成，当前位置已清零。")
            self.refresh_limit_lamps()
            return
        self.rail_homed = False
        self.last_rail_mm = None
        self.position_var.set("当前位置: 未归零")
        self.status.set(str(event.get("msg") or "回零失败，位置未清零"))
        self.refresh_limit_lamps()

    def apply_rail_move(self, event: dict) -> None:
        if not event.get("ok"):
            self.status.set(str(event.get("msg") or "没有移动"))
            return
        per_mm, _pulses, _error = rail_counts_for(self.cal)
        target_mm = _reported_mm(event.get("mm"))
        target_counts = event.get("target_counts")
        if target_mm is None and per_mm and _is_number(target_counts):
            target_mm = float(target_counts) / per_mm
        delta = event.get("delta_counts")
        if per_mm and _is_number(delta):
            distance_mm = abs(float(delta)) / per_mm
        elif target_mm is not None and self.last_rail_mm is not None:
            distance_mm = abs(target_mm - self.last_rail_mm)
        else:
            distance_mm = 0.0
        if _is_number(delta) and float(delta) == 0:
            distance_mm = 0.0
        if target_mm is not None and self.last_rail_mm is not None and distance_mm > 0:
            if self.last_rail_mm <= LEFT_LIMIT_MM and target_mm > LEFT_LIMIT_MM:
                self._left_released = True
            if self.last_rail_mm >= RIGHT_LIMIT_MM and target_mm < RIGHT_LIMIT_MM:
                self._right_released = True
            self.refresh_limit_lamps()
            self._schedule_arrival(target_mm, distance_mm)
            self._start_tracking(target_mm)
        direction = {"away": "离开零点", "toward": "回到零点", "stay": "已在目标"}.get(
            str(event.get("direction") or ""), str(event.get("direction") or "")
        )
        self.status.set(f"距零点运动：{direction}。")

    def move_to_position(self) -> None:
        per_mm, pulses, ratio_error = rail_counts_for(self.cal)
        if ratio_error:
            self.status.set(ratio_error + "。不下发。")
            return
        self.cal.counts_per_mm = counts_text_from_inputs(
            self.cal.pulses_per_rev, self.cal.lead_mm, self.cal.reduction_ratio
        )[0] or ""
        try:
            acc = float(self.acc_var.get())
        except ValueError:
            acc = None
        planned, reason = plan_rail_move(
            self.target_mm_var.get(),
            self.mm_s_var.get(),
            acc=acc,
            counts_per_mm_value=per_mm,
            pulses_per_rev=pulses,
            homed=self.rail_homed,
            armed=bool(self.app.armed.get()),
            platform_state=self.platform_state,
        )
        if reason or planned is None:
            self.status.set(reason or "不能运动到指定位置")
            return
        self.status.set("正在读取当前位置，并自动选择离开或回到零点的方向。")
        self.app.send_gimbal_config(self.index)
        if self.app.link is not None and self.app.armed.get():
            self.app.record_mm(self.index, planned["mm"])
        self.app.send(
            {
                "cmd": "stepper",
                "gimbal": self.index + 1,
                "op": "abs_mm",
                "acc": planned["acc"],
                "speed_rpm": planned["speed_rpm"],
                "mm": planned["mm"],
            }
        )

    def send_stop(self) -> None:
        self._cancel_arrival()
        if self.app.link is not None:
            self.app.record_stop(self.index)
        self.app.send({"cmd": "stepper", "gimbal": self.index + 1, "op": "stop"})

    def read_arrived(self) -> None:
        self.app.send({"cmd": "stepper", "gimbal": self.index + 1, "op": "read_arrived"})

    def _homing_plan(self) -> tuple[dict | None, str | None]:
        per_mm, pulses, ratio_error = rail_counts_for(self.cal)
        if ratio_error:
            return None, ratio_error + "。不下发。"
        return plan_homing_speed(
            self.mm_s_var.get(),
            counts_per_mm_value=per_mm,
            pulses_per_rev=pulses,
        )

    def home_limit(self, kind: int) -> None:
        try:
            direction = int(self.dir_var.get().split()[0])
        except (ValueError, IndexError):
            self.status.set("有限位回零需要左归零方向。")
            return
        planned, reason = self._homing_plan()
        if reason or planned is None:
            self.status.set(reason or "回零速度无效")
            return
        self._cancel_arrival()
        if self.right_limit_state == "active" or (
            self.last_rail_mm is not None and self.last_rail_mm >= RIGHT_LIMIT_MM
        ):
            self._right_released = True
            self.refresh_limit_lamps()
        if kind == 2 and self.app.link is not None and self.app.armed.get():
            self.app.record_home(self.index)
        elif kind != 2 and self.app.recorder.recording:
            self.app.script_status.set("右限位回零不写入脚本。HOME 只对应左有限位。")
        self.app.send(
            {
                "cmd": "stepper",
                "gimbal": self.index + 1,
                "op": "home_limit",
                "kind": kind,
                "dir": direction,
                "speed_rpm": planned["speed_rpm"],
            }
        )
        if kind == 2 and planned["capped"]:
            self.status.set("左有限位回零已按 50 mm/s 封顶执行。先打开两端限位，到位后把当前位置清零。")
        elif kind == 2:
            self.status.set("正在左限位回零：先打开两端限位，到位后把当前位置清零。")

    def open_calibration(self) -> None:
        CalibrationDialog(self.app, self)

    def calibrate_this(self) -> None:
        if self.app.link is None:
            self.status.set("未连接。校准只准备这一台，其它台不动。")
            return
        if not self.app.armed.get():
            self.status.set("请先解锁")
            return
        try:
            direction = int(self.dir_var.get().split()[0])
        except (ValueError, IndexError):
            self.status.set("校准需要左归零方向。")
            return
        planned, reason = self._homing_plan()
        if reason or planned is None:
            self.status.set(reason or "回零速度无效")
            return
        self.app.send_gimbal_config(self.index)
        if self.app.recorder.recording:
            self.app.script_status.set("校准不会写入脚本。")
        if planned["capped"]:
            self.status.set(f"{NAMES[self.index]} 正在校准，回零已按 50 mm/s 封顶。只动这一台的步进和舵机。")
        else:
            self.status.set(f"{NAMES[self.index]} 正在校准。只动这一台的步进和舵机。")
        self.app.send(
            {
                "cmd": "stepper",
                "gimbal": self.index + 1,
                "op": "calibrate",
                "dir": direction,
                "speed_rpm": planned["speed_rpm"],
            }
        )

    def set_servo_zero(self) -> None:
        if not self.cal.lock_reg.strip() or not self.cal.fault_reset_reg.strip():
            self.status.set("缺少锁标志或故障复位寄存器。请在标定里点「恢复默认地址」，不下发。")
            return
        if self.app.link is None:
            self.status.set("未连接，零位不会写入。")
            return
        if not self.app.armed.get():
            self.status.set("请先解锁")
            return
        first = ConfirmDialog.ask(
            self.app,
            "设置零位",
            f"只把 {NAMES[self.index]} 的当前位置写成中位。锁标志地址 133，故障复位地址 134，来自实机内存表。",
        )
        if not first:
            return
        second = ConfirmDialog.ask(
            self.app,
            "再次确认",
            "将先把锁标志写 0，再向故障复位写 4，然后把锁标志写回 1，并读回当前位置。不会写地址 40，也不会带动其它台。",
        )
        if not second:
            return
        self.issue_set_center()

    def issue_set_center(self) -> None:
        if self.app.recorder.recording:
            self.app.script_status.set("设置零位不会写入脚本。")
        self.app.send_gimbal_config(self.index)
        self._awaiting_center = True
        self.status.set("正在把当前位置写成中位，并读回寄存器。")
        self.app.send({"cmd": "servo", "gimbal": self.index + 1, "op": "set_center"})

    def note_center_read(self, event: dict) -> None:
        if not getattr(self, "_awaiting_center", False) or event.get("evt") != "reg_read" or not event.get("ok"):
            return
        try:
            reg = int(event.get("reg"))
            values = event.get("values") or []
            reading = int(values[0])
        except (TypeError, ValueError, IndexError):
            return
        expected_reg = _blank_number(self.cal.position_reg)
        expected_station = _blank_number(self.cal.servo_station)
        if expected_station is None:
            expected_station = 11 + self.index
        station = event.get("station")
        if expected_reg is None or reg != int(expected_reg):
            return
        if station is not None and int(station) != int(expected_station):
            return
        self._awaiting_center = False
        self.cal.zero_counts = str(reading)
        self.cal.zero_set = True
        save_config(self.app.config)
        self.app.send_gimbal_config(self.index)
        per_rev = _blank_number(self.cal.counts_per_rev)
        midpoint = int(round(float(per_rev) / 2)) if per_rev else 2048
        if abs(reading - midpoint) > 20:
            self.status.set(
                f"中位指令已发出，读回当前位置 = {reading}，离 {midpoint} 较远，舵机寄存器可能未生效。"
            )
        else:
            self.status.set(f"中位写入完成，读回当前位置 = {reading}")
        dialog = getattr(self, "calibration_dialog", None)
        if dialog is not None:
            try:
                if dialog.winfo_exists():
                    dialog.vars["zero_counts"].set(str(reading))
                    dialog.read_report.set(self.status.get() + "\n" + notes_text())
            except tk.TclError:
                pass

    def return_servo_zero(self) -> None:
        planned, reason = plan_servo_return_zero(
            connected=self.app.link is not None,
            armed=bool(self.app.armed.get()),
            platform_state=self.platform_state,
            zero_set=bool(self.cal.zero_set),
            target_reg=_blank_number(self.cal.target_reg),
            zero_counts=_blank_number(self.cal.zero_counts),
            counts_per_rev=_blank_number(self.cal.counts_per_rev),
        )
        if reason or planned is None:
            self.status.set(reason or "不能回零位")
            return
        speed_write, speed_error = self._servo_speed_write()
        if speed_error:
            self.status.set(speed_error)
            return
        self.remember_geometry()
        self.app.send_gimbal_config(self.index)
        if self.app.recorder.recording:
            self.app.record_servo(self.index, 0)
        if speed_write is not None:
            self.app.send(speed_write)
        self.app.send({"cmd": "servo", "gimbal": self.index + 1, "op": "angle", "theta_deg": 0})
        self.last_servo_deg = 0
        self.theta_var.set("0")
        self.draw()
        self.status.set(
            f"回零位：只动这一台，θ = 0°，目标计数 {planned['counts']}（θ0）。"
            "只写绝对位置，帧里没有转向。工作角度在顺时针 0–90° 内时，回到 0° 的最短路径是逆时针。急停仍可用。"
        )


class CalibrationDialog(ttk.Toplevel):
    def __init__(self, app: "GimbalApp", card: GimbalCard) -> None:
        super().__init__(app)
        self.app = app
        self.card = card
        self.card.calibration_dialog = self
        self.title(f"{NAMES[card.index]} 标定")
        cal = card.cal
        self.vars = {
            "pulses_per_rev": tk.StringVar(value=cal.pulses_per_rev),
            "lead_mm": tk.StringVar(value=cal.lead_mm),
            "reduction_ratio": tk.StringVar(value=cal.reduction_ratio or str(MOTOR_REVS_PER_SCREW_REV)),
            "servo_station": tk.StringVar(value=cal.servo_station),
            "zero_counts": tk.StringVar(value=cal.zero_counts),
            "counts_per_rev": tk.StringVar(value=cal.counts_per_rev),
            "target_reg": tk.StringVar(value=cal.target_reg),
            "torque_reg": tk.StringVar(value=cal.torque_reg),
            "speed_reg": tk.StringVar(value=cal.speed_reg),
            "position_reg": tk.StringVar(value=cal.position_reg),
            "counts_per_mm": tk.StringVar(value=cal.counts_per_mm),
            "lock_reg": tk.StringVar(value=cal.lock_reg),
            "fault_reset_reg": tk.StringVar(value=cal.fault_reset_reg),
        }
        self.direction_var = tk.StringVar(
            value=SERVO_DIRECTION_CW if cal.clockwise_positive else SERVO_DIRECTION_CCW
        )
        self.resizable(True, True)
        shell = ttk.Frame(self, padding=(8, 8, 8, 6))
        shell.pack(fill=BOTH, expand=True)
        shell.rowconfigure(0, weight=1)
        shell.columnconfigure(0, weight=1)
        scroll_host = ttk.Frame(shell)
        scroll_host.grid(row=0, column=0, sticky="nsew")
        self._form_canvas = tk.Canvas(scroll_host, highlightthickness=0, bd=0)
        scroll = ttk.Scrollbar(scroll_host, orient="vertical", command=self._form_canvas.yview)
        self._form_canvas.configure(yscrollcommand=scroll.set)
        scroll.pack(side=RIGHT, fill="y")
        self._form_canvas.pack(side=LEFT, fill=BOTH, expand=True)
        form = ttk.Frame(self._form_canvas, padding=8)
        self._form_window = self._form_canvas.create_window((0, 0), window=form, anchor="nw")
        form.bind("<Configure>", self._fit_calibration_form)
        self._form_canvas.bind("<Configure>", self._fit_calibration_form)
        ttk.Label(
            form,
            text=(
                "导程是丝杆一圈的行程，默认 75 mm。减速比默认 2.5：电机转 2.5 圈，丝杆转 1 圈。"
                "改导程、减速比或每圈脉冲时，counts/mm 自动按「每圈脉冲 × 减速比 / 导程」计算。"
            ),
            wraplength=480,
        ).pack(anchor="w", pady=(0, 8))
        stepper = self._section(form, "直线导轨 / 步进", STEPPER_BG, STEPPER_FG)
        for label, key in (
            ("步进每圈脉冲", "pulses_per_rev"),
            ("导程 mm/圈", "lead_mm"),
            ("减速比", "reduction_ratio"),
            ("counts/mm", "counts_per_mm"),
        ):
            self._row(stepper, label, key, STEPPER_BG, STEPPER_FG, readonly=key == "counts_per_mm")
        self.ratio_hint = tk.StringVar(value="")
        tk.Label(stepper, textvariable=self.ratio_hint, bg=STEPPER_BG, fg="#ffd0c8", wraplength=440, justify="left").pack(
            anchor="w"
        )
        for key in ("pulses_per_rev", "lead_mm", "reduction_ratio"):
            self.vars[key].trace_add("write", self._sync_counts)
        self._sync_counts()
        ttk.Button(
            stepper,
            text="填入每圈 51200 计数（手册值，counts/mm 随之重算）",
            command=self.fill_51200,
            bootstyle="link",
        ).pack(anchor="w")
        servo = self._section(form, "摇臂 / 舵机", SERVO_BG, SERVO_FG)
        tk.Label(
            servo,
            text=(
                "站号、每圈计数和寄存器地址已按实机内存表填好，仍可修改。"
                "旧配置里空白的这些项会在打开时补上，已经填写的保持原样。θ0 仍要实测。"
            ),
            bg=SERVO_BG,
            fg=SERVO_FG,
            wraplength=460,
            justify="left",
        ).pack(anchor="w", pady=(0, 4))
        for label, key in (
            ("舵机站号", "servo_station"),
            ("θ0 计数", "zero_counts"),
            ("舵机每圈计数", "counts_per_rev"),
        ):
            self._row(servo, label, key, SERVO_BG, SERVO_FG)
        self.memory_vars = {key: tk.StringVar(value="—") for key in SERVO_MEMORY_KEYS}
        self.memory_entries: dict[str, ttk.Entry] = {}
        self._memory_header(servo)
        for label, key in (
            ("目标位置寄存器", "target_reg"),
            ("扭矩寄存器", "torque_reg"),
            ("运行速度寄存器", "speed_reg"),
            ("当前位置寄存器", "position_reg"),
            ("锁标志寄存器", "lock_reg"),
            ("故障复位寄存器", "fault_reset_reg"),
        ):
            self._row(servo, label, key, SERVO_BG, SERVO_FG, memory=True)
            self.vars[key].trace_add("write", lambda *_args, name=key: self.memory_vars[name].set("—"))
            if key == "speed_reg":
                tk.Label(
                    servo,
                    text=SERVO_SPEED_DIALOG_HINT,
                    bg=SERVO_BG,
                    fg=SERVO_FG,
                    justify="left",
                    anchor="w",
                    wraplength=440,
                    font=(self.app.font[0], 9),
                ).pack(anchor="w", pady=(0, 2))
        direction_row = tk.Frame(servo, bg=SERVO_BG)
        direction_row.pack(fill=X, pady=2)
        tk.Label(direction_row, text="舵机运动方向", width=16, anchor="w", bg=SERVO_BG, fg=SERVO_FG).pack(side=LEFT)
        ttk.Combobox(
            direction_row,
            textvariable=self.direction_var,
            values=(SERVO_DIRECTION_CW, SERVO_DIRECTION_CCW),
            state="readonly",
            width=36,
        ).pack(side=LEFT, fill=X, expand=True)
        ttk.Button(servo, text="恢复本台站号和每圈 4096", command=self.fill_4096, bootstyle="link").pack(anchor="w")
        ttk.Button(servo, text="恢复默认地址", command=self.fill_reference, bootstyle="link").pack(anchor="w")
        ttk.Label(form, text=SM2924_REFERENCE["source"], wraplength=480).pack(anchor="w", pady=6)
        read_row = ttk.Frame(form)
        read_row.pack(fill=X, pady=(4, 0))
        ttk.Button(read_row, text="从设备读取", command=self.read_from_device).pack(side=LEFT)
        self.use_zero_button = ttk.Button(read_row, text="用作 θ0", command=self.use_as_zero)
        self.use_zero_button.pack(side=LEFT, padx=8)
        self.read_report = tk.StringVar(value="尚未读取。\n" + notes_text())
        ttk.Label(form, textvariable=self.read_report, wraplength=480, justify="left").pack(anchor="w", pady=6)
        bar = ttk.Frame(shell)
        bar.grid(row=1, column=0, sticky="ew", pady=(8, 0))
        ttk.Button(bar, text="取消", command=self._close).pack(side=RIGHT)
        self.save_button = ttk.Button(bar, text="保存", command=self.save, bootstyle="success")
        self.save_button.pack(side=RIGHT, padx=(0, 8))
        self.pending_position: int | None = None
        self._servo_probe = servo_position_probe("")
        self._stepper_probe = stepper_position_probe()
        self._waiting: set[str] = set()
        self._read_lines: dict[str, str] = {}
        self._token = 0
        self.protocol("WM_DELETE_WINDOW", self._close)
        self._bind_calibration_scroll(form)
        self._bind_calibration_scroll(self._form_canvas)
        self.update_idletasks()
        screen_h = max(int(self.winfo_screenheight()), 1)
        screen_w = max(int(self.winfo_screenwidth()), 1)
        form.update_idletasks()
        bar.update_idletasks()
        chrome = bar.winfo_reqheight() + 28
        desired_h = form.winfo_reqheight() + chrome
        height = min(desired_h, max(360, int(screen_h * 0.85)))
        width = min(max(580, form.winfo_reqwidth() + 36), int(screen_w * 0.92))
        self._form_canvas.configure(height=max(160, height - chrome), width=max(520, width - 36))
        self.geometry(f"{width}x{height}")
        self.minsize(520, min(360, height))
        polish_buttons(self)

    def _fit_calibration_form(self, _event=None) -> None:
        canvas = getattr(self, "_form_canvas", None)
        if canvas is None:
            return
        try:
            canvas.configure(scrollregion=canvas.bbox("all"))
            canvas.itemconfigure(self._form_window, width=canvas.winfo_width())
        except tk.TclError:
            return

    def _bind_calibration_scroll(self, widget: tk.Misc) -> None:
        widget.bind("<MouseWheel>", self._scroll_calibration, add="+")
        widget.bind("<Button-4>", self._scroll_calibration, add="+")
        widget.bind("<Button-5>", self._scroll_calibration, add="+")
        for child in widget.winfo_children():
            self._bind_calibration_scroll(child)

    def _scroll_calibration(self, event) -> str:
        canvas = getattr(self, "_form_canvas", None)
        if canvas is None:
            return ""
        if getattr(event, "delta", 0):
            steps = int(-event.delta / 120) or (-1 if event.delta > 0 else 1)
            canvas.yview_scroll(steps, "units")
        elif getattr(event, "num", None) == 4:
            canvas.yview_scroll(-3, "units")
        elif getattr(event, "num", None) == 5:
            canvas.yview_scroll(3, "units")
        return "break"

    def _section(self, parent, title: str, bg: str, fg: str) -> tk.Frame:
        block = tk.Frame(parent, bg=bg, padx=10, pady=8)
        block.pack(fill=X, pady=4)
        tk.Label(block, text=title, bg=bg, fg=fg, font=(self.app.font[0], 11, "bold")).pack(anchor="w", pady=(0, 4))
        return block

    def _memory_header(self, parent) -> None:
        row = tk.Frame(parent, bg=SERVO_BG)
        row.pack(fill=X, pady=(4, 0))
        tk.Label(row, text="项目名称", width=16, anchor="w", bg=SERVO_BG, fg=SERVO_FG).pack(side=LEFT)
        tk.Label(row, text="寄存器地址", width=18, anchor="w", bg=SERVO_BG, fg=SERVO_FG).pack(side=LEFT)
        tk.Label(row, text="当前内存值", anchor="w", bg=SERVO_BG, fg=SERVO_FG).pack(side=LEFT, padx=(8, 0))

    def _row(self, parent, label: str, key: str, bg: str, fg: str, readonly: bool = False, memory: bool = False) -> None:
        row = tk.Frame(parent, bg=bg)
        row.pack(fill=X, pady=2)
        tk.Label(row, text=label, width=16, anchor="w", bg=bg, fg=fg).pack(side=LEFT)
        entry = ttk.Entry(row, textvariable=self.vars[key], width=18)
        if readonly:
            entry.configure(state="readonly")
        entry.pack(side=LEFT, fill=X, expand=True)
        if memory:
            shown = ttk.Entry(row, textvariable=self.memory_vars[key], width=12, state="readonly")
            shown.pack(side=LEFT, padx=(8, 0))
            self.memory_entries[key] = shown

    def _sync_counts(self, *_args) -> None:
        text, error = counts_text_from_inputs(
            self.vars["pulses_per_rev"].get(),
            self.vars["lead_mm"].get(),
            self.vars["reduction_ratio"].get(),
        )
        self.vars["counts_per_mm"].set(text or "")
        self.ratio_hint.set("" if text else (error or ""))

    def fill_51200(self) -> None:
        self.vars["pulses_per_rev"].set("51200")

    def fill_4096(self) -> None:
        self.vars["counts_per_rev"].set(SM2924_REFERENCE["counts_per_rev"])
        self.vars["servo_station"].set(SERVO_STATIONS[self.card.index])

    def fill_reference(self) -> None:
        self.vars["target_reg"].set(SM2924_REFERENCE["target_reg"])
        self.vars["torque_reg"].set(SM2924_REFERENCE["torque_reg"])
        self.vars["speed_reg"].set(SM2924_REFERENCE["speed_reg"])
        self.vars["position_reg"].set(SM2924_REFERENCE["position_reg"])
        self.vars["lock_reg"].set(SM2924_REFERENCE["lock_reg"])
        self.vars["fault_reset_reg"].set(SM2924_REFERENCE["fault_reset_reg"])
        self.card.cal.reference_filled = True

    def save(self) -> None:
        text, error = counts_text_from_inputs(
            self.vars["pulses_per_rev"].get(),
            self.vars["lead_mm"].get(),
            self.vars["reduction_ratio"].get(),
        )
        if error or text is None:
            self.ratio_hint.set((error or "不能计算 counts/mm") + "。这一笔不保存。")
            return
        self.vars["counts_per_mm"].set(text)
        for key, variable in self.vars.items():
            setattr(self.card.cal, key, variable.get().strip())
        self.card.cal.clockwise_positive = self.direction_var.get().strip() != SERVO_DIRECTION_CCW
        self.card.refresh_rail_label()
        self.card.remember_geometry()
        save_config(self.app.config)
        self.app.send_gimbal_config(self.card.index)
        self.card.status.set("标定已保存。仍然为空的项不会参与下发。")
        self._close()

    def _close(self) -> None:
        self._token += 1
        self._waiting.clear()
        if getattr(self.app, "reg_read_listener", None) is self._on_reg_read:
            self.app.reg_read_listener = None
        if getattr(self.card, "calibration_dialog", None) is self:
            self.card.calibration_dialog = None
        self.destroy()

    def _read_timeout(self, token: int) -> None:
        try:
            alive = self.winfo_exists()
        except tk.TclError:
            return
        if not alive or token != self._token or not self._waiting:
            return
        for kind in list(self._waiting):
            if kind.startswith("mem:"):
                key = kind[4:]
                if key in self.memory_vars:
                    self.memory_vars[key].set("超时")
            else:
                self._read_lines[kind] = "没有等到应答"
        self._waiting.clear()
        self._render_report()

    def read_from_device(self) -> None:
        reason = read_block_reason(
            connected=self.app.link is not None,
            platform_state=self.card.platform_state,
        )
        if reason:
            self.pending_position = None
            self.use_zero_button.configure(state="disabled")
            self.read_report.set(reason + "\n" + notes_text())
            return
        self.pending_position = None
        self.use_zero_button.configure(state="disabled")
        self._servo_probe = servo_position_probe(self.vars["position_reg"].get())
        self._stepper_probe = stepper_position_probe()
        self._read_lines = {}
        self._token += 1
        token = self._token
        reads: list[tuple[str, int]] = []
        for key in SERVO_MEMORY_KEYS:
            self.memory_vars[key].set("—")
            reg = _register_address(self.vars[key].get())
            if reg is not None:
                reads.append((key, reg))
        self._waiting = {"stepper", *(f"mem:{key}" for key, _reg in reads)}
        if any(key == "position_reg" for key, _reg in reads):
            self._waiting.add("servo")
        self.app.reg_read_listener = self._on_reg_read
        self.read_report.set("正在只读这一台，不写寄存器。\n" + notes_text())
        for _key, reg in reads:
            self.app.send(
                {
                    "cmd": "servo",
                    "gimbal": self.card.index + 1,
                    "op": "read",
                    "reg": reg,
                    "count": 1,
                }
            )
        self.app.send({"cmd": "stepper", "gimbal": self.card.index + 1, "op": "read_pos"})
        self.after(3000, lambda mark=token: self._read_timeout(mark))

    def _on_reg_read(self, event: dict) -> None:
        if event.get("evt") == "err":
            code = str(event.get("code") or "")
            if code == "scan_busy":
                self._waiting.clear()
                self.read_report.set("正在扫描总线，这一笔先不发。读取不写寄存器，也不需要解锁。\n" + notes_text())
            return
        if event.get("evt") != "reg_read":
            return
        try:
            reg = int(event.get("reg"))
            function = int(event.get("fc"))
        except (TypeError, ValueError):
            return
        self._fill_memory(event, reg, function)
        if function == self._servo_probe["fc"] and reg == self._servo_probe["reg"]:
            self._note_servo_position(event)
        kind = None
        if function == self._stepper_probe["fc"] and reg == self._stepper_probe["reg"]:
            kind = "stepper"
        if kind is None or kind not in self._waiting:
            return
        self._waiting.discard(kind)
        sim = "模拟。" if event.get("sim") else ""
        if not event.get("ok"):
            self._read_lines[kind] = f"{sim}读不到：{event.get('msg') or event.get('code') or '没有数据'}"
        else:
            values = event.get("values") or []
            combined = None
            if len(values) >= 2:
                combined = (int(values[0]) << 16) | int(values[1])
            shown = "、".join(str(int(item)) for item in values) if values else "无"
            extra = f"，高字在前拼成 {combined}" if combined is not None else ""
            self._read_lines[kind] = f"{sim}步进位置字 {shown}{extra}。{self._stepper_probe['source']}。"
        self._render_report()

    def _note_servo_position(self, event: dict) -> None:
        station = event.get("station")
        expected = self._expected_servo_station()
        if station is not None and expected is not None and int(station) != expected:
            return
        self._waiting.discard("servo")
        sim = "模拟。" if event.get("sim") else ""
        if not event.get("ok"):
            self._read_lines["servo"] = f"{sim}读不到：{event.get('msg') or event.get('code') or '没有数据'}"
        else:
            values = event.get("values") or []
            if not values:
                self._read_lines["servo"] = f"{sim}应答里没有当前位置"
            else:
                self.pending_position = int(values[0])
                self.use_zero_button.configure(state="normal")
                self._read_lines["servo"] = (
                    f"{sim}当前位置 {self.pending_position}。{self._servo_probe['source']}。"
                    "还没有写入 θ0。"
                )
        self._render_report()

    def _expected_servo_station(self) -> int | None:
        parsed = _register_address(self.vars["servo_station"].get())
        if parsed is not None and 1 <= parsed <= 253:
            return parsed
        return 11 + self.card.index

    def _fill_memory(self, event: dict, reg: int, function: int) -> None:
        if function != 3:
            return
        station = event.get("station")
        expected = self._expected_servo_station()
        if station is None or expected is None or int(station) != expected:
            return
        if event.get("ok"):
            values = event.get("values") or []
            try:
                text = str(int(values[0]))
            except (TypeError, ValueError, IndexError):
                text = "失败"
        else:
            text = "失败"
        for key in SERVO_MEMORY_KEYS:
            address = _register_address(self.vars[key].get())
            if address == reg:
                self.memory_vars[key].set(text)
                self._waiting.discard(f"mem:{key}")

    def _render_report(self) -> None:
        lines = []
        if "servo" in self._read_lines:
            lines.append(self._read_lines["servo"])
        elif "servo" in self._waiting:
            lines.append("当前位置还在等应答。")
        if "stepper" in self._read_lines:
            lines.append(self._read_lines["stepper"])
        elif "stepper" in self._waiting:
            lines.append("步进位置还在等应答。")
        lines.append(notes_text())
        self.read_report.set("\n".join(lines))

    def use_as_zero(self) -> None:
        if self.app.link is None or not self.app.armed.get():
            self.read_report.set("请先连接并解锁，再把当前位置写成舵机中位。\n" + notes_text())
            return
        agreed = ConfirmDialog.ask(
            self,
            "用作零位",
            "将把这一台舵机的当前位置写成中位：锁标志写 0，故障复位写 4，再把锁标志写回 1，并读回当前位置。"
            "读回的计数会写入 θ0 并保存。",
        )
        if not agreed:
            return
        for key in (
            "servo_station",
            "counts_per_rev",
            "position_reg",
            "lock_reg",
            "fault_reset_reg",
            "speed_reg",
            "target_reg",
            "torque_reg",
        ):
            setattr(self.card.cal, key, self.vars[key].get())
        self.card.issue_set_center()

    def apply_position_as_zero(self) -> None:
        """测试用：确认之后才会走的那一步。"""
        if self.pending_position is None:
            return
        self.vars["zero_counts"].set(str(self.pending_position))


class GimbalApp(ttk.Window):
    def __init__(self) -> None:
        ensure_tcl_msgcat()
        drop_tk_roots()
        try:
            super().__init__(title="四台双轴云台", themename="darkly")
        except tk.TclError as exc:
            if "init.tcl" not in str(exc) and "tk.tcl" not in str(exc):
                raise
            drop_tk_roots()
            super().__init__(title="四台双轴云台", themename="darkly")
        self.geometry("1680x1760")
        self.minsize(1280, 1100)
        ui_family, mono_family = apply_ui_fonts(self)
        self.font = (ui_family, 10)
        self.mono_font = (mono_family, 10)
        self.bus_quality = BusQuality()
        self.config_data = load_config()
        self.config = self.config_data
        self.link = None
        self.sim = False
        self.armed = tk.BooleanVar(value=False)
        self.port_var = tk.StringVar()
        self.conn_var = tk.StringVar(value="未连接。没有硬件也可以计算摇臂角度。")
        self.recorder = Recorder()
        self.player = Player()
        self.script_status = tk.StringVar(value="脚本未运行。文件里的 mm/s 不会换算成 RPM。")
        self.mode_var = tk.StringVar(value="到位")
        self.loop_var = tk.StringVar(value="1")
        self.until_var = tk.BooleanVar(value=False)
        self.capture_var = tk.StringVar(value="G1")
        self.scan_reply_ms = 5000
        self._scan_token = 0
        self._scan_after_id: str | None = None
        self._connect_token = 0
        self._flashing = False
        self._fw_seen = False
        self._fw_reported = False
        self.device_fw_version = ""
        self.device_fw_commit = ""
        self._ui_queue: queue.Queue = queue.Queue()
        self._ui_closed = False
        self._build()
        self.after(80, self._script_tick)
        self.after(UI_QUEUE_MS, self._poll_ui_queue)

    def _build(self) -> None:
        banner = ttk.Frame(self, padding=(12, 8))
        banner.pack(fill=X)
        ttk.Label(banner, text="四台双轴云台", font=(self.font[0], 18, "bold")).pack(anchor="w")
        ttk.Label(
            banner,
            text="PD57S1 为 RS485-PLC 零售版。左限位 0 mm 接 DIR，右限位 2000 mm 接 EN，低电平触发。COM 接 3.3–24 V 高电平，与开关高电平一致，不接 GND，电压未确认所以不写死 5 V。EN 不当到位输出。",
            wraplength=1500,
        ).pack(anchor="w")

        bar = ttk.Frame(self, padding=(12, 0, 12, 8))
        bar.pack(fill=X)
        ttk.Label(bar, text="CDC").pack(side=LEFT)
        self.ports = ttk.Combobox(bar, textvariable=self.port_var, width=22)
        self.ports.pack(side=LEFT, padx=6)
        ttk.Button(bar, text="刷新", command=self.refresh_ports, bootstyle="secondary").pack(side=LEFT)
        ttk.Button(bar, text="连接", command=self.connect_serial, bootstyle="success").pack(side=LEFT, padx=6)
        ttk.Button(bar, text="仿真", command=self.connect_sim, bootstyle="info").pack(side=LEFT)
        disconnect = tk.Button(
            bar,
            text="断开",
            command=self.disconnect,
            font=(self.font[0], 11, "bold"),
            bg="#1d4e89",
            fg="#f4f7fb",
            activebackground="#163e70",
            activeforeground="#f4f7fb",
            relief="raised",
            bd=2,
            padx=8,
            pady=2,
        )
        disconnect.pack(side=LEFT, padx=6)
        self.firmware_button = ttk.Button(bar, text="在线升级固件", command=self.open_firmware_update)
        self.firmware_button.pack(side=LEFT, padx=6)
        ttk.Button(bar, text="软件更新", command=self.open_software_update).pack(side=LEFT)
        ttk.Button(bar, text="解锁", command=self.arm, bootstyle="warning").pack(side=LEFT, padx=(16, 6))
        ttk.Button(bar, text="急停", command=self.estop, bootstyle="danger").pack(side=LEFT)
        ttk.Label(bar, textvariable=self.conn_var).pack(side=RIGHT)
        self.refresh_ports()
        self._build_devices()

        self.log_frame = ttk.Labelframe(self, text=" JSON Lines ", padding=8)
        self.log_frame.pack(side="bottom", fill=X, padx=12, pady=(0, 10))
        log_frame = self.log_frame
        self.log = ScrolledText(log_frame, height=6, autohide=True)
        self.log.pack(fill=X)
        getattr(self.log, "text", self.log).configure(font=self.mono_font)
        self._write_log(
            "界面已启动。步进 G1–G4 站号 1–4，舵机站号 11–14，共用 115200 8N1。"
            "新的 PD57S1 出厂是私有协议、地址 01H，要单机先切到 Modbus 再改址，然后才能并网。"
        )

        self.pages = ttk.Notebook(self)
        self.pages.pack(fill=BOTH, expand=True, padx=12, pady=(0, 4))
        host = ttk.Frame(self.pages)
        script_page = ttk.Frame(self.pages, padding=8)
        self.pages.add(host, text="平台")
        self.pages.add(script_page, text="脚本")
        self._build_script(script_page)
        style_bg = ttk.Style().lookup("TFrame", "background") or "#222222"
        self.card_canvas = tk.Canvas(host, highlightthickness=0, bd=0, bg=style_bg)
        scroll = ttk.Scrollbar(host, orient="vertical", command=self.card_canvas.yview)
        self.card_canvas.configure(yscrollcommand=scroll.set)
        scroll.pack(side=RIGHT, fill="y")
        self.card_canvas.pack(side=LEFT, fill=BOTH, expand=True)
        grid = ttk.Frame(self.card_canvas)
        self._card_window = self.card_canvas.create_window((0, 0), window=grid, anchor="nw")
        grid.bind("<Configure>", self._sync_cards)
        self.card_canvas.bind("<Configure>", self._sync_cards)
        self.bind_all("<Button-4>", self._wheel_cards)
        self.bind_all("<Button-5>", self._wheel_cards)
        self.bind_all("<MouseWheel>", self._wheel_cards)
        self.cards: list[GimbalCard] = []
        for index in range(4):
            card = GimbalCard(grid, index, self.config.gimbals[index], self)
            card.grid(row=index // 2, column=index % 2, sticky="nsew", padx=6, pady=6)
            self.cards.append(card)
        grid.columnconfigure(0, weight=1, uniform="gimbal")
        grid.columnconfigure(1, weight=1, uniform="gimbal")
        polish_buttons(self)

    def _build_devices(self) -> None:
        box = ttk.Labelframe(self, text=" 已连接设备 ", padding=(12, 8))
        box.pack(fill=X, padx=12, pady=(0, 8))
        row = ttk.Frame(box)
        row.pack(fill=X)
        self.station_labels: dict[int, tk.Label] = {}
        for station in STEPPER_STATIONS:
            self.station_labels[station] = self._station_chip(row, station, STEPPER_BG, STEPPER_FG)
        ttk.Separator(row, orient="vertical").pack(side=LEFT, fill="y", padx=8)
        for station in SERVO_STATIONS:
            self.station_labels[station] = self._station_chip(row, station, SERVO_BG, SERVO_FG)
        ttk.Button(row, text="刷新设备", command=self.refresh_devices, bootstyle="secondary").pack(side=LEFT, padx=(12, 0))
        badge = tk.Frame(row, bg="#1b2430", padx=8, pady=2)
        badge.pack(side=LEFT, padx=(12, 0))
        self.bus_lamp = tk.Canvas(badge, width=18, height=18, highlightthickness=0, bg="#1b2430")
        self.bus_lamp.pack(side=LEFT)
        self.bus_lamp_id = self.bus_lamp.create_oval(2, 2, 16, 16, fill=LEVEL_COLORS["gray"], outline="")
        self.bus_quality_var = tk.StringVar(value=self.bus_quality.text())
        tk.Label(
            badge,
            textvariable=self.bus_quality_var,
            bg="#1b2430",
            fg="#e7eef8",
            font=(self.font[0], 11),
        ).pack(side=LEFT, padx=(6, 0))
        self.device_hint = tk.StringVar(value="未扫描。连接后会列出站号；同一台的步进和舵机要一起接入。")
        ttk.Label(box, textvariable=self.device_hint, wraplength=1500).pack(anchor="w", pady=(6, 0))
        self.sim_row = ttk.Frame(box)
        ttk.Label(self.sim_row, text="仿真在线").pack(side=LEFT)
        self.sim_online = []
        for index, name in enumerate(NAMES):
            variable = tk.BooleanVar(value=True)
            self.sim_online.append(variable)
            ttk.Checkbutton(self.sim_row, text=name, variable=variable).pack(side=LEFT, padx=(8, 0))
        ttk.Label(self.sim_row, text="勾选后点刷新设备。仿真按整台平台切换，两台设备同时在线或同时未接入。").pack(
            side=LEFT, padx=12
        )

    def _station_chip(self, parent: ttk.Frame, station: int, bg: str, fg: str) -> tk.Label:
        label = tk.Label(parent, text=f"{station} 未扫描", bg=bg, fg=fg, padx=8, pady=3)
        label.pack(side=LEFT, padx=(0, 6))
        label._online_bg = bg  # noqa: SLF001 - 记住这颗色块原来的蓝或橙
        label._online_fg = fg
        return label

    def _build_script(self, page: ttk.Frame) -> None:
        self.script_frame = page
        tools = ttk.Frame(page)
        tools.pack(fill=X)
        ttk.Button(tools, text="打开", command=self.open_script).pack(side=LEFT)
        ttk.Button(tools, text="导入", command=self.import_script).pack(side=LEFT, padx=6)
        ttk.Button(tools, text="保存", command=self.save_script).pack(side=LEFT)
        ttk.Button(tools, text="开始录制", command=self.toggle_record).pack(side=LEFT, padx=(16, 6))
        self.record_button = tools.winfo_children()[-1]
        ttk.Button(tools, text="记录当前位置", command=self.capture_position).pack(side=LEFT)
        ttk.Combobox(tools, textvariable=self.capture_var, values=("G1", "G2", "G3", "G4"), width=4, state="readonly").pack(side=LEFT, padx=6)
        mode = ttk.Frame(page)
        mode.pack(fill=X, pady=6)
        ttk.Radiobutton(mode, text="到位模式", variable=self.mode_var, value="到位").pack(side=LEFT)
        ttk.Radiobutton(mode, text="间隔模式", variable=self.mode_var, value="间隔").pack(side=LEFT, padx=8)
        ttk.Label(mode, text="默认到位：记录 MOVE 后写 WAIT_IDLE，不写墙钟等待。").pack(side=LEFT)
        run = ttk.Frame(page)
        run.pack(fill=X, pady=(0, 6))
        ttk.Button(run, text="运行", command=self.run_script, bootstyle="success").pack(side=LEFT)
        ttk.Button(run, text="暂停", command=self.pause_script).pack(side=LEFT, padx=6)
        ttk.Button(run, text="继续", command=self.resume_script).pack(side=LEFT)
        ttk.Button(run, text="中止", command=self.abort_script, bootstyle="danger").pack(side=LEFT, padx=6)
        ttk.Label(run, text="循环次数").pack(side=LEFT, padx=(12, 4))
        ttk.Spinbox(run, from_=1, to=99, textvariable=self.loop_var, width=4).pack(side=LEFT)
        ttk.Checkbutton(run, text="直到中止", variable=self.until_var).pack(side=LEFT, padx=8)
        self.script_editor = tk.Text(
            page,
            height=16,
            wrap="none",
            undo=True,
            bg="#1b1f24",
            fg="#e7eef8",
            insertbackground="#e7eef8",
            selectbackground="#3d6fbf",
            relief="flat",
            font=self.mono_font,
        )
        self.script_editor.pack(fill=BOTH, expand=True, pady=4)
        self.script_editor.tag_configure("current", background="#6b5420", foreground="#fff8e8")
        ttk.Label(page, textvariable=self.script_status, wraplength=1400, justify="left").pack(anchor="w")

    def _editor_text(self) -> str:
        return self.script_editor.get("1.0", "end-1c")

    def _set_editor(self, text: str) -> None:
        state = str(self.script_editor.cget("state"))
        self.script_editor.configure(state="normal")
        self.script_editor.delete("1.0", "end")
        self.script_editor.insert("1.0", text)
        if state == "disabled":
            self.script_editor.configure(state="disabled")

    def _mark_script_line(self, line: int | None) -> None:
        self.script_editor.tag_remove("current", "1.0", "end")
        if line:
            self.script_editor.tag_add("current", f"{line}.0", f"{line}.end")
            self.script_editor.see(f"{line}.0")

    def _now_ms(self) -> int:
        return int(time.monotonic() * 1000)

    def toggle_record(self) -> None:
        if self.player.state in {"running", "paused"}:
            self.script_status.set("回放时不能录制。")
            return
        if self.recorder.recording:
            self._set_editor(self.recorder.stop())
            self.record_button.configure(text="开始录制")
            self.script_status.set("录制已停止。")
            return
        self.recorder.start(self._editor_text(), self.mode_var.get(), self._now_ms())
        self._set_editor(self.recorder.text)
        self.record_button.configure(text="停止录制")
        if self.mode_var.get() == "到位":
            self.script_status.set("正在录制。到位模式会在运动后写 WAIT_IDLE。")
        else:
            self.script_status.set("正在录制。间隔模式按两次动作的间隔写 WAIT。")

    def record_home(self, index: int) -> None:
        if not self.recorder.recording or self.player.state in {"running", "paused"}:
            return
        self.recorder.add_home([index], self._now_ms())
        self._set_editor(self.recorder.text)
        self.script_status.set(f"已记录 {NAMES[index]} 的左有限位回零。")

    def record_stop(self, index: int) -> None:
        if not self.recorder.recording or self.player.state in {"running", "paused"}:
            return
        self.recorder.add_stop([index], self._now_ms())
        self._set_editor(self.recorder.text)

    def record_mm(self, index: int, mm: float) -> None:
        if not self.recorder.recording or self.player.state in {"running", "paused"}:
            return
        reason = self.recorder.add_move([index], rail=mm, servo=None, now_ms=self._now_ms())
        if reason:
            self.script_status.set(reason)
            return
        self.cards[index].last_rail_mm = mm
        self._set_editor(self.recorder.text)
        self.script_status.set(f"已记录导轨 {format_number(mm)} mm。")

    def record_pulses(self, index: int, pulses: int) -> None:
        if not self.recorder.recording or self.player.state in {"running", "paused"}:
            return
        per_mm = _blank_number(self.cards[index].cal.counts_per_mm)
        if per_mm is None or float(per_mm) <= 0:
            self.script_status.set("导程/counts_per_mm 未标定，这一笔不写入脚本。")
            return
        mm = pulses / float(per_mm)
        reason = self.recorder.add_move([index], rail=mm, servo=None, now_ms=self._now_ms())
        if reason:
            self.script_status.set(reason)
            return
        self.cards[index].last_rail_mm = mm
        self._set_editor(self.recorder.text)
        self.script_status.set(f"已记录导轨 {format_number(mm)} mm，由脉冲和已填写的 counts_per_mm 换算。")

    def record_servo(self, index: int, theta: float) -> None:
        if not self.recorder.recording or self.player.state in {"running", "paused"}:
            return
        card = self.cards[index]
        if not card.cal.zero_set:
            self.script_status.set("请先设置零位，舵机角度不写入脚本。")
            return
        if not all(_blank_number(getattr(card.cal, key)) is not None for key in ("target_reg", "position_reg", "zero_counts", "counts_per_rev")):
            self.script_status.set("舵机寄存器或 θ0、每圈计数未填写，角度不写入脚本。")
            return
        reason = self.recorder.add_move([index], rail=None, servo=theta, now_ms=self._now_ms())
        if reason:
            self.script_status.set(reason)
            return
        card.last_servo_deg = theta
        self._set_editor(self.recorder.text)
        self.script_status.set(f"已记录舵机 {format_number(theta)}°。")

    def capture_position(self) -> None:
        index = NAMES.index(self.capture_var.get())
        card = self.cards[index]
        rail = card.last_rail_mm
        servo = card.last_servo_deg
        source = []
        if rail is not None:
            source.append("上一次已校验的导轨目标")
        if servo is not None:
            source.append("上一次已校验的舵机角度")
        if rail is None and servo is None:
            self.script_status.set("没有控制器读数，也没有已标定的上一次目标。原始脉冲不会当成毫米或角度。")
            return
        if card.cal.counts_per_mm.strip() == "" and rail is not None:
            self.script_status.set("导程/counts_per_mm 未标定。")
            return
        was = self.recorder.recording
        if not was:
            self.recorder.start(self._editor_text(), self.mode_var.get(), self._now_ms())
        reason = self.recorder.add_move([index], rail=rail, servo=servo, now_ms=self._now_ms())
        if not was:
            self.recorder.recording = False
        if reason:
            self.script_status.set(reason)
            return
        self._set_editor(self.recorder.text)
        self.script_status.set("记录当前位置，来源：" + "、".join(source) + "。不是未标定的原始脉冲。")

    def open_script(self) -> None:
        path = filedialog.askopenfilename(parent=self, filetypes=[("云台脚本", "*.gscr"), ("文本", "*.txt")])
        if not path:
            return
        text = Path(path).read_text(encoding="utf-8")
        try:
            parse_script(text)
        except ScriptError as exc:
            self.script_status.set(str(exc))
            return
        self._set_editor(text)
        self.script_status.set(f"已打开 {Path(path).name}")

    def import_script(self) -> None:
        path = filedialog.askopenfilename(parent=self, filetypes=[("云台脚本", "*.gscr"), ("文本", "*.txt")])
        if not path:
            return
        incoming = Path(path).read_text(encoding="utf-8")
        try:
            parse_script(incoming)
        except ScriptError as exc:
            self.script_status.set(str(exc))
            return
        current = self._editor_text().strip()
        if current.startswith("gscr 1") or "\ngscr 1" in current:
            body = "\n".join(line for line in incoming.splitlines() if not line.strip().startswith("gscr "))
            combined = current.rstrip() + "\n" + body.strip() + "\n"
        else:
            combined = incoming
        try:
            parse_script(combined)
        except ScriptError as exc:
            self.script_status.set(str(exc))
            return
        self._set_editor(combined)
        self.script_status.set("已导入，没有写第二条 gscr。")

    def save_script(self) -> None:
        path = filedialog.asksaveasfilename(parent=self, defaultextension=".gscr", filetypes=[("云台脚本", "*.gscr")])
        if not path:
            return
        Path(path).write_text(self._editor_text().replace("\r\n", "\n"), encoding="utf-8", newline="\n")
        self.script_status.set(f"已保存 {Path(path).name}")

    def _loops(self) -> int | None:
        if self.until_var.get():
            return None
        try:
            value = int(float(self.loop_var.get()))
        except ValueError:
            return 1
        return max(1, min(99, value))

    def _card_facts(self, card: GimbalCard) -> GimbalFacts:
        def number(text: str) -> float | None:
            parsed = _blank_number(text)
            return None if parsed is None else float(parsed)

        def whole(text: str) -> int | None:
            parsed = _blank_number(text)
            return None if parsed is None else int(parsed)

        counts_per_mm, pulses_per_rev, _error = rail_counts_for(card.cal)
        return GimbalFacts(
            counts_per_mm=counts_per_mm,
            pulses_per_rev=pulses_per_rev,
            zero_set=bool(card.cal.zero_set),
            zero_counts=number(card.cal.zero_counts),
            counts_per_rev=number(card.cal.counts_per_rev),
            target_reg=whole(card.cal.target_reg),
            position_reg=whole(card.cal.position_reg),
            torque_reg=whole(card.cal.torque_reg),
            servo_speed=parse_servo_speed(card.servo_speed_var.get())[0],
            speed_reg=whole(card.cal.speed_reg),
            rail_homed=card.rail_homed,
            mm_per_s=number(card.mm_s_var.get()),
            accel=number(card.acc_var.get()),
            direction=int(card.dir_var.get().split()[0]),
            clockwise_positive=bool(card.cal.clockwise_positive),
            last_rail_mm=card.last_rail_mm,
            last_servo_deg=card.last_servo_deg,
        )

    def run_script(self) -> None:
        if self.recorder.recording:
            self.script_status.set("请先停止录制。")
            return
        try:
            script = parse_script(self._editor_text())
        except ScriptError as exc:
            self.script_status.set(str(exc))
            return
        for card in self.cards:
            _speed, speed_error = parse_servo_speed(card.servo_speed_var.get())
            if speed_error:
                self.script_status.set(f"{NAMES[card.index]} {speed_error}")
                return
        facts = [self._card_facts(card) for card in self.cards]
        platforms = {index + 1: card.platform_state for index, card in enumerate(self.cards)}
        if not self.player.begin(
            script,
            facts,
            connected=self.link is not None,
            armed=self.armed.get(),
            loops=self._loops(),
            platforms=platforms,
        ):
            self.script_status.set(self.player.message)
            return
        for card in self.cards:
            card.set_locked(True)
        self.script_editor.configure(state="disabled")
        self.script_status.set(self.player.message)

    def pause_script(self) -> None:
        self.player.pause()
        self.script_status.set(self.player.message)

    def resume_script(self) -> None:
        self.player.resume()
        self.script_status.set(self.player.message)

    def abort_script(self) -> None:
        for payload in self.player.abort():
            self._send_script(payload)
        self._finish_playback()
        self.script_status.set(self.player.message)

    def stop_for_flash(self) -> None:
        if self.recorder.recording:
            self._set_editor(self.recorder.stop())
            if hasattr(self, "record_button"):
                self.record_button.configure(text="开始录制")
            self.script_status.set("录制已停止。")
        if self.player.state in {"running", "paused"}:
            for payload in self.player.abort():
                self._send_script(payload)
            self._finish_playback()
            self.script_status.set("升级固件，脚本已停止。")
        self.disconnect()

    def open_firmware_update(self) -> None:
        port = self.port_var.get().strip()
        if not port:
            messagebox.showinfo("在线升级固件", "请先在上方选择 ESP32-S3 的 COM 口，再升级固件。", parent=self)
            return
        self.firmware_button.configure(state="disabled")
        FirmwareUpdateDialog(self, port)

    def open_software_update(self) -> None:
        SoftwareUpdateDialog(self)

    def _finish_playback(self) -> None:
        for card in self.cards:
            card.set_locked(False)
        if hasattr(self, "script_editor"):
            self.script_editor.configure(state="normal")

    def _send_script(self, payload: dict) -> None:
        gimbal = payload.get("gimbal")
        if isinstance(gimbal, int) and payload.get("op") in {"abs_mm", "angle", "home_limit"}:
            self.send_gimbal_config(gimbal - 1)
        self.send(payload)

    def _script_tick(self) -> None:
        if self.player.state == "running":
            for payload in self.player.pump(self._now_ms()):
                self._send_script(payload)
            self._mark_script_line(self.player.line_no)
            loop = "直到中止" if self.player.loop_total is None else f"{self.player.loop_index}/{self.player.loop_total}"
            self.script_status.set(f"{self.player.message}  ·  循环 {loop}")
            if self.player.state in {"done", "aborted"}:
                self._finish_playback()
        self.after(40, self._script_tick)

    def _sync_cards(self, _event=None) -> None:
        self.card_canvas.configure(scrollregion=self.card_canvas.bbox("all"))
        width = self.card_canvas.winfo_width()
        if width > 1:
            self.card_canvas.itemconfigure(self._card_window, width=width)

    def _wheel_cards(self, event) -> None:
        widget = event.widget
        if widget is None or widget.winfo_toplevel() is not self:
            return
        current = widget
        while current is not None:
            if current == self.log_frame or current == getattr(self, "script_frame", None):
                return
            current = getattr(current, "master", None)
        delta = getattr(event, "delta", 0) or 0
        number = getattr(event, "num", None)
        if number == 4 or delta > 0:
            self.card_canvas.yview_scroll(-3, "units")
        elif number == 5 or delta < 0:
            self.card_canvas.yview_scroll(3, "units")

    def refresh_ports(self) -> None:
        ports = list_serial_ports()
        self.ports.configure(values=ports)
        if ports and not self.port_var.get():
            self.port_var.set(ports[0])

    def _post_ui(self, fn) -> None:
        if not self._ui_closed:
            self._ui_queue.put(fn)

    def _poll_ui_queue(self) -> None:
        if self._ui_closed:
            return
        try:
            while True:
                fn = self._ui_queue.get_nowait()
                try:
                    fn()
                except tk.TclError:
                    return
        except queue.Empty:
            pass
        if self._ui_closed:
            return
        try:
            self.after(UI_QUEUE_MS, self._poll_ui_queue)
        except tk.TclError:
            self._ui_closed = True

    def _write_log(self, text: str) -> None:
        widget = getattr(self.log, "text", self.log)
        widget.insert(END, text + "\n")
        try:
            last_line = int(float(widget.index("end-1c").split(".")[0]))
            if last_line > LOG_LINE_MAX:
                widget.delete("1.0", f"{last_line - LOG_LINE_KEEP}.0")
        except (tk.TclError, ValueError):
            pass
        widget.see(END)
        self._observe_bus(text)
        self._observe_devices(text)
        self._observe_reg_read(text)
        self._observe_motion(text)
        self._observe_center(text)
        self._observe_firmware(text)
        self._feed_player(text)
        if "请先设置零位" in text or "只校准这一台" in text:
            for index, name in enumerate(NAMES):
                if f'"gimbal": {index + 1}' in text or f'"gimbal":{index + 1}' in text:
                    if "请先设置零位" in text:
                        self.cards[index].status.set(f"{name} 正在校准步进。舵机尚未设置零位，不回零。")
                    else:
                        self.cards[index].status.set(f"{name} 正在校准。其它台不动。")

    def _feed_player(self, text: str) -> None:
        raw = text[3:].strip() if text.startswith(">> ") else text.strip()
        if not raw.startswith("{") or self.player.state not in {"running", "paused"}:
            return
        try:
            event = json.loads(raw)
        except json.JSONDecodeError:
            return
        before = self.player.state
        self.player.feed(event)
        if before != "aborted" and self.player.state == "aborted":
            self._finish_playback()
            self.script_status.set(self.player.message)
            self._mark_script_line(self.player.line_no)

    def on_line(self, text: str) -> None:
        if threading.current_thread() is threading.main_thread():
            self._write_log(text)
        else:
            self._post_ui(lambda value=text: self._write_log(value))

    def _observe_bus(self, text: str) -> None:
        raw = text.strip()
        if raw.startswith(">> ") or not raw.startswith("{"):
            return
        try:
            event = json.loads(raw)
        except json.JSONDecodeError:
            return
        if not isinstance(event, dict):
            return
        self.bus_quality.observe(event, now_ms=self._now_ms())
        self._refresh_bus_quality()

    def _refresh_bus_quality(self) -> None:
        if not hasattr(self, "bus_quality_var"):
            return
        self.bus_quality_var.set(self.bus_quality.text())
        if hasattr(self, "bus_lamp"):
            self.bus_lamp.itemconfigure(self.bus_lamp_id, fill=LEVEL_COLORS[self.bus_quality.level])

    def _observe_motion(self, text: str) -> None:
        raw = text.strip()
        if raw.startswith(">> ") or not raw.startswith("{"):
            return
        try:
            event = json.loads(raw)
        except json.JSONDecodeError:
            return
        if not isinstance(event, dict):
            return
        gimbal = event.get("gimbal")
        if not isinstance(gimbal, int) or not 1 <= gimbal <= 4:
            return
        card = self.cards[gimbal - 1]
        if event.get("evt") == "err":
            card.abandon_homing()
            return
        if event.get("evt") == "homed":
            card.apply_homed(event)
        elif event.get("evt") == "rail_move":
            card.apply_rail_move(event)

    def _observe_center(self, text: str) -> None:
        raw = text.strip()
        if raw.startswith(">> ") or not raw.startswith("{"):
            return
        try:
            event = json.loads(raw)
        except json.JSONDecodeError:
            return
        if not isinstance(event, dict) or event.get("evt") != "reg_read":
            return
        for card in getattr(self, "cards", []):
            card.note_center_read(event)

    def _observe_firmware(self, text: str) -> None:
        raw = text.strip()
        if raw.startswith(">> ") or not raw.startswith("{"):
            return
        try:
            event = json.loads(raw)
        except json.JSONDecodeError:
            return
        if not isinstance(event, dict):
            return
        hello = event.get("evt") == "hello"
        ping = event.get("evt") == "ack" and event.get("cmd") == "ping" and event.get("ok") is True
        if not hello and not ping:
            return
        self._fw_seen = True
        version = event.get("fw_version")
        commit = event.get("fw_commit")
        has_version = isinstance(version, str) and version.strip()
        has_commit = isinstance(commit, str) and commit.strip()
        if has_version or has_commit:
            self._fw_reported = True
            self.device_fw_version = version.strip() if has_version else ""
            self.device_fw_commit = commit.strip() if has_commit else ""
        else:
            self._fw_reported = False
            self.device_fw_version = ""
            self.device_fw_commit = ""

    def firmware_link_state(self) -> dict:
        if self.link is None:
            return {"connected": False, "reported": False, "pending": False, "version": "", "commit": ""}
        if not self._fw_seen:
            return {"connected": True, "reported": False, "pending": True, "version": "", "commit": ""}
        return {
            "connected": True,
            "reported": bool(self._fw_reported),
            "pending": False,
            "version": self.device_fw_version,
            "commit": self.device_fw_commit,
        }

    def _observe_reg_read(self, text: str) -> None:
        raw = text.strip()
        if raw.startswith(">> ") or not raw.startswith("{"):
            return
        try:
            event = json.loads(raw)
        except json.JSONDecodeError:
            return
        if not isinstance(event, dict) or event.get("evt") not in {"reg_read", "err", "ack"}:
            return
        if event.get("evt") == "reg_read" or event.get("arrived") is not None:
            for card in getattr(self, "cards", []):
                if event.get("evt") == "reg_read":
                    card.note_stepper_reg_read(event)
                card.note_rail_arrived(event)
        listener = getattr(self, "reg_read_listener", None)
        if listener is not None:
            listener(event)

    def _observe_devices(self, text: str) -> None:
        raw = text.strip()
        if raw.startswith(">> ") or not raw.startswith("{"):
            return
        try:
            event = json.loads(raw)
        except json.JSONDecodeError:
            return
        if isinstance(event, dict) and event.get("evt") == "devices":
            self._cancel_scan_watch()
            self.apply_devices(event)
        elif isinstance(event, dict) and event.get("evt") == "ack" and event.get("cmd") == "scan":
            self._cancel_scan_watch()
        elif isinstance(event, dict) and event.get("evt") == "err" and event.get("code") in {
            "write_timeout",
            "serial_lost",
        }:
            self.device_hint.set(str(event.get("msg") or "串口通信失败"))

    def apply_devices(self, event: dict) -> None:
        self._cancel_scan_watch()
        stations = {int(item["id"]): item for item in event.get("stations", []) if "id" in item}
        platforms = {int(item["gimbal"]): str(item.get("state", "unknown")) for item in event.get("platforms", [])}
        for station, label in self.station_labels.items():
            item = stations.get(station)
            state = str(item.get("state", "unknown")) if item else "unknown"
            gimbal = int(item["gimbal"]) if item and "gimbal" in item else (station if station <= 4 else station - 10)
            platform = platforms.get(gimbal, "unknown")
            if state == "online":
                text = f"{station} 在线"
                bg, fg = label._online_bg, label._online_fg
            elif state == "offline" and platform == "fault":
                text = f"{station} 异常"
                bg, fg = label._online_bg, "#ffd0c8"
            elif state == "offline":
                text = f"{station} 未接入"
                bg, fg = _dim(label._online_bg), "#d5dbe3"
            elif state == "unconfigured":
                text = f"{station} 未配置"
                bg, fg = label._online_bg, label._online_fg
            else:
                text = f"{station} 未扫描"
                bg, fg = label._online_bg, label._online_fg
            label.configure(text=text, bg=bg, fg=fg)
        for index, card in enumerate(self.cards):
            previous = card.platform_state
            state = platforms.get(index + 1, "unknown")
            card.show_platform(state)
            if self.link is not None:
                card.refresh_limit_lamps()
                if state == "online" and previous != "online" and card.rail_homed:
                    card.request_position_sample()
        online = event.get("online", [])
        if isinstance(online, list):
            shown = "、".join(str(item) for item in online) if online else "无"
            self.device_hint.set(f"在线站号：{shown}。未接入不报错；只有一台应答的平台按异常锁住。")

    def refresh_devices(self) -> None:
        self._cancel_scan_watch()
        if self.link is None:
            self.device_hint.set("未连接，不能扫描。")
            return
        if self.sim and isinstance(self.link, SimLink):
            selected = {index + 1 for index, variable in enumerate(self.sim_online) if variable.get()}
            self.link.set_online_gimbals(selected)
        else:
            self.device_hint.set("正在刷新设备，等待控制器应答…")
            for index in range(4):
                self.send_gimbal_config(index)
        self.send({"cmd": "scan"})
        if not self.sim and not isinstance(self.link, SimLink):
            self._arm_scan_watch()

    def _arm_scan_watch(self) -> None:
        self._scan_token += 1
        token = self._scan_token
        self._scan_after_id = self.after(self.scan_reply_ms, lambda mark=token: self._scan_timed_out(mark))

    def _cancel_scan_watch(self) -> None:
        self._scan_token += 1
        after_id = self._scan_after_id
        self._scan_after_id = None
        if after_id is not None:
            try:
                self.after_cancel(after_id)
            except tk.TclError:
                pass

    def _scan_timed_out(self, token: int) -> None:
        if token != self._scan_token:
            return
        self._scan_after_id = None
        message = (
            "刷新设备没有收到控制器应答。请检查 COM 口是否选对，"
            "先给控制器上电再连接，并确认控制器固件正在运行。"
        )
        self.device_hint.set(message)
        self._write_log(message)
        self.bus_quality.record_failure("timeout", now_ms=self._now_ms())
        self._refresh_bus_quality()

    def send(self, payload: dict) -> None:
        gimbal = payload.get("gimbal")
        urgent = payload.get("cmd") == "estop" or (
            payload.get("cmd") == "stepper" and payload.get("op") == "stop"
        )
        if (
            not urgent
            and payload.get("cmd") in {"stepper", "servo"}
            and isinstance(gimbal, int)
            and 1 <= gimbal <= 4
        ):
            reason = command_block_reason(gimbal, self.cards[gimbal - 1].platform_state)
            if reason:
                self._write_log(reason)
                self.cards[gimbal - 1].status.set(reason)
                return
        if self.link is None:
            self._write_log("未连接，这条指令只留在界面：" + json.dumps(payload, ensure_ascii=False))
            if isinstance(gimbal, int) and 1 <= gimbal <= 4:
                self.cards[gimbal - 1].status.set("未连接，角度或脉冲没有发到控制器。")
            return
        if expects_bus_reply(payload):
            self.bus_quality.note_outbound(self._now_ms())
        self._prepare_motion(payload)
        try:
            self.link.send(payload)
        except Exception as exc:  # noqa: BLE001 - show the port error on the console
            self._write_log(f"发送失败：{exc}")
            if hasattr(self, "device_hint"):
                self.device_hint.set(f"发送失败：{exc}")
            return
        self._follow_motion(payload)

    def _motion_card(self, payload: dict):
        gimbal = payload.get("gimbal")
        if not isinstance(gimbal, int) or not 1 <= gimbal <= 4 or not hasattr(self, "cards"):
            return None
        return self.cards[gimbal - 1]

    def _prepare_motion(self, payload: dict) -> None:
        if payload.get("cmd") == "estop":
            for card in getattr(self, "cards", []):
                card.stop_motion_watch(read_back=False)
            return
        if payload.get("cmd") != "stepper":
            return
        card = self._motion_card(payload)
        if card is None:
            return
        if payload.get("op") == "home_limit" and payload.get("kind") == 2:
            card.begin_homing()
        elif payload.get("op") == "stop":
            card.stop_motion_watch(read_back=False)

    def _follow_motion(self, payload: dict) -> None:
        if payload.get("cmd") == "estop":
            for card in getattr(self, "cards", []):
                # 急停帧还在总线上时立刻读位置，在线轴也会被算成无应答。
                if card.platform_state == "online" and card.rail_homed:
                    card.request_position_sample(400)
            return
        if payload.get("cmd") == "stepper" and payload.get("op") == "stop":
            card = self._motion_card(payload)
            if card is not None:
                card.request_position_sample()

    def send_gimbal_config(self, index: int) -> None:
        cal = self.config.gimbals[index]
        payload = {
            "cmd": "config",
            "target": "gimbal",
            "gimbal": index + 1,
            "crc_high_first": self.config.crc_high_first,
            "servo_station": _blank_number(cal.servo_station),
            "target_reg": _blank_number(cal.target_reg),
            "torque_reg": _blank_number(cal.torque_reg),
            "zero_counts": _blank_number(cal.zero_counts),
            "counts_per_rev": _blank_number(cal.counts_per_rev),
            "counts_per_mm": _blank_number(cal.counts_per_mm),
            "position_reg": _blank_number(cal.position_reg),
            "lock_reg": _blank_number(cal.lock_reg),
            "fault_reset_reg": _blank_number(cal.fault_reset_reg),
            "servo_zero_set": cal.zero_set,
            "clockwise_positive": bool(cal.clockwise_positive),
        }
        self.send(payload)

    def connect_serial(self) -> None:
        if self._flashing:
            messagebox.showinfo("串口", "正在升级固件，请等它结束再连接。", parent=self)
            return
        port = self.port_var.get().strip()
        if not port:
            messagebox.showinfo("串口", "没有选中 CDC 设备。可以改用仿真。", parent=self)
            return
        self.disconnect()
        baud = int(self.config.cdc_baud or "115200")
        self._connect_token += 1
        token = self._connect_token
        self.conn_var.set(f"正在连接 {port}…")

        def work() -> None:
            try:
                link = SerialLink(self.on_line)
                link.open(port, baud)
            except Exception as exc:  # noqa: BLE001 - port open can fail or stall
                self._post_ui(lambda error=exc, mark=token: self._connect_failed(mark, error))
                return
            self._post_ui(lambda opened=link, mark=token, name=port: self._connect_ready(mark, opened, name))

        threading.Thread(target=work, name="gimbal-serial-open", daemon=True).start()

    def _connect_failed(self, token: int, exc: Exception) -> None:
        if token != self._connect_token:
            return
        self.conn_var.set("未连接。没有硬件也可以计算摇臂角度。")
        messagebox.showerror("串口", str(exc), parent=self)

    def _connect_ready(self, token: int, link: SerialLink, port: str) -> None:
        if token != self._connect_token:
            link.close()
            return
        self.link = link
        self.sim = False
        self.bus_quality.connect()
        self._refresh_bus_quality()
        self.sim_row.pack_forget()
        self.conn_var.set(f"已连接 {port}")
        self.send({"cmd": "ping"})
        self.refresh_devices()

    def connect_sim(self) -> None:
        self.disconnect()
        self.link = SimLink(self.on_line)
        self.sim = True
        self.bus_quality.connect()
        self._refresh_bus_quality()
        self.sim_row.pack(fill=X, pady=(6, 0))
        self.conn_var.set("仿真连接。组帧会写进日志，总线上没有设备。")
        self.send({"cmd": "ping"})
        self.refresh_devices()

    def disconnect(self) -> None:
        self._connect_token += 1
        self._cancel_scan_watch()
        if self.link is not None:
            self.link.close()
        self.link = None
        self.sim = False
        if hasattr(self, "bus_quality"):
            self.bus_quality.disconnect()
            self._refresh_bus_quality()
        self._fw_seen = False
        self._fw_reported = False
        self.device_fw_version = ""
        self.device_fw_commit = ""
        self.armed.set(False)
        if hasattr(self, "sim_row"):
            self.sim_row.pack_forget()
        if hasattr(self, "cards"):
            for card in self.cards:
                card._cancel_arrival()
                card.show_platform("unknown")
                card.refresh_limit_lamps()
        if hasattr(self, "station_labels"):
            for station, label in self.station_labels.items():
                label.configure(text=f"{station} 未扫描", bg=label._online_bg, fg=label._online_fg)
        if hasattr(self, "device_hint"):
            self.device_hint.set("未扫描。连接后会列出站号；同一台的步进和舵机要一起接入。")
        if self.player.state in {"running", "paused"}:
            self.player.feed({"evt": "err", "msg": "连接已断开，脚本停在当前行"})
            self._finish_playback()
            self.script_status.set(self.player.message)
        self.conn_var.set("未连接。没有硬件也可以计算摇臂角度。")

    def arm(self) -> None:
        self.armed.set(True)
        self.send({"cmd": "arm"})
        self.conn_var.set(
            (("仿真" if self.sim else "串口") + " · 已解锁，只对在线平台下发")
            if self.link
            else "未连接，解锁只在连接后生效"
        )

    def estop(self) -> None:
        playing = self.player.state in {"running", "paused"}
        self.player.estop()
        self._finish_playback()
        if playing:
            self.script_status.set(self.player.message)
        self.armed.set(False)
        self.send({"cmd": "estop"})
        for card in self.cards:
            card._cancel_arrival()
            card.status.set("急停。在线步进会收到 0xFC；未接入的不进入队列。舵机只有配了扭矩寄存器才会写 0。")

    def destroy(self) -> None:
        for card in getattr(self, "cards", []):
            card._cancel_arrival()
            card.remember_geometry()
        try:
            save_config(self.config)
        except OSError:
            pass
        if hasattr(self, "_cancel_scan_watch"):
            self._cancel_scan_watch()
        if self.link is not None:
            self.link.close()
        self._ui_closed = True
        super().destroy()


def main() -> None:
    GimbalApp().mainloop()
