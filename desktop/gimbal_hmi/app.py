"""四台双轴云台操作台。技术栈对齐 tkinter + ttkbootstrap + pyserial，界面是本项目自己的。"""

from __future__ import annotations

import json
import math
import threading
import tkinter as tk
from tkinter import messagebox

import ttkbootstrap as ttk
from ttkbootstrap.constants import BOTH, END, LEFT, RIGHT, X
from ttkbootstrap.widgets.scrolled import ScrolledText

from gimbal_hmi.config_store import SM2924_REFERENCE, AppConfig, GimbalCal, load_config, save_config
from gimbal_hmi.geometry import gap_mm_from_theta, theta_deg_from_gap
from gimbal_hmi.link import SerialLink, SimLink, list_serial_ports

NAMES = ("G1", "G2", "G3", "G4")


def _font(root: tk.Misc) -> tuple[str, int]:
    import tkinter.font as tkfont

    families = set(tkfont.families(root))
    for name in ("Noto Sans CJK SC", "Source Han Sans SC", "WenQuanYi Micro Hei", "DejaVu Sans"):
        if name in families:
            return (name, 10)
    return ("TkDefaultFont", 10)


def _blank_number(text: str):
    stripped = text.strip()
    if stripped == "":
        return None
    return float(stripped) if any(ch in stripped for ch in ".eE") and not stripped.lower().startswith("0x") else int(stripped, 0)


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
        self.l_var = tk.StringVar(value=cal.arm_length_mm)
        self.d_var = tk.StringVar(value=cal.gap_mm)
        self.theta_var = tk.StringVar(value=cal.theta_deg)
        self.status = tk.StringVar(value="角度可在本地计算。下发前要有站号、寄存器和零点。")
        self.geometry_ok = False

        form = ttk.Frame(self)
        form.pack(fill=X)
        self._field(form, "臂长 l mm", self.l_var, 0)
        self._field(form, "间隙 d mm", self.d_var, 1)
        self._field(form, "θ °", self.theta_var, 2)

        actions = ttk.Frame(self)
        actions.pack(fill=X, pady=(8, 4))
        ttk.Button(actions, text="由间隙算角度", command=self.compute_from_gap, bootstyle="secondary").pack(side=LEFT)
        ttk.Button(actions, text="由角度算间隙", command=self.compute_from_theta, bootstyle="secondary").pack(side=LEFT, padx=6)
        ttk.Button(actions, text="下发距离模式", command=self.send_distance, bootstyle="warning").pack(side=LEFT)

        body = ttk.Frame(self)
        body.pack(fill=BOTH, expand=True, pady=(4, 0))
        self.canvas = tk.Canvas(body, width=210, height=112, highlightthickness=0, bg="#22262e")
        self.canvas.pack(side=LEFT, padx=(0, 8))
        step = ttk.Frame(body)
        step.pack(side=LEFT, fill=BOTH, expand=True)
        self.dir_var = tk.StringVar(value="0")
        self.acc_var = tk.StringVar()
        self.speed_var = tk.StringVar()
        self.pulses_var = tk.StringVar()
        ttk.Label(step, text="绝对位置按计数。51200 计数 = 一圈，不换算毫米。加减速度 1–200。").pack(anchor="w")
        row = ttk.Frame(step)
        row.pack(fill=X, pady=2)
        ttk.Label(row, text="方向").pack(side=LEFT)
        ttk.Combobox(row, textvariable=self.dir_var, values=("0 正转", "1 反转"), width=10, state="readonly").pack(side=LEFT, padx=4)
        self.dir_var.set("0 正转")
        self._inline(step, "加速度", self.acc_var)
        self._inline(step, "速度 RPM", self.speed_var)
        self._inline(step, "脉冲", self.pulses_var)
        buttons = ttk.Frame(step)
        buttons.pack(fill=X, pady=4)
        ttk.Button(buttons, text="绝对位置", command=self.send_absolute, bootstyle="info-outline").pack(side=LEFT)
        ttk.Button(buttons, text="停止", command=self.send_stop, bootstyle="secondary-outline").pack(side=LEFT, padx=6)
        ttk.Button(buttons, text="读到位", command=self.read_arrived, bootstyle="secondary-outline").pack(side=LEFT)
        limit_row = ttk.Frame(step)
        limit_row.pack(fill=X, pady=2)
        ttk.Button(limit_row, text="开启两端限位", command=self.enable_limits, bootstyle="secondary-outline").pack(side=LEFT)
        ttk.Button(limit_row, text="左有限位回零", command=lambda: self.home_limit(2), bootstyle="secondary-outline").pack(side=LEFT, padx=6)
        ttk.Button(limit_row, text="校准", command=self.calibrate_this, bootstyle="warning-outline").pack(side=LEFT)
        ttk.Button(limit_row, text="设置零位", command=self.set_servo_zero, bootstyle="secondary-outline").pack(side=LEFT, padx=6)
        ttk.Button(buttons, text="标定", command=self.open_calibration, bootstyle="link").pack(side=RIGHT)

        ttk.Label(self, textvariable=self.status, wraplength=520, justify="left").pack(anchor="w", pady=(6, 0))
        self.draw()

    def _field(self, parent, label: str, variable: tk.StringVar, column: int) -> None:
        box = ttk.Frame(parent)
        box.grid(row=0, column=column, padx=(0, 8), sticky="ew")
        parent.columnconfigure(column, weight=1)
        ttk.Label(box, text=label).pack(anchor="w")
        ttk.Entry(box, textvariable=variable, width=12).pack(fill=X)

    def _inline(self, parent, label: str, variable: tk.StringVar) -> None:
        row = ttk.Frame(parent)
        row.pack(fill=X, pady=1)
        ttk.Label(row, text=label, width=10).pack(side=LEFT)
        ttk.Entry(row, textvariable=variable, width=12).pack(side=LEFT, fill=X, expand=True)

    def remember_geometry(self) -> None:
        self.cal.arm_length_mm = self.l_var.get().strip()
        self.cal.gap_mm = self.d_var.get().strip()
        self.cal.theta_deg = self.theta_var.get().strip()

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
            canvas.create_text(width / 2, height / 2, text="待计算", fill="#c4c7ce")
            return
        span = 72
        origin_x, origin_y = 24, 12
        line_y = origin_y + span
        canvas.create_line(12, line_y, width - 12, line_y, fill="#8ab4f8", width=2)
        canvas.create_text(width - 46, line_y - 12, text="直线 n", fill="#8ab4f8")
        radians = math.radians(theta)
        end_x = origin_x + span * math.cos(radians)
        end_y = origin_y + span * math.sin(radians)
        canvas.create_line(origin_x, origin_y, end_x, end_y, fill="#f0c674", width=3)
        canvas.create_line(end_x, end_y, end_x, line_y, fill="#81c995", dash=(3, 2))
        canvas.create_oval(origin_x - 3, origin_y - 3, origin_x + 3, origin_y + 3, fill="#e8eaed", outline="")
        canvas.create_oval(end_x - 3, end_y - 3, end_x + 3, end_y + 3, fill="#81c995", outline="")
        canvas.create_text(12, height - 10, text="0° 平行直线，顺时针摆向直线", fill="#9aa0a6", anchor="w")

    def send_distance(self) -> None:
        self.compute_from_gap()
        if not self.geometry_ok:
            return
        self.app.send_gimbal_config(self.index)
        self.app.send(
            {
                "cmd": "servo",
                "gimbal": self.index + 1,
                "op": "distance",
                "l_mm": float(self.l_var.get()),
                "d_mm": float(self.d_var.get()),
            }
        )

    def send_absolute(self) -> None:
        try:
            direction = int(self.dir_var.get().split()[0])
            acc = int(float(self.acc_var.get()))
            speed = int(float(self.speed_var.get()))
            pulses = int(float(self.pulses_var.get()))
        except ValueError:
            self.status.set("绝对位置需要方向、加速度、速度和脉冲。脉冲没有默认值。")
            return
        if acc < 1 or acc > 200:
            self.status.set("正常运行加减速度须为 1–200。0 是直接启动，不下发。")
            return
        self.app.send(
            {
                "cmd": "stepper",
                "gimbal": self.index + 1,
                "op": "abs",
                "dir": direction,
                "acc": acc,
                "speed_rpm": speed,
                "pulses": pulses,
            }
        )

    def send_stop(self) -> None:
        self.app.send({"cmd": "stepper", "gimbal": self.index + 1, "op": "stop"})

    def read_arrived(self) -> None:
        self.app.send({"cmd": "stepper", "gimbal": self.index + 1, "op": "read_arrived"})

    def enable_limits(self) -> None:
        self.app.send({"cmd": "stepper", "gimbal": self.index + 1, "op": "limits", "enabled": 1})

    def home_limit(self, kind: int) -> None:
        try:
            direction = int(self.dir_var.get().split()[0])
            speed = int(float(self.speed_var.get()))
        except ValueError:
            self.status.set("有限位回零需要方向和速度。速度没有默认值。")
            return
        self.app.send(
            {
                "cmd": "stepper",
                "gimbal": self.index + 1,
                "op": "home_limit",
                "kind": kind,
                "dir": direction,
                "speed_rpm": speed,
            }
        )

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
            speed = int(float(self.speed_var.get()))
        except ValueError:
            self.status.set("校准需要方向和回零速度。速度没有默认值。")
            return
        if speed < 1 or speed > 6000:
            self.status.set("回零速度须为 1–6000 RPM。")
            return
        self.app.send_gimbal_config(self.index)
        self.status.set(f"{NAMES[self.index]} 正在校准。只动这一台的步进和舵机。")
        self.app.send(
            {
                "cmd": "stepper",
                "gimbal": self.index + 1,
                "op": "calibrate",
                "dir": direction,
                "speed_rpm": speed,
            }
        )

    def set_servo_zero(self) -> None:
        if not self.cal.lock_reg.strip() or not self.cal.fault_reset_reg.strip():
            self.status.set("缺少锁标志或故障复位寄存器。请在标定里载入 SM2924BLMB 工作参考，不下发。")
            return
        if self.app.link is None:
            self.status.set("未连接，零位不会写入。")
            return
        if not self.app.armed.get():
            self.status.set("请先解锁")
            return
        first = messagebox.askokcancel(
            "设置零位",
            f"只把 {NAMES[self.index]} 的当前位置写成中位。这是 SM2924BLMB 工作参考，尚未在 C002 上核实。",
            parent=self.app,
        )
        if not first:
            return
        second = messagebox.askokcancel(
            "再次确认",
            "将先把锁标志写 0，再向故障复位写 4。不会写地址 40，也不会带动其它台。",
            parent=self.app,
        )
        if not second:
            return
        self.app.send_gimbal_config(self.index)
        self.app.send({"cmd": "servo", "gimbal": self.index + 1, "op": "set_center"})
        self.cal.zero_set = True
        self.status.set(f"{NAMES[self.index]} 已请求把当前位置设为中位。")


class CalibrationDialog(ttk.Toplevel):
    def __init__(self, app: "GimbalApp", card: GimbalCard) -> None:
        super().__init__(app)
        self.app = app
        self.card = card
        self.title(f"{NAMES[card.index]} 标定")
        self.geometry("460x520")
        cal = card.cal
        self.vars = {
            "pulses_per_rev": tk.StringVar(value=cal.pulses_per_rev),
            "lead_mm": tk.StringVar(value=cal.lead_mm),
            "servo_station": tk.StringVar(value=cal.servo_station),
            "zero_counts": tk.StringVar(value=cal.zero_counts),
            "counts_per_rev": tk.StringVar(value=cal.counts_per_rev),
            "target_reg": tk.StringVar(value=cal.target_reg),
            "torque_reg": tk.StringVar(value=cal.torque_reg),
            "position_reg": tk.StringVar(value=cal.position_reg),
            "counts_per_mm": tk.StringVar(value=cal.counts_per_mm),
            "lock_reg": tk.StringVar(value=cal.lock_reg),
            "fault_reset_reg": tk.StringVar(value=cal.fault_reset_reg),
        }
        frame = ttk.Frame(self, padding=14)
        frame.pack(fill=BOTH, expand=True)
        ttk.Label(
            frame,
            text="空着的项保持未标定。这里没有导程、每毫米计数或 C002 寄存器的出厂数字。",
            wraplength=420,
        ).pack(anchor="w", pady=(0, 8))
        for label, key in (
            ("步进每圈脉冲", "pulses_per_rev"),
            ("导程 mm/圈", "lead_mm"),
            ("舵机站号，空则用 11–14", "servo_station"),
            ("θ=0 时的计数", "zero_counts"),
            ("舵机每圈计数", "counts_per_rev"),
            ("目标位置寄存器", "target_reg"),
            ("扭矩寄存器", "torque_reg"),
            ("当前位置寄存器", "position_reg"),
            ("实测 counts/mm", "counts_per_mm"),
            ("锁标志寄存器", "lock_reg"),
            ("故障复位寄存器", "fault_reset_reg"),
        ):
            row = ttk.Frame(frame)
            row.pack(fill=X, pady=2)
            ttk.Label(row, text=label, width=18).pack(side=LEFT)
            ttk.Entry(row, textvariable=self.vars[key]).pack(side=LEFT, fill=X, expand=True)
        ttk.Button(frame, text="填入每圈 51200 计数（只表示一圈，不换算毫米）", command=self.fill_51200, bootstyle="link").pack(anchor="w")
        ttk.Button(frame, text="填入官网 4096 步/圈（不能替代内存表）", command=self.fill_4096, bootstyle="link").pack(anchor="w")
        ttk.Button(frame, text="载入 SM2924BLMB 工作参考表（待实机核对）", command=self.fill_reference, bootstyle="link").pack(anchor="w")
        ttk.Label(frame, text=SM2924_REFERENCE["source"], wraplength=420).pack(anchor="w", pady=6)
        ttk.Button(frame, text="保存", command=self.save, bootstyle="success").pack(anchor="e", pady=8)

    def fill_51200(self) -> None:
        self.vars["pulses_per_rev"].set("51200")

    def fill_4096(self) -> None:
        self.vars["counts_per_rev"].set("4096")

    def fill_reference(self) -> None:
        self.vars["target_reg"].set(SM2924_REFERENCE["target_reg"])
        self.vars["torque_reg"].set(SM2924_REFERENCE["torque_reg"])
        self.vars["position_reg"].set(SM2924_REFERENCE["position_reg"])
        self.vars["lock_reg"].set(SM2924_REFERENCE["lock_reg"])
        self.vars["fault_reset_reg"].set(SM2924_REFERENCE["fault_reset_reg"])
        self.card.cal.reference_filled = True

    def save(self) -> None:
        for key, variable in self.vars.items():
            setattr(self.card.cal, key, variable.get().strip())
        self.card.remember_geometry()
        save_config(self.app.config)
        self.app.send_gimbal_config(self.card.index)
        self.card.status.set("标定已保存。仍然为空的项不会参与下发。")
        self.destroy()


class GimbalApp(ttk.Window):
    def __init__(self) -> None:
        super().__init__(title="四台双轴云台", themename="bootstrap-dark")
        self.geometry("1280x1040")
        self.minsize(1100, 760)
        self.font = _font(self)
        self.option_add("*Font", self.font)
        self.config_data = load_config()
        self.config = self.config_data
        self.link = None
        self.sim = False
        self.armed = tk.BooleanVar(value=False)
        self.port_var = tk.StringVar()
        self.conn_var = tk.StringVar(value="未连接。没有硬件也可以计算摇臂角度。")
        self._build()

    def _build(self) -> None:
        banner = ttk.Frame(self, padding=(12, 8))
        banner.pack(fill=X)
        ttk.Label(banner, text="四台双轴云台", font=(self.font[0], 18, "bold")).pack(anchor="w")
        ttk.Label(
            banner,
            text="PD57S1 为 RS485-PLC 零售版。左限位 0 mm 接 DIR，右限位 2000 mm 接 EN，低电平触发。COM 接 3.3–24 V 高电平，与开关高电平一致，不接 GND，电压未确认所以不写死 5 V。EN 不当到位输出。",
            wraplength=1180,
        ).pack(anchor="w")

        bar = ttk.Frame(self, padding=(12, 0, 12, 8))
        bar.pack(fill=X)
        ttk.Label(bar, text="CDC").pack(side=LEFT)
        self.ports = ttk.Combobox(bar, textvariable=self.port_var, width=22)
        self.ports.pack(side=LEFT, padx=6)
        ttk.Button(bar, text="刷新", command=self.refresh_ports, bootstyle="secondary").pack(side=LEFT)
        ttk.Button(bar, text="连接", command=self.connect_serial, bootstyle="success").pack(side=LEFT, padx=6)
        ttk.Button(bar, text="仿真", command=self.connect_sim, bootstyle="info").pack(side=LEFT)
        ttk.Button(bar, text="断开", command=self.disconnect, bootstyle="secondary-outline").pack(side=LEFT, padx=6)
        ttk.Button(bar, text="解锁", command=self.arm, bootstyle="warning").pack(side=LEFT, padx=(16, 6))
        ttk.Button(bar, text="急停", command=self.estop, bootstyle="danger").pack(side=LEFT)
        ttk.Label(bar, textvariable=self.conn_var).pack(side=RIGHT)
        self.refresh_ports()

        log_frame = ttk.Labelframe(self, text=" JSON Lines ", padding=8)
        log_frame.pack(side="bottom", fill=X, padx=12, pady=(0, 10))
        self.log = ScrolledText(log_frame, height=6, auto_hide=True)
        self.log.pack(fill=X)
        self._write_log(
            "界面已启动。步进 G1–G4 站号 1–4，舵机站号 11–14，共用 115200 8N1。"
            "新的 PD57S1 出厂是私有协议、地址 01H，要单机先切到 Modbus 再改址，然后才能并网。"
        )

        grid = ttk.Frame(self, padding=(12, 0))
        grid.pack(fill=BOTH, expand=True)
        self.cards: list[GimbalCard] = []
        for index in range(4):
            card = GimbalCard(grid, index, self.config.gimbals[index], self)
            card.grid(row=index // 2, column=index % 2, sticky="nsew", padx=6, pady=6)
            self.cards.append(card)
        grid.columnconfigure(0, weight=1)
        grid.columnconfigure(1, weight=1)
        grid.rowconfigure(0, weight=1)
        grid.rowconfigure(1, weight=1)

    def refresh_ports(self) -> None:
        ports = list_serial_ports()
        self.ports.configure(values=ports)
        if ports and not self.port_var.get():
            self.port_var.set(ports[0])

    def _write_log(self, text: str) -> None:
        widget = getattr(self.log, "text", self.log)
        widget.insert(END, text + "\n")
        widget.see(END)
        if "请先设置零位" in text or "只校准这一台" in text:
            for index, name in enumerate(NAMES):
                if f'"gimbal": {index + 1}' in text or f'"gimbal":{index + 1}' in text:
                    if "请先设置零位" in text:
                        self.cards[index].status.set(f"{name} 正在校准步进。舵机尚未设置零位，不回零。")
                    else:
                        self.cards[index].status.set(f"{name} 正在校准。其它台不动。")

    def on_line(self, text: str) -> None:
        if threading.current_thread() is threading.main_thread():
            self._write_log(text)
        else:
            self.after(0, lambda value=text: self._write_log(value))

    def send(self, payload: dict) -> None:
        if self.link is None:
            self._write_log("未连接，这条指令只留在界面：" + json.dumps(payload, ensure_ascii=False))
            gimbal = payload.get("gimbal")
            if isinstance(gimbal, int) and 1 <= gimbal <= 4:
                self.cards[gimbal - 1].status.set("未连接，角度或脉冲没有发到控制器。")
            return
        try:
            self.link.send(payload)
        except Exception as exc:  # noqa: BLE001 - show the port error on the console
            self._write_log(f"发送失败：{exc}")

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
            "lock_reg": _blank_number(cal.lock_reg),
            "fault_reset_reg": _blank_number(cal.fault_reset_reg),
            "servo_zero_set": cal.zero_set,
        }
        if self.link is not None:
            self.link.send(payload)

    def connect_serial(self) -> None:
        port = self.port_var.get().strip()
        if not port:
            messagebox.showinfo("串口", "没有选中 CDC 设备。可以改用仿真。", parent=self)
            return
        self.disconnect()
        try:
            link = SerialLink(self.on_line)
            link.open(port, int(self.config.cdc_baud or "115200"))
        except Exception as exc:  # noqa: BLE001
            messagebox.showerror("串口", str(exc), parent=self)
            return
        self.link = link
        self.sim = False
        self.conn_var.set(f"已连接 {port}")
        self.send({"cmd": "ping"})

    def connect_sim(self) -> None:
        self.disconnect()
        self.link = SimLink(self.on_line)
        self.sim = True
        self.conn_var.set("仿真连接。组帧会写进日志，总线上没有设备。")
        self.send({"cmd": "ping"})

    def disconnect(self) -> None:
        if self.link is not None:
            self.link.close()
        self.link = None
        self.sim = False
        self.armed.set(False)
        self.conn_var.set("未连接。没有硬件也可以计算摇臂角度。")

    def arm(self) -> None:
        self.armed.set(True)
        self.send({"cmd": "arm"})
        self.conn_var.set(("仿真" if self.sim else "串口") + " · 已解锁" if self.link else "未连接，解锁只在连接后生效")

    def estop(self) -> None:
        self.armed.set(False)
        self.send({"cmd": "estop"})
        for card in self.cards:
            card.status.set("急停。四台步进站号会收到 0xFC；舵机只有配了扭矩寄存器才会写 0。")

    def destroy(self) -> None:
        for card in getattr(self, "cards", []):
            card.remember_geometry()
        try:
            save_config(self.config)
        except OSError:
            pass
        if self.link is not None:
            self.link.close()
        super().destroy()


def main() -> None:
    GimbalApp().mainloop()
