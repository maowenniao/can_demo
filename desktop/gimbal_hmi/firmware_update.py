"""从 GitHub 下载已核对的烧录文件，再用 esptool 写入 ESP32-S3。"""

from __future__ import annotations

import hashlib
import importlib.util
import json
import math
import queue
import shutil
import ssl
import subprocess
import sys
import tempfile
import threading
import tkinter as tk
import urllib.error
import urllib.request
from dataclasses import dataclass
from pathlib import Path
from typing import Callable

import ttkbootstrap as ttk
from ttkbootstrap.constants import BOTH, END, LEFT, RIGHT, X
from ttkbootstrap.widgets.scrolled import ScrolledText

MANIFEST_URL = "https://raw.githubusercontent.com/maowenniao/can_demo/main/firmware/release/manifest.json"
RELEASE_URL = "https://raw.githubusercontent.com/maowenniao/can_demo/main/firmware/release"
HTTP_TIMEOUT_S = 20.0
DOWNLOAD_TIMEOUT_S = 60.0
FLASH_ORDER = (
    ("bootloader.bin", 0x0, "0x0"),
    ("partitions.bin", 0x8000, "0x8000"),
    ("firmware.bin", 0x10000, "0x10000"),
)
BOARD_CHIP = "esp32s3"
BOARD_BAUD = 460800
BOARD_FLASH_MODE = "dio"
BOARD_FLASH_FREQ = "80m"
BOARD_FLASH_SIZE = "16MB"
ESPTOOL_INSTALL = "py -m pip install esptool"
ESPTOOL_CHILD = "--esptool-child"


class FirmwareUpdateError(Exception):
    """升级中止。消息可以直接显示给操作者。"""


@dataclass(frozen=True)
class ReleaseFile:
    name: str
    offset: int
    offset_text: str
    size: int
    sha256: str


@dataclass(frozen=True)
class ReleaseManifest:
    firmware_commit: str
    chip: str
    baud: int
    flash_mode: str
    flash_freq: str
    flash_size: str
    files: tuple[ReleaseFile, ...]
    version: str = ""
    notes: str = ""

    def file(self, name: str) -> ReleaseFile:
        for item in self.files:
            if item.name == name:
                return item
        raise FirmwareUpdateError(f"固件清单里没有 {name}。")


def is_frozen() -> bool:
    return bool(getattr(sys, "frozen", False))


def esptool_install_hint() -> str:
    if is_frozen():
        return "安装包里没有带上 esptool，无法烧录。请重新下载 GimbalHMI.exe。"
    return f"没有安装 esptool。请在桌面环境里运行：{ESPTOOL_INSTALL}"


def probe_esptool() -> str | None:
    if importlib.util.find_spec("esptool") is None:
        return esptool_install_hint()
    return None


def _offset(value: object) -> int:
    if isinstance(value, int) and not isinstance(value, bool):
        return value
    text = str(value).strip()
    try:
        return int(text, 0)
    except ValueError as exc:
        raise FirmwareUpdateError(f"固件清单里的烧录地址无法识别：{text}") from exc


def parse_manifest(raw: object) -> ReleaseManifest:
    if not isinstance(raw, dict):
        raise FirmwareUpdateError("固件清单不是 JSON 对象。")
    try:
        commit = str(raw["firmware_commit"]).strip()
        chip = str(raw["chip"]).strip()
        baud = int(raw["baud"])
        flash_mode = str(raw["flash_mode"]).strip()
        flash_freq = str(raw["flash_freq"]).strip()
        flash_size = str(raw["flash_size"]).strip()
        listed = raw["files"]
    except (KeyError, TypeError, ValueError) as exc:
        raise FirmwareUpdateError("固件清单缺少烧录所需的字段。") from exc
    if not commit or not isinstance(listed, list):
        raise FirmwareUpdateError("固件清单缺少版本或文件列表。")
    if (chip, baud, flash_mode, flash_freq, flash_size) != (
        BOARD_CHIP,
        BOARD_BAUD,
        BOARD_FLASH_MODE,
        BOARD_FLASH_FREQ,
        BOARD_FLASH_SIZE,
    ):
        raise FirmwareUpdateError("固件清单与这块 ESP32-S3 的烧录参数不一致，已中止。")
    by_name: dict[str, ReleaseFile] = {}
    for item in listed:
        if not isinstance(item, dict):
            raise FirmwareUpdateError("固件清单里的文件项不是对象。")
        try:
            name = str(item["name"]).strip()
            size = int(item["size"])
            digest = str(item["sha256"]).strip().lower()
            offset = _offset(item["offset"])
        except (KeyError, TypeError, ValueError) as exc:
            raise FirmwareUpdateError("固件清单里的文件项缺少名称、地址、大小或校验和。") from exc
        if size < 0 or len(digest) != 64 or any(ch not in "0123456789abcdef" for ch in digest):
            raise FirmwareUpdateError(f"{name or '文件'} 的大小或 SHA256 无效。")
        by_name[name] = ReleaseFile(name, offset, "", size, digest)
    files: list[ReleaseFile] = []
    for name, offset, text in FLASH_ORDER:
        item = by_name.get(name)
        if item is None or item.offset != offset:
            raise FirmwareUpdateError(f"固件清单里的 {name} 地址不是 {text}。")
        files.append(ReleaseFile(name, offset, text, item.size, item.sha256))
    version = raw.get("version", "")
    notes = raw.get("notes", "")
    if version is None:
        version = ""
    if notes is None:
        notes = ""
    if not isinstance(version, str) or not isinstance(notes, str):
        raise FirmwareUpdateError("固件清单里的 version 或 notes 必须是字符串。")
    return ReleaseManifest(
        commit,
        chip,
        baud,
        flash_mode,
        flash_freq,
        flash_size,
        tuple(files),
        version.strip(),
        notes.strip(),
    )


def _is_cert_verify_error(exc: BaseException) -> bool:
    if isinstance(exc, ssl.SSLCertVerificationError):
        return True
    return isinstance(exc, urllib.error.URLError) and isinstance(exc.reason, ssl.SSLError)


def _certificate_help(detail: str) -> str:
    return (
        f"无法验证 GitHub 的 HTTPS 证书（{detail}）。"
        "请运行 pip install certifi 后重试。"
        "在 macOS 上也可以双击 Python 安装目录里的 Install Certificates.command。"
    )


def _http_error(url: str, exc: urllib.error.HTTPError) -> FirmwareUpdateError:
    return FirmwareUpdateError(f"GitHub 返回 {exc.code}，没有拿到 {url.rsplit('/', 1)[-1]}。")


def _network_error(exc: BaseException) -> FirmwareUpdateError:
    return FirmwareUpdateError(f"连不上 GitHub（{exc}）。请检查网络后重试。")


def _body_from(response) -> bytes:
    with response as handle:
        return handle.read()


def _certifi_context() -> ssl.SSLContext | None:
    """python.org 的 macOS 安装常常没有根证书。certifi 提供一套仍会校验的 CA。"""
    try:
        import certifi
    except ImportError:
        return None
    try:
        return ssl.create_default_context(cafile=certifi.where())
    except (OSError, ssl.SSLError):
        return None


def _curl_argv(url: str, timeout: float) -> list[str] | None:
    curl = shutil.which("curl")
    if not curl:
        return None
    # 不用 -k。macOS 和 Windows 自带的 curl 走系统证书库，仍然校验服务器证书。
    seconds = max(1, math.ceil(timeout))
    return [curl, "-fsSL", "--connect-timeout", "15", "--max-time", str(seconds), url]


def _read_with_curl(url: str, timeout: float, cause: BaseException) -> bytes:
    argv = _curl_argv(url, timeout)
    if argv is None:
        raise FirmwareUpdateError(_certificate_help("系统里没有 curl")) from cause
    try:
        completed = subprocess.run(
            argv,
            capture_output=True,
            check=False,
            timeout=max(1, math.ceil(timeout)) + 5,
        )
    except (OSError, subprocess.TimeoutExpired) as exc:
        raise _network_error(exc) from exc
    if completed.returncode != 0:
        detail = (completed.stderr or b"").decode("utf-8", "replace").strip()
        raise FirmwareUpdateError(_certificate_help(detail or f"curl 退出码 {completed.returncode}")) from cause
    return completed.stdout


def _read_with_certifi_or_curl(request: urllib.request.Request, url: str, timeout: float, cause: BaseException) -> bytes:
    context = _certifi_context()
    if context is not None:
        try:
            return _body_from(urllib.request.urlopen(request, timeout=timeout, context=context))
        except urllib.error.HTTPError as exc:
            raise _http_error(url, exc) from exc
        except (urllib.error.URLError, TimeoutError, OSError) as exc:
            if not _is_cert_verify_error(exc):
                raise _network_error(exc) from exc
            cause = exc
    return _read_with_curl(url, timeout, cause)


def _read_url(url: str, timeout: float, opener=urllib.request.urlopen) -> bytes:
    request = urllib.request.Request(url, headers={"User-Agent": "gimbal-hmi"})
    try:
        return _body_from(opener(request, timeout=timeout))
    except urllib.error.HTTPError as exc:
        raise _http_error(url, exc) from exc
    except (urllib.error.URLError, TimeoutError, OSError) as exc:
        if _is_cert_verify_error(exc):
            # 清单和 bin 都走这里。调用方在后台线程里下载，界面不会被这次重试堵住。
            return _read_with_certifi_or_curl(request, url, timeout, exc)
        raise _network_error(exc) from exc


def fetch_manifest(
    url: str = MANIFEST_URL,
    timeout: float = HTTP_TIMEOUT_S,
    opener=urllib.request.urlopen,
) -> ReleaseManifest:
    body = _read_url(url, timeout, opener)
    try:
        payload = json.loads(body.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise FirmwareUpdateError("固件清单不是有效的 JSON。") from exc
    return parse_manifest(payload)


def file_url(name: str) -> str:
    return f"{RELEASE_URL}/{name}"


def verify_bytes(name: str, data: bytes, size: int, sha256: str) -> None:
    digest = hashlib.sha256(data).hexdigest()
    if len(data) != size:
        raise FirmwareUpdateError(f"{name} 大小是 {len(data)} 字节，清单要求 {size} 字节。已中止，不会烧录。")
    if digest != sha256:
        raise FirmwareUpdateError(f"{name} 的 SHA256 与清单不符。已中止，不会烧录。")


def download_verified(
    manifest: ReleaseManifest,
    directory: Path,
    *,
    opener=urllib.request.urlopen,
    timeout: float = DOWNLOAD_TIMEOUT_S,
    on_status: Callable[[str], None] | None = None,
) -> dict[str, Path]:
    directory.mkdir(parents=True, exist_ok=True)
    paths: dict[str, Path] = {}
    for item in manifest.files:
        if on_status:
            on_status(f"正在下载 {item.name}")
        data = _read_url(file_url(item.name), timeout, opener)
        verify_bytes(item.name, data, item.size, item.sha256)
        path = directory / item.name
        path.write_bytes(data)
        stored = path.read_bytes()
        verify_bytes(item.name, stored, item.size, item.sha256)
        paths[item.name] = path
        if on_status:
            on_status(f"{item.name} 已核对，{item.size} 字节。")
    return paths


def esptool_argv_prefix() -> list[str]:
    """未打包时用 python -m esptool。打包后改走本程序的 --esptool-child，避免把界面再启动一次。"""
    if is_frozen():
        return [sys.executable, ESPTOOL_CHILD]
    return [sys.executable, "-m", "esptool"]


def build_esptool_argv(port: str, manifest: ReleaseManifest, paths: dict[str, Path]) -> list[str]:
    argv = [
        *esptool_argv_prefix(),
        "--chip",
        manifest.chip,
        "--port",
        port,
        "--baud",
        str(manifest.baud),
        "--before",
        "default_reset",
        "--after",
        "hard_reset",
        "write_flash",
        "-z",
        "--flash_mode",
        manifest.flash_mode,
        "--flash_freq",
        manifest.flash_freq,
        "--flash_size",
        manifest.flash_size,
    ]
    for item in manifest.files:
        if item.name not in paths:
            raise FirmwareUpdateError(f"缺少已核对的 {item.name}，不会烧录。")
        argv.extend((item.offset_text, str(paths[item.name])))
    return argv


def commits_match(current: str, remote: str) -> bool:
    left = (current or "").strip().lower()
    right = (remote or "").strip().lower()
    if not left or not right:
        return False
    return left == right or left.startswith(right) or right.startswith(left)


def compare_firmware(
    *,
    connected: bool,
    reported: bool,
    current_version: str = "",
    current_commit: str = "",
    remote_version: str = "",
    remote_commit: str = "",
    remote_notes: str = "",
    pending: bool = False,
) -> dict:
    """升级页上的当前版本、GitHub 版本和对比结论。"""
    short = (remote_commit or "").strip()
    if len(short) > 7:
        short = short[:7]
    remote_parts = []
    if (remote_version or "").strip():
        remote_parts.append(remote_version.strip())
    if short:
        remote_parts.append(f"({short})")
    remote_text = " ".join(remote_parts) if remote_parts else "未知"
    if (remote_notes or "").strip():
        remote_text = remote_text + "\n" + remote_notes.strip()
    if not connected:
        return {
            "current": "未连接（无法读取当前版本）",
            "remote": remote_text,
            "conclusion": "未连接设备，无法对比当前版本（可直接刷写）",
            "up_to_date": False,
        }
    if pending and not reported:
        return {
            "current": "已连接，尚未收到版本应答",
            "remote": remote_text,
            "conclusion": "已连接，还没有收到版本（可直接刷写）",
            "up_to_date": False,
        }
    if not reported:
        current = "旧版固件（未上报版本）"
        newest = (remote_version or "").strip() or short or "最新"
        return {
            "current": current,
            "remote": remote_text,
            "conclusion": f"发现新版本，建议升级（{current} → {newest}）",
            "up_to_date": False,
        }
    version = (current_version or "").strip()
    commit = (current_commit or "").strip()
    current_text = f"{version} ({commit})" if version and commit else (version or (f"({commit})" if commit else ""))
    if commits_match(commit, remote_commit):
        return {
            "current": current_text,
            "remote": remote_text,
            "conclusion": "当前已是最新版本（如需重刷仍可点确定）",
            "up_to_date": True,
        }
    newest = short or (remote_version or "").strip() or "最新"
    shown = commit[:7] if commit else (version or "当前")
    return {
        "current": current_text or "旧版固件（未上报版本）",
        "remote": remote_text,
        "conclusion": f"发现新版本，建议升级（{shown} → {newest}）",
        "up_to_date": False,
    }


def run_esptool(argv: list[str], on_line: Callable[[str], None], popen=subprocess.Popen) -> int:
    try:
        process = popen(argv, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
    except FileNotFoundError as exc:
        raise FirmwareUpdateError(esptool_install_hint()) from exc
    if process.stdout is None:
        raise FirmwareUpdateError("esptool 没有输出，烧录已中止。")
    collected: list[str] = []
    for line in process.stdout:
        text = line.rstrip("\n")
        collected.append(text)
        on_line(text)
    code = process.wait()
    blob = "\n".join(collected)
    if "No module named esptool" in blob:
        raise FirmwareUpdateError(esptool_install_hint())
    if code != 0:
        raise FirmwareUpdateError(f"烧录失败，esptool 退出码 {code}。")
    return code


def flash_release(
    port: str,
    manifest: ReleaseManifest,
    *,
    opener=urllib.request.urlopen,
    popen=subprocess.Popen,
    probe: Callable[[], str | None] = probe_esptool,
    on_line: Callable[[str], None] | None = None,
) -> None:
    missing = probe()
    if missing:
        raise FirmwareUpdateError(missing)

    def status(text: str) -> None:
        if on_line:
            on_line(text)

    directory = Path(tempfile.mkdtemp(prefix="gimbal-fw-"))
    try:
        paths = download_verified(manifest, directory, opener=opener, on_status=status)
        argv = build_esptool_argv(port, manifest, paths)
        status("开始烧录。请保持 USB 连接，不要拔线。")
        run_esptool(argv, status, popen=popen)
    finally:
        shutil.rmtree(directory, ignore_errors=True)


class FirmwareUpdateDialog(ttk.Toplevel):
    def __init__(self, app, port: str, *, autoload: bool = True) -> None:
        super().__init__(app)
        self.app = app
        self.port = port
        self.title("在线升级固件")
        self.resizable(False, False)
        self.transient(app)
        self._manifest: ReleaseManifest | None = None
        self._busy = False
        self._closed = False
        self._ui_queue: queue.Queue = queue.Queue()
        self.summary = tk.StringVar(value="正在从 GitHub 读取固件清单…")
        self.version_detail = tk.StringVar(value="")
        self.version_badge = tk.StringVar(value="")
        frame = ttk.Frame(self, padding=16)
        frame.pack(fill=BOTH, expand=True)
        panel = tk.Frame(frame, bg="#1b2430", padx=10, pady=8)
        panel.pack(fill=X, pady=(0, 8))
        tk.Label(
            panel,
            text="版本对比",
            bg="#1b2430",
            fg="#f4f8ff",
            font=(self.app.font[0], 12, "bold"),
            anchor="w",
        ).pack(fill=X)
        tk.Label(
            panel,
            textvariable=self.version_detail,
            bg="#1b2430",
            fg="#d5e4f7",
            justify="left",
            anchor="w",
            wraplength=520,
        ).pack(fill=X, pady=(4, 2))
        tk.Label(
            panel,
            textvariable=self.version_badge,
            bg="#1b2430",
            fg="#ffe08a",
            justify="left",
            anchor="w",
            wraplength=520,
            font=(self.app.font[0], 11, "bold"),
        ).pack(fill=X)
        ttk.Label(frame, textvariable=self.summary, wraplength=520, justify="left").pack(anchor="w")
        self.log = ScrolledText(frame, height=12, width=72, autohide=True)
        self.log.pack(fill=BOTH, expand=True, pady=(10, 0))
        mono = getattr(self.app, "mono_font", None)
        if mono is not None:
            getattr(self.log, "text", self.log).configure(font=mono)
        row = ttk.Frame(frame)
        row.pack(fill=X, pady=(12, 0))
        self.cancel_button = ttk.Button(row, text="取消", command=self.close)
        self.cancel_button.pack(side=RIGHT)
        self.ok_button = ttk.Button(row, text="确定", command=self.confirm, bootstyle="warning", state="disabled")
        self.ok_button.pack(side=RIGHT, padx=(0, 8))
        self.protocol("WM_DELETE_WINDOW", self.close)
        self.bind("<Escape>", lambda _event: self.close())
        self.update_idletasks()
        self.geometry(f"+{app.winfo_rootx() + 70}+{app.winfo_rooty() + 80}")
        self.after(40, self._drain_ui)
        self.refresh_version()
        if autoload:
            threading.Thread(target=self._load_remote, name="gimbal-fw-manifest", daemon=True).start()
        from gimbal_hmi.theme import polish_buttons

        polish_buttons(self)

    def show_manifest(self, manifest: ReleaseManifest) -> None:
        self._manifest = manifest
        lines = [
            f"远程固件 {manifest.firmware_commit}",
            f"芯片 {manifest.chip}，波特率 {manifest.baud}，{manifest.flash_mode}，{manifest.flash_freq}，{manifest.flash_size}",
        ]
        for item in manifest.files:
            lines.append(f"{item.name}  {item.offset_text}  {item.size} 字节")
        lines.append(f"将烧录到 {self.port}。点「确定」后会停止脚本、断开串口，再下载、校验并烧录。")
        self.summary.set("\n".join(lines))
        self.refresh_version()
        if not self._busy:
            self.ok_button.configure(state="normal")

    def refresh_version(self) -> None:
        state = {}
        getter = getattr(self.app, "firmware_link_state", None)
        if callable(getter):
            state = getter()
        remote_version = ""
        remote_commit = ""
        remote_notes = ""
        if self._manifest is not None:
            remote_version = self._manifest.version
            remote_commit = self._manifest.firmware_commit
            remote_notes = self._manifest.notes
        compared = compare_firmware(
            connected=bool(state.get("connected")),
            reported=bool(state.get("reported")),
            current_version=str(state.get("version") or ""),
            current_commit=str(state.get("commit") or ""),
            remote_version=remote_version,
            remote_commit=remote_commit,
            remote_notes=remote_notes,
            pending=bool(state.get("pending")),
        )
        remote = compared["remote"] if self._manifest is not None else "正在读取"
        conclusion = compared["conclusion"] if self._manifest is not None else "正在读取 GitHub 清单"
        self.version_detail.set(f"当前设备版本：{compared['current']}\nGitHub 最新版本：{remote}")
        self.version_badge.set(f"版本对比结论：{conclusion}")

    def append(self, text: str) -> None:
        self.log.insert(END, text + "\n")
        self.log.see(END)
        writer = getattr(self.app, "_write_log", None)
        if writer is not None:
            writer(text)

    def _drain_ui(self) -> None:
        if self._closed:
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
        if self._closed:
            return
        try:
            self.after(40, self._drain_ui)
        except tk.TclError:
            self._closed = True

    def _post(self, fn: Callable[[], None]) -> None:
        if not self._closed:
            self._ui_queue.put(fn)

    def _load_remote(self) -> None:
        try:
            manifest = fetch_manifest()
        except FirmwareUpdateError as exc:
            self._post(lambda message=str(exc): self._show_error(message))
            return
        self._post(lambda found=manifest: self.show_manifest(found))

    def _show_error(self, message: str) -> None:
        self._busy = False
        if hasattr(self.app, "_flashing"):
            self.app._flashing = False
        self.summary.set(message)
        self.append(message)
        self.ok_button.configure(state="disabled" if self._manifest is None else "normal")
        self.cancel_button.configure(state="normal")

    def confirm(self) -> None:
        if self._manifest is None or self._busy:
            return
        self._busy = True
        if hasattr(self.app, "_flashing"):
            self.app._flashing = True
        self.ok_button.configure(state="disabled")
        self.cancel_button.configure(state="disabled")
        self.app.stop_for_flash()
        self.append("已断开串口。")
        manifest = self._manifest
        threading.Thread(
            target=lambda: self._flash(manifest),
            name="gimbal-fw-flash",
            daemon=True,
        ).start()

    def _flash(self, manifest: ReleaseManifest) -> None:
        try:
            flash_release(self.port, manifest, on_line=lambda line: self._post(lambda text=line: self.append(text)))
        except FirmwareUpdateError as exc:
            self._post(lambda message=str(exc): self._show_error(message))
            return
        self._post(self._show_success)

    def _show_success(self) -> None:
        self._busy = False
        if hasattr(self.app, "_flashing"):
            self.app._flashing = False
        message = "升级成功。请等待 2–3 秒，再点「连接」。"
        self.summary.set(message)
        self.append(message)
        self.ok_button.configure(state="disabled")
        self.cancel_button.configure(state="normal")
        if hasattr(self.app, "conn_var"):
            self.app.conn_var.set(message)

    def close(self) -> None:
        if self._busy:
            return
        button = getattr(self.app, "firmware_button", None)
        if button is not None:
            button.configure(state="normal")
        self._closed = True
        self.destroy()
