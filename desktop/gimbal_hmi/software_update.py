"""检查 GitHub 上的桌面程序版本，并下载 GimbalHMI.exe。"""

from __future__ import annotations

import hashlib
import os
import queue
import subprocess
import sys
import tempfile
import threading
import tkinter as tk
import urllib.error
import urllib.request
import webbrowser
from dataclasses import dataclass
from pathlib import Path
from tkinter import filedialog
from typing import Callable

import ttkbootstrap as ttk
from ttkbootstrap.constants import BOTH, END, LEFT, RIGHT, X
from ttkbootstrap.widgets.scrolled import ScrolledText

from gimbal_hmi.firmware_update import FirmwareUpdateError, _certifi_context, commits_match
from gimbal_hmi.version import current_release, is_frozen

VERSION_URL = (
    "https://github.com/maowenniao/can_demo/releases/download/desktop-latest/desktop-version.json"
)
RELEASES_PAGE = "https://github.com/maowenniao/can_demo/releases/tag/desktop-latest"
EXE_NAME = "GimbalHMI.exe"


class AppUpdateError(FirmwareUpdateError):
    """软件更新中止。消息可以直接显示。"""


@dataclass(frozen=True)
class DesktopRelease:
    version: str
    commit: str
    published_at: str
    exe_name: str
    exe_url: str
    sha256: str
    notes: str


def version_key(text: str) -> tuple[int, ...] | None:
    parts = (text or "").strip().split(".")
    if not parts or any(not part.isdigit() for part in parts):
        return None
    return tuple(int(part) for part in parts)


def parse_desktop_release(raw: object) -> DesktopRelease:
    if not isinstance(raw, dict):
        raise AppUpdateError("软件版本清单不是 JSON 对象。")
    if "assets" in raw and "exe_url" not in raw:
        return _from_github_release(raw)
    try:
        version = str(raw["version"]).strip()
        commit = str(raw["commit"]).strip()
        exe_url = str(raw["exe_url"]).strip()
        digest = str(raw["sha256"]).strip().lower()
    except (KeyError, TypeError) as exc:
        raise AppUpdateError("软件版本清单缺少 version、commit、exe_url 或 sha256。") from exc
    if not version or not commit or not exe_url:
        raise AppUpdateError("软件版本清单缺少版本、提交号或下载地址。")
    if len(digest) != 64 or any(ch not in "0123456789abcdef" for ch in digest):
        raise AppUpdateError("软件版本清单里的 SHA256 无效。")
    exe_name = str(raw.get("exe_name") or EXE_NAME).strip() or EXE_NAME
    published = raw.get("published_at") or ""
    notes = raw.get("notes") or ""
    if not isinstance(published, str) or not isinstance(notes, str):
        raise AppUpdateError("发布时间或说明必须是字符串。")
    return DesktopRelease(version, commit, published.strip(), exe_name, exe_url, digest, notes.strip())


def _from_github_release(raw: dict) -> DesktopRelease:
    assets = raw.get("assets") or []
    exe_url = ""
    exe_name = EXE_NAME
    for asset in assets:
        if not isinstance(asset, dict):
            continue
        name = str(asset.get("name") or "")
        if name.lower() == EXE_NAME.lower():
            exe_url = str(asset.get("browser_download_url") or "")
            exe_name = name
            break
    if not exe_url:
        raise AppUpdateError("GitHub Release 里没有 GimbalHMI.exe。")
    tag = str(raw.get("tag_name") or raw.get("name") or "").strip()
    commit = str(raw.get("target_commitish") or tag or "unknown").strip()
    published = str(raw.get("published_at") or "")
    notes = str(raw.get("body") or "")
    digest = str(raw.get("sha256") or "").strip().lower()
    if not digest:
        raise AppUpdateError("GitHub Release 没有附带 SHA256，请改用 desktop-version.json。")
    if len(digest) != 64 or any(ch not in "0123456789abcdef" for ch in digest):
        raise AppUpdateError("软件版本清单里的 SHA256 无效。")
    return DesktopRelease(tag or "unknown", commit, published, exe_name, exe_url, digest, notes.strip())


def compare_desktop(current_version: str, current_commit: str, remote: DesktopRelease) -> dict:
    current = f"{current_version} ({current_commit})"
    remote_text = f"{remote.version} ({remote.commit})"
    if remote.published_at:
        remote_text += f"\n发布时间 {remote.published_at}"
    if remote.notes:
        remote_text += f"\n{remote.notes}"
    if commits_match(current_commit, remote.commit):
        return {
            "current": current,
            "remote": remote_text,
            "conclusion": "当前已是最新版本",
            "update_available": False,
        }
    current_key = version_key(current_version)
    remote_key = version_key(remote.version)
    if current_key and remote_key and remote_key < current_key:
        return {
            "current": current,
            "remote": remote_text,
            "conclusion": "本地版本比发布页新",
            "update_available": False,
        }
    return {
        "current": current,
        "remote": remote_text,
        "conclusion": "发现新版本",
        "update_available": True,
    }


def verify_sha256(data: bytes, expected: str) -> str:
    digest = hashlib.sha256(data).hexdigest()
    if digest.lower() != expected.strip().lower():
        raise AppUpdateError("下载的 GimbalHMI.exe 校验和不匹配，已丢弃。")
    return digest


def download_verified(
    url: str,
    dest: Path,
    expected_sha256: str,
    *,
    opener=urllib.request.urlopen,
    timeout: float = 120.0,
    on_progress: Callable[[int, int | None], None] | None = None,
) -> Path:
    request = urllib.request.Request(url, headers={"User-Agent": "gimbal-hmi"})
    context = _certifi_context()
    try:
        response = opener(request, timeout=timeout, context=context)
    except urllib.error.HTTPError as exc:
        raise AppUpdateError(f"GitHub 返回 {exc.code}，没有下到程序。") from exc
    except urllib.error.URLError as exc:
        raise AppUpdateError(f"连不上 GitHub（{exc}）。") from exc
    except TypeError:
        response = opener(request, timeout=timeout)
    total_header = None
    if hasattr(response, "headers") and response.headers is not None:
        length = response.headers.get("Content-Length")
        if length and str(length).isdigit():
            total_header = int(length)
    downloaded = 0
    body = response
    if hasattr(response, "__enter__"):
        body = response.__enter__()
    dest.parent.mkdir(parents=True, exist_ok=True)
    hasher = hashlib.sha256()
    fd, tmp_name = tempfile.mkstemp(prefix=dest.name + ".", suffix=".part", dir=str(dest.parent))
    try:
        with os.fdopen(fd, "wb") as tmp:
            while True:
                block = body.read(64 * 1024)
                if not block:
                    break
                hasher.update(block)
                tmp.write(block)
                downloaded += len(block)
                if on_progress:
                    on_progress(downloaded, total_header)
        digest = hasher.hexdigest()
        if digest.lower() != expected_sha256.strip().lower():
            raise AppUpdateError("下载的 GimbalHMI.exe 校验和不匹配，已丢弃。")
        os.replace(tmp_name, dest)
    except Exception:
        try:
            os.unlink(tmp_name)
        except OSError:
            pass
        raise
    finally:
        if hasattr(response, "__exit__"):
            response.__exit__(None, None, None)
    return dest


def windows_replace_script(*, pid: int, source: Path, destination: Path) -> str:
    """主程序退出后，用这个批处理替换正在运行的 exe 再启动。"""
    src = str(source)
    dest = str(destination)
    if '"' in src or '"' in dest:
        raise AppUpdateError("路径里不能有引号，无法自动替换。")
    lines = [
        "@echo off",
        "setlocal",
        f'set "PID={int(pid)}"',
        f'set "SRC={src}"',
        f'set "DEST={dest}"',
        ":wait",
        'tasklist /FI "PID eq %PID%" | find "%PID%" >nul',
        "if not errorlevel 1 (",
        "  ping 127.0.0.1 -n 2 >nul",
        "  goto wait",
        ")",
        'copy /Y "%SRC%" "%DEST%"',
        "if errorlevel 1 exit /b 1",
        'start "" "%DEST%"',
        'del /F /Q "%SRC%"',
        "exit /b 0",
    ]
    return "\r\n".join(lines) + "\r\n"


def write_windows_updater(source: Path, destination: Path) -> Path:
    script = windows_replace_script(pid=os.getpid(), source=source, destination=destination)
    directory = Path(tempfile.gettempdir())
    path = directory / "gimbal-hmi-update.bat"
    path.write_text(script, encoding="utf-8", newline="")
    return path


def launch_windows_updater(source: Path, destination: Path) -> Path:
    if sys.platform != "win32":
        raise AppUpdateError("只有 Windows 上的安装包可以自动替换并重启。")
    bat = write_windows_updater(source, destination)
    flags = getattr(subprocess, "DETACHED_PROCESS", 0) | getattr(subprocess, "CREATE_NO_WINDOW", 0)
    subprocess.Popen(["cmd.exe", "/c", str(bat)], close_fds=True, creationflags=flags)
    return bat


def open_folder(path: Path) -> None:
    folder = path if path.is_dir() else path.parent
    if sys.platform == "win32":
        os.startfile(folder)  # type: ignore[attr-defined]
        return
    if sys.platform == "darwin":
        subprocess.Popen(["open", str(folder)])
        return
    subprocess.Popen(["xdg-open", str(folder)])


def can_replace_running_exe() -> bool:
    return is_frozen() and sys.platform == "win32"


class SoftwareUpdateDialog(ttk.Toplevel):
    def __init__(self, app, *, autoload: bool = True) -> None:
        super().__init__(app)
        self.app = app
        self.title("软件更新")
        self.resizable(False, False)
        self.transient(app)
        self._release: DesktopRelease | None = None
        self._busy = False
        self._closed = False
        self._ui_queue: queue.Queue = queue.Queue()
        version, commit = current_release()
        self._current_version = version
        self._current_commit = commit
        self.summary = tk.StringVar(value="正在读取 GitHub 上的桌面程序版本…")
        self.detail = tk.StringVar(value=f"当前 {version} ({commit})")
        self.progress = tk.DoubleVar(value=0)
        frame = ttk.Frame(self, padding=16)
        frame.pack(fill=BOTH, expand=True)
        panel = tk.Frame(frame, bg="#1b2430", padx=10, pady=8)
        panel.pack(fill=X, pady=(0, 8))
        tk.Label(
            panel,
            text="软件版本",
            bg="#1b2430",
            fg="#f4f8ff",
            font=(self.app.font[0], 12, "bold"),
            anchor="w",
        ).pack(fill=X)
        tk.Label(
            panel,
            textvariable=self.detail,
            bg="#1b2430",
            fg="#d5e4f7",
            justify="left",
            anchor="w",
            wraplength=520,
        ).pack(fill=X, pady=(4, 0))
        ttk.Label(frame, textvariable=self.summary, wraplength=520, justify="left").pack(anchor="w")
        self.bar = ttk.Progressbar(frame, maximum=100, variable=self.progress)
        self.bar.pack(fill=X, pady=(8, 0))
        self.log = ScrolledText(frame, height=8, width=72, autohide=True)
        self.log.pack(fill=BOTH, expand=True, pady=(8, 0))
        row = ttk.Frame(frame)
        row.pack(fill=X, pady=(12, 0))
        ttk.Button(row, text="关闭", command=self.destroy).pack(side=RIGHT)
        ttk.Button(row, text="打开发布页", command=self.open_releases).pack(side=RIGHT, padx=(0, 8))
        self.replace_button = ttk.Button(row, text="下载并重启", command=self.replace_running, state="disabled")
        if can_replace_running_exe():
            self.replace_button.pack(side=RIGHT, padx=(0, 8))
        self.save_button = ttk.Button(row, text="下载到文件夹", command=self.save_copy, state="disabled")
        self.save_button.pack(side=RIGHT, padx=(0, 8))
        ttk.Button(row, text="检查更新", command=self.refresh).pack(side=LEFT)
        self.protocol("WM_DELETE_WINDOW", self.destroy)
        self.update_idletasks()
        self.geometry(f"+{app.winfo_rootx() + 80}+{app.winfo_rooty() + 80}")
        self.after(40, self._drain_ui)
        if autoload:
            self.refresh()
        from gimbal_hmi.theme import polish_buttons

        polish_buttons(self)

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

    def destroy(self) -> None:
        self._closed = True
        super().destroy()

    def open_releases(self) -> None:
        webbrowser.open(RELEASES_PAGE)

    def refresh(self) -> None:
        if self._busy:
            return
        self._busy = True
        self.summary.set("正在读取版本清单…")
        threading.Thread(target=self._load, name="gimbal-app-update", daemon=True).start()

    def _load(self) -> None:
        try:
            request = urllib.request.Request(VERSION_URL, headers={"User-Agent": "gimbal-hmi"})
            context = _certifi_context()
            try:
                with urllib.request.urlopen(request, timeout=20, context=context) as response:
                    raw = response.read()
            except TypeError:
                with urllib.request.urlopen(request, timeout=20) as response:
                    raw = response.read()
            import json

            release = parse_desktop_release(json.loads(raw.decode("utf-8")))
            compared = compare_desktop(self._current_version, self._current_commit, release)
        except (OSError, ValueError, AppUpdateError, FirmwareUpdateError) as exc:
            self._post(lambda message=str(exc): self._show_error(message))
            return
        self._post(lambda item=release, view=compared: self._show_release(item, view))

    def _show_error(self, message: str) -> None:
        self._busy = False
        self.summary.set(message)
        self._write(message)

    def _show_release(self, release: DesktopRelease, compared: dict) -> None:
        self._busy = False
        self._release = release
        self.detail.set(f"当前 {compared['current']}\n最新 {compared['remote']}")
        self.summary.set(compared["conclusion"])
        self.save_button.configure(state="normal")
        if can_replace_running_exe():
            self.replace_button.configure(state="normal")
        self._write(compared["conclusion"])

    def save_copy(self) -> None:
        if self._release is None or self._busy:
            return
        folder = filedialog.askdirectory(parent=self, title="保存 GimbalHMI.exe")
        if not folder:
            return
        dest = Path(folder) / self._release.exe_name
        self._start_download(dest, restart=False)

    def replace_running(self) -> None:
        if self._release is None or self._busy or not can_replace_running_exe():
            return
        dest = Path(sys.executable).with_name("GimbalHMI.update.exe")
        self._start_download(dest, restart=True)

    def _start_download(self, dest: Path, *, restart: bool) -> None:
        release = self._release
        if release is None:
            return
        self._busy = True
        self.progress.set(0)
        self.save_button.configure(state="disabled")
        self.replace_button.configure(state="disabled")
        threading.Thread(
            target=self._download,
            args=(release, dest, restart),
            name="gimbal-app-download",
            daemon=True,
        ).start()

    def _download(self, release: DesktopRelease, dest: Path, restart: bool) -> None:
        def on_progress(done: int, total: int | None) -> None:
            if total:
                percent = min(100.0, done * 100.0 / total)
            else:
                percent = 0
            self._post(lambda value=percent: self.progress.set(value))

        try:
            download_verified(release.exe_url, dest, release.sha256, on_progress=on_progress)
        except (OSError, AppUpdateError, FirmwareUpdateError) as exc:
            self._post(lambda message=str(exc): self._show_error(message))
            return
        self._post(lambda: self._download_done(dest, restart))

    def _download_done(self, dest: Path, restart: bool) -> None:
        self._busy = False
        self.progress.set(100)
        self.save_button.configure(state="normal")
        if can_replace_running_exe():
            self.replace_button.configure(state="normal")
        self.summary.set(f"已保存到 {dest}")
        self._write(f"校验通过，已保存到 {dest}")
        if restart:
            try:
                launch_windows_updater(dest, Path(sys.executable))
            except AppUpdateError as exc:
                self._show_error(str(exc))
                return
            self._write("即将退出并替换当前程序。")
            self.app.destroy()
            return
        try:
            open_folder(dest)
        except OSError as exc:
            self._write(f"文件已保存，但没有打开文件夹：{exc}")

    def _write(self, text: str) -> None:
        self.log.insert(END, text + "\n")
        self.log.see(END)
