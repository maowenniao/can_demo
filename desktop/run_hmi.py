"""PyInstaller 入口。

冻结成 GimbalHMI.exe 之后，sys.executable 就是这个程序本身。
烧录必须走 --esptool-child，不能再执行 `sys.executable -m esptool`，否则会把主界面再拉起来。
"""

from __future__ import annotations

import os
import sys

ESPTOOL_CHILD = "--esptool-child"
SMOKE_TEST = "--smoke-test"


def dispatch(argv: list[str]) -> str:
    if len(argv) > 1 and argv[1] == ESPTOOL_CHILD:
        return "esptool"
    if len(argv) > 1 and argv[1] == SMOKE_TEST:
        return "smoke"
    return "gui"


def ensure_child_stdio() -> None:
    """窗口程序被父进程接上管道时，补上被引导器留空的标准输出。"""
    if sys.stdout is None:
        try:
            sys.stdout = open(1, "w", encoding="utf-8", errors="replace", closefd=False)
        except OSError:
            sys.stdout = open(os.devnull, "w", encoding="utf-8", errors="replace")
    if sys.stderr is None:
        sys.stderr = sys.stdout


def run_esptool_child(argv: list[str]) -> None:
    ensure_child_stdio()
    sys.argv = ["esptool", *argv[2:]]
    try:
        from esptool.__main__ import main as esptool_main
    except ImportError:
        import esptool

        esptool_main = esptool.main
    esptool_main()


def _smoke_log_path() -> str:
    if getattr(sys, "frozen", False):
        return os.path.join(os.path.dirname(sys.executable), "GimbalHMI-smoke.log")
    return os.path.join(os.getcwd(), "GimbalHMI-smoke.log")


def run_smoke_test() -> int:
    """拉起主窗口并刷新一次。成功返回 0，异常时写出完整堆栈并返回 1。"""
    ensure_child_stdio()
    log_path = _smoke_log_path()
    try:
        from gimbal_hmi.app import GimbalApp

        app = GimbalApp()
        try:
            app.update_idletasks()
            app.update()
            if not app.winfo_exists():
                raise RuntimeError("主窗口没有完成初始化")
            if not getattr(app, "cards", None):
                raise RuntimeError("主窗口没有创建平台卡片")
        finally:
            app.destroy()
    except Exception:
        import traceback

        text = traceback.format_exc()
        try:
            sys.stderr.write(text)
            sys.stderr.flush()
        except Exception:
            pass
        try:
            with open(log_path, "w", encoding="utf-8") as handle:
                handle.write(text)
        except OSError:
            pass
        return 1
    try:
        if os.path.exists(log_path):
            os.remove(log_path)
    except OSError:
        pass
    return 0


def main() -> None:
    mode = dispatch(sys.argv)
    if mode == "esptool":
        run_esptool_child(sys.argv)
        return
    if mode == "smoke":
        raise SystemExit(run_smoke_test())
    from gimbal_hmi.app import main as app_main

    app_main()


if __name__ == "__main__":
    main()
