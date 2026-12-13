"""PyInstaller 入口。

冻结成 GimbalHMI.exe 之后，sys.executable 就是这个程序本身。
烧录必须走 --esptool-child，不能再执行 `sys.executable -m esptool`，否则会把主界面再拉起来。
"""

from __future__ import annotations

import os
import sys

ESPTOOL_CHILD = "--esptool-child"


def dispatch(argv: list[str]) -> str:
    if len(argv) > 1 and argv[1] == ESPTOOL_CHILD:
        return "esptool"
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


def main() -> None:
    if dispatch(sys.argv) == "esptool":
        run_esptool_child(sys.argv)
        return
    from gimbal_hmi.app import main as app_main

    app_main()


if __name__ == "__main__":
    main()
