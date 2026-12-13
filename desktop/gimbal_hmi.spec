# -*- mode: python ; coding: utf-8 -*-
# 界面是 tkinter + ttkbootstrap，不是 PySide6。排除 Qt 和测试包，避免把安装包撑大。

from PyInstaller.utils.hooks import collect_data_files, collect_submodules

datas = []
hidden = ["gimbal_hmi._build_info"]
for package in ("ttkbootstrap", "serial", "certifi", "esptool"):
    datas += collect_data_files(package)
    hidden += collect_submodules(package)

a = Analysis(
    ["run_hmi.py"],
    pathex=[],
    binaries=[],
    datas=datas,
    hiddenimports=hidden,
    hookspath=[],
    hooksconfig={},
    runtime_hooks=[],
    excludes=["pytest", "PySide6", "PyQt5", "PyQt6", "numpy", "matplotlib", "PIL", "pandas"],
    noarchive=False,
)
pyz = PYZ(a.pure)
exe = EXE(
    pyz,
    a.scripts,
    a.binaries,
    a.datas,
    [],
    name="GimbalHMI",
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=False,
    console=False,
    disable_windowed_traceback=False,
    argv_emulation=False,
)
