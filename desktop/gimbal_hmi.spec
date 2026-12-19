# -*- mode: python ; coding: utf-8 -*-
# 界面是 tkinter + ttkbootstrap，不是 PySide6。排除 Qt 和测试包，避免把安装包撑大。

from PyInstaller.utils.hooks import collect_data_files, collect_dynamic_libs, collect_submodules

# ttkbootstrap 必须是 1.x。2.x 的 localization 在 Windows 上会调用未加载的 msgcat。
# ttkbootstrap 1.x 的 style.py 在导入时就会用到 PIL（Image、ImageTk 和二进制扩展）。
# 不能把 PIL 放进 excludes，否则冻结后的程序一启动就缺模块。
# collect_data_files 会带上 1.x 的主题等数据文件；Python 子模块由 collect_submodules 收集。
datas = []
binaries = []
hidden = ["gimbal_hmi._build_info", "PIL", "PIL.Image", "PIL.ImageTk", "PIL._imaging", "PIL._imagingtk"]
for package in ("ttkbootstrap", "serial", "certifi", "esptool", "PIL"):
    datas += collect_data_files(package)
    hidden += collect_submodules(package)
binaries += collect_dynamic_libs("PIL")

a = Analysis(
    ["run_hmi.py"],
    pathex=[],
    binaries=binaries,
    datas=datas,
    hiddenimports=hidden,
    hookspath=[],
    hooksconfig={},
    runtime_hooks=[],
    excludes=["pytest", "PySide6", "PyQt5", "PyQt6", "numpy", "matplotlib", "pandas"],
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
