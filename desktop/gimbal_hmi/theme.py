"""界面字体。Windows 优先微软雅黑，其它系统再按中文无衬线回退。"""

from __future__ import annotations

import tkinter as tk
import tkinter.font as tkfont

UI_FONT_CANDIDATES = (
    "Microsoft YaHei UI",
    "Microsoft YaHei",
    "PingFang SC",
    "Noto Sans CJK SC",
    "WenQuanYi Micro Hei",
)
MONO_FONT_CANDIDATES = (
    "Consolas",
    "Cascadia Mono",
)
NAMED_UI_FONTS = (
    "TkDefaultFont",
    "TkTextFont",
    "TkHeadingFont",
    "TkMenuFont",
    "TkCaptionFont",
    "TkSmallCaptionFont",
    "TkIconFont",
    "TkTooltipFont",
)
TTK_FONT_STYLES = (
    ".",
    "TLabel",
    "TButton",
    "TEntry",
    "TCheckbutton",
    "TRadiobutton",
    "TLabelframe.Label",
    "TNotebook.Tab",
    "TCombobox",
    "TSpinbox",
    "TMenubutton",
)
UI_FONT_FALLBACK = "TkDefaultFont"


def font_families(root: tk.Misc | None = None) -> set[str]:
    """读取系统字体族。无头或字体服务不可用时返回空集，不抛错。"""
    try:
        if root is None:
            return set()
        return set(tkfont.families(root))
    except tk.TclError:
        return set()


def choose_family(families: set[str] | None, candidates: tuple[str, ...]) -> str | None:
    available = families or set()
    for name in candidates:
        if name in available:
            return name
    return None


def choose_ui_font(families: set[str] | None) -> str:
    return choose_family(families, UI_FONT_CANDIDATES) or UI_FONT_FALLBACK


def choose_mono_font(families: set[str] | None, ui_family: str) -> str:
    """日志和脚本优先等宽。没有 Consolas / Cascadia Mono 时用界面字体，避免中文掉回宋体。"""
    return choose_family(families, MONO_FONT_CANDIDATES) or ui_family


def drop_tk_roots() -> None:
    """测试会反复创建根窗口。Windows 上旧解释器没清掉时，下一次会读不到 init.tcl。"""
    import gc

    root = getattr(tk, "_default_root", None)
    if root is not None:
        try:
            root.destroy()
        except tk.TclError:
            pass
    try:
        tk._default_root = None
    except (AttributeError, tk.TclError):
        pass
    try:
        from ttkbootstrap.style import Style

        Style.instance = None
    except Exception:
        pass
    gc.collect()


def ensure_tcl_msgcat() -> None:
    """ttkbootstrap 1.20 起会写 Tcl msgcat。Windows 的 Tcl 默认没加载这个包。"""
    try:
        from ttkbootstrap.localization.msgcat import MessageCatalog
    except ImportError:
        return
    if getattr(MessageCatalog, "_gimbal_msgcat_ready", False):
        return
    original = MessageCatalog.set_many

    def set_many(locale: str, *args: str):
        root = tk._default_root
        if root is not None:
            try:
                root.tk.eval("package require msgcat")
            except tk.TclError:
                pass
        return original(locale, *args)

    MessageCatalog.set_many = staticmethod(set_many)
    MessageCatalog._gimbal_msgcat_ready = True


def apply_ui_fonts(root: tk.Misc) -> tuple[str, str]:
    """把命名字体和 ttk 样式切到选中的界面字体。返回 (界面字体, 等宽字体)。"""
    families = font_families(root)
    ui_family = choose_ui_font(families)
    mono_family = choose_mono_font(families, ui_family)
    if ui_family != UI_FONT_FALLBACK:
        for name in NAMED_UI_FONTS:
            try:
                tkfont.nametofont(name).configure(family=ui_family)
            except tk.TclError:
                continue
    try:
        style = ttk_style()
        ui_font = (ui_family, 10)
        for name in TTK_FONT_STYLES:
            style.configure(name, font=ui_font)
    except tk.TclError:
        pass
    try:
        root.option_add("*Font", (ui_family, 10))
    except tk.TclError:
        pass
    return ui_family, mono_family


def ttk_style():
    from ttkbootstrap.style import Style

    return Style()
