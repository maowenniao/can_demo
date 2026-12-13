from pathlib import Path

from gimbal_hmi.app import GimbalApp
from gimbal_hmi.theme import choose_mono_font, choose_ui_font, contrast_ratio


def test_windows_prefers_microsoft_yahei_ui_over_songti():
    families = {"SimSun", "Microsoft YaHei", "Microsoft YaHei UI", "Arial"}
    assert choose_ui_font(families) == "Microsoft YaHei UI"


def test_windows_uses_microsoft_yahei_when_ui_face_is_absent():
    families = {"SimSun", "Microsoft YaHei", "Segoe UI"}
    assert choose_ui_font(families) == "Microsoft YaHei"


def test_macos_uses_pingfang_when_yahei_is_absent():
    families = {"Helvetica", "PingFang SC", "Songti SC"}
    assert choose_ui_font(families) == "PingFang SC"


def test_linux_falls_through_cjk_sans_then_default():
    assert choose_ui_font({"DejaVu Sans", "Noto Sans CJK SC"}) == "Noto Sans CJK SC"
    assert choose_ui_font({"DejaVu Sans", "WenQuanYi Micro Hei"}) == "WenQuanYi Micro Hei"
    assert choose_ui_font({"SimSun", "Arial"}) == "TkDefaultFont"
    assert choose_ui_font(set()) == "TkDefaultFont"


def test_requirements_keep_ttkbootstrap_on_v1():
    text = Path("requirements.txt").read_text(encoding="utf-8")
    assert "ttkbootstrap>=1.10,<2" in text


def _button_colors(widget) -> tuple[str, str]:
    try:
        style_name = str(widget.cget("style"))
    except Exception:
        style_name = ""
    if style_name.endswith("TButton"):
        import ttkbootstrap as ttk

        style = ttk.Style()
        state = ("disabled",) if str(widget.cget("state")) == "disabled" else ()
        return (
            style.lookup(style_name, "foreground", state) or "",
            style.lookup(style_name, "background", state) or "",
        )
    return str(widget.cget("fg")), str(widget.cget("bg"))


def test_enabled_buttons_stay_readable_on_dark_themes():
    app = GimbalApp()
    try:
        found = {}

        def walk(widget) -> None:
            try:
                found.setdefault(str(widget.cget("text")), widget)
            except Exception:
                pass
            for child in widget.winfo_children():
                walk(child)

        walk(app)
        for name in ("由间隙算角度", "由角度算间隙", "设置零位", "断开", "校准", "连接", "急停"):
            button = found[name]
            assert str(button.cget("state")) == "normal"
            foreground, background = _button_colors(button)
            ratio = contrast_ratio(foreground, background)
            assert ratio is not None and ratio >= 4.5, name
        gap = found["由间隙算角度"]
        enabled = _button_colors(gap)
        app.cards[0].set_locked(True)
        assert str(gap.cget("state")) == "disabled"
        assert _button_colors(gap) != enabled
        disabled_ratio = contrast_ratio(*_button_colors(gap))
        assert disabled_ratio is not None and disabled_ratio >= 3
    finally:
        app.destroy()


def test_mono_prefers_consolas_then_cascadia_then_ui_font():
    ui = "Microsoft YaHei UI"
    assert choose_mono_font({"Consolas", "Cascadia Mono", ui}, ui) == "Consolas"
    assert choose_mono_font({"Cascadia Mono", ui}, ui) == "Cascadia Mono"
    assert choose_mono_font({"PingFang SC"}, "PingFang SC") == "PingFang SC"
