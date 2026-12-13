from pathlib import Path

from gimbal_hmi.theme import choose_mono_font, choose_ui_font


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


def test_mono_prefers_consolas_then_cascadia_then_ui_font():
    ui = "Microsoft YaHei UI"
    assert choose_mono_font({"Consolas", "Cascadia Mono", ui}, ui) == "Consolas"
    assert choose_mono_font({"Cascadia Mono", ui}, ui) == "Cascadia Mono"
    assert choose_mono_font({"PingFang SC"}, "PingFang SC") == "PingFang SC"
