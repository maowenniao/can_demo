import hashlib
import json
from pathlib import Path

import pytest

from gimbal_hmi.config_store import config_path
from gimbal_hmi.firmware_update import build_esptool_argv, parse_manifest
from gimbal_hmi.software_update import (
    AppUpdateError,
    compare_desktop,
    download_verified,
    parse_desktop_release,
    verify_sha256,
    windows_replace_script,
)
from gimbal_hmi.version import current_release
from run_hmi import ESPTOOL_CHILD, SMOKE_TEST, dispatch, run_smoke_test


def _manifest_payload(blobs: dict[str, bytes]) -> dict:
    files = []
    offsets = {"bootloader.bin": "0x0", "partitions.bin": "0x8000", "firmware.bin": "0x10000"}
    for name, data in blobs.items():
        files.append(
            {
                "name": name,
                "offset": offsets[name],
                "size": len(data),
                "sha256": hashlib.sha256(data).hexdigest(),
            }
        )
    return {
        "firmware_commit": "abc1234",
        "chip": "esp32s3",
        "baud": 460800,
        "flash_mode": "dio",
        "flash_freq": "80m",
        "flash_size": "16MB",
        "files": files,
    }


def test_dev_build_uses_git_sha_and_packaged_values_win(monkeypatch):
    import gimbal_hmi._build_info as info

    monkeypatch.setattr(info, "VERSION", "dev")
    monkeypatch.setattr(info, "COMMIT", "dev")
    monkeypatch.setattr("gimbal_hmi.version.git_short_sha", lambda: "abc1234")
    assert current_release() == ("dev", "abc1234")
    monkeypatch.setattr(info, "VERSION", "2026.12.13.4")
    monkeypatch.setattr(info, "COMMIT", "deadbee")
    assert current_release() == ("2026.12.13.4", "deadbee")


def test_desktop_version_json_parses_and_compares():
    raw = {
        "version": "2026.12.13.8",
        "commit": "cafebabe",
        "published_at": "2026-12-13T00:00:00Z",
        "exe_name": "GimbalHMI.exe",
        "exe_url": "https://example.com/GimbalHMI.exe",
        "sha256": "ab" * 32,
        "notes": "测试包",
    }
    release = parse_desktop_release(raw)
    same = compare_desktop("2026.12.13.1", "cafebabe", release)
    assert same["conclusion"] == "当前已是最新版本"
    assert same["update_available"] is False
    newer = compare_desktop("2026.12.13.1", "oldold1", release)
    assert newer["conclusion"] == "发现新版本"
    assert newer["update_available"] is True
    assert "发布时间" in newer["remote"]


def test_sha256_rejects_a_bad_download(tmp_path):
    good = b"gimbal-exe"
    digest = hashlib.sha256(good).hexdigest()
    assert verify_sha256(good, digest) == digest
    with pytest.raises(AppUpdateError, match="校验和"):
        verify_sha256(b"tampered", digest)

    class Response:
        headers = {"Content-Length": str(len(good))}

        def read(self, _size):
            if not hasattr(self, "_sent"):
                self._sent = True
                return good
            return b""

        def __enter__(self):
            return self

        def __exit__(self, *_args):
            return False

    def opener(request, timeout=None, context=None):
        return Response()

    dest = tmp_path / "GimbalHMI.exe"
    download_verified("https://example.com/GimbalHMI.exe", dest, digest, opener=opener)
    assert dest.read_bytes() == good
    with pytest.raises(AppUpdateError, match="校验和"):
        download_verified("https://example.com/GimbalHMI.exe", dest, "00" * 32, opener=opener)


def test_windows_replace_script_waits_for_the_old_process():
    script = windows_replace_script(
        pid=4321,
        source=Path(r"C:\Temp\GimbalHMI.update.exe"),
        destination=Path(r"C:\Apps\GimbalHMI.exe"),
    )
    assert 'set "PID=4321"' in script
    assert r"C:\Temp\GimbalHMI.update.exe" in script
    assert r"C:\Apps\GimbalHMI.exe" in script
    assert "copy /Y" in script
    assert 'start "" "%DEST%"' in script
    assert "-m esptool" not in script
    assert script.endswith("\r\n")


def test_frozen_esptool_uses_child_flag_instead_of_relaunching_the_gui(monkeypatch, tmp_path):
    blobs = {"bootloader.bin": b"boot", "partitions.bin": b"part", "firmware.bin": b"firm"}
    manifest = parse_manifest(_manifest_payload(blobs))
    paths = {name: tmp_path / name for name in blobs}
    monkeypatch.setattr("gimbal_hmi.firmware_update.is_frozen", lambda: True)
    monkeypatch.setattr("gimbal_hmi.firmware_update.sys.executable", r"C:\Apps\GimbalHMI.exe")
    argv = build_esptool_argv("COM5", manifest, paths)
    assert argv[0] == r"C:\Apps\GimbalHMI.exe"
    assert argv[1] == ESPTOOL_CHILD
    assert "-m" not in argv[:4]
    assert argv[2] == "--chip"
    assert dispatch(["GimbalHMI.exe", ESPTOOL_CHILD, "--chip", "esp32s3"]) == "esptool"
    assert dispatch(["GimbalHMI.exe", SMOKE_TEST]) == "smoke"
    assert dispatch(["GimbalHMI.exe"]) == "gui"


def test_packaging_keeps_pillow_for_ttkbootstrap():
    spec = Path("gimbal_hmi.spec").read_text(encoding="utf-8")
    assert '"PIL"' not in spec.split("excludes=", 1)[1]
    assert "collect_dynamic_libs(\"PIL\")" in spec
    assert "pillow>=10.0" in Path("requirements.txt").read_text(encoding="utf-8")


def test_smoke_test_opens_the_main_window_and_exits_cleanly():
    assert run_smoke_test() == 0


def test_config_path_ignores_pyinstaller_temp_dir(monkeypatch, tmp_path):
    monkeypatch.delenv("GIMBAL_CONFIG_PATH", raising=False)
    monkeypatch.setattr("gimbal_hmi.config_store.Path.home", lambda: tmp_path)
    monkeypatch.setattr("gimbal_hmi.version.is_frozen", lambda: True, raising=False)
    monkeypatch.setattr("sys._MEIPASS", str(tmp_path / "_MEI99999"), raising=False)
    path = config_path()
    assert path == tmp_path / ".config" / "dual-axis-gimbal" / "hmi.json"
    assert "_MEI" not in str(path)


def test_software_update_button_is_on_the_main_window():
    from gimbal_hmi.app import GimbalApp

    app = GimbalApp()
    try:
        texts = []

        def walk(widget):
            try:
                texts.append(str(widget.cget("text")))
            except Exception:
                pass
            for child in widget.winfo_children():
                walk(child)

        walk(app)
        assert "软件更新" in texts
    finally:
        app.destroy()


def test_release_json_round_trip(tmp_path):
    payload = {
        "version": "2026.12.13.2",
        "commit": "abc1234",
        "published_at": "2026-12-13T01:02:03Z",
        "exe_name": "GimbalHMI.exe",
        "exe_url": "https://github.com/maowenniao/can_demo/releases/download/desktop-latest/GimbalHMI.exe",
        "sha256": "cd" * 32,
        "notes": "说明",
    }
    path = tmp_path / "desktop-version.json"
    path.write_text(json.dumps(payload), encoding="utf-8")
    assert parse_desktop_release(json.loads(path.read_text(encoding="utf-8"))).commit == "abc1234"
