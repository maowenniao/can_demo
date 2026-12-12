import hashlib
import io
import json
import ssl
import subprocess
import urllib.error
from pathlib import Path

import pytest

from gimbal_hmi.firmware_update import (
    FirmwareUpdateError,
    build_esptool_argv,
    download_verified,
    esptool_install_hint,
    fetch_manifest,
    flash_release,
    parse_manifest,
    probe_esptool,
    run_esptool,
)

ROOT = Path(__file__).resolve().parents[2]
RELEASE = ROOT / "firmware" / "release"


def _manifest_payload(blobs: dict[str, bytes]) -> dict:
    return {
        "firmware_commit": "88f408c",
        "chip": "esp32s3",
        "baud": 460800,
        "flash_mode": "dio",
        "flash_freq": "80m",
        "flash_size": "16MB",
        "files": [
            {
                "name": name,
                "offset": offset,
                "size": len(blobs[name]),
                "sha256": hashlib.sha256(blobs[name]).hexdigest(),
            }
            for name, offset in (
                ("bootloader.bin", "0x0"),
                ("partitions.bin", "0x8000"),
                ("firmware.bin", "0x10000"),
            )
        ],
    }


def _opener(blobs: dict[str, bytes]):
    class Response:
        def __init__(self, data: bytes) -> None:
            self._data = data

        def read(self) -> bytes:
            return self._data

        def __enter__(self):
            return self

        def __exit__(self, *_args) -> bool:
            return False

    def opener(request, timeout):
        name = request.full_url.rsplit("/", 1)[-1]
        if name not in blobs:
            raise urllib.error.URLError("offline")
        return Response(blobs[name])

    return opener


def test_release_manifest_matches_bins():
    raw = json.loads((RELEASE / "manifest.json").read_text(encoding="utf-8"))
    manifest = parse_manifest(raw)
    assert manifest.firmware_commit
    assert manifest.chip == "esp32s3"
    assert manifest.baud == 460800
    assert (manifest.flash_mode, manifest.flash_freq, manifest.flash_size) == ("dio", "80m", "16MB")
    assert [item.offset_text for item in manifest.files] == ["0x0", "0x8000", "0x10000"]
    for item in manifest.files:
        data = (RELEASE / item.name).read_bytes()
        assert len(data) == item.size
        assert hashlib.sha256(data).hexdigest() == item.sha256


def test_manifest_rejects_bad_layout_and_network():
    raw = _manifest_payload({"bootloader.bin": b"boot", "partitions.bin": b"part", "firmware.bin": b"firm"})
    raw["files"][2]["offset"] = "0x20000"
    with pytest.raises(FirmwareUpdateError, match="firmware.bin"):
        parse_manifest(raw)
    def offline(_request, timeout=None):
        raise urllib.error.URLError("offline")

    with pytest.raises(FirmwareUpdateError, match="连不上 GitHub"):
        fetch_manifest(opener=offline)


def _ssl_failure(_request, timeout=None):
    raise urllib.error.URLError(ssl.SSLCertVerificationError(1, "unable to get local issuer certificate"))


class _Bytes:
    def __init__(self, data: bytes) -> None:
        self._data = data

    def read(self) -> bytes:
        return self._data

    def __enter__(self):
        return self

    def __exit__(self, *_args) -> bool:
        return False


def test_ssl_error_falls_back_to_certifi_context(monkeypatch):
    payload = _manifest_payload({"bootloader.bin": b"boot", "partitions.bin": b"part", "firmware.bin": b"firm"})
    body = json.dumps(payload).encode()
    sentinel = object()
    seen = {}

    def urlopen(request, timeout=None, context=None, data=None):
        seen["context"] = context
        seen["url"] = request.full_url
        return _Bytes(body)

    monkeypatch.setattr("gimbal_hmi.firmware_update._certifi_context", lambda: sentinel)
    monkeypatch.setattr("gimbal_hmi.firmware_update.urllib.request.urlopen", urlopen)
    manifest = fetch_manifest(opener=_ssl_failure)
    assert seen["context"] is sentinel
    assert seen["url"].endswith("manifest.json")
    assert manifest.firmware_commit == "88f408c"


def test_ssl_error_falls_back_to_curl_without_certifi(monkeypatch, tmp_path):
    blobs = {"bootloader.bin": b"boot", "partitions.bin": b"part", "firmware.bin": b"firm"}
    manifest = parse_manifest(_manifest_payload(blobs))
    monkeypatch.setattr("gimbal_hmi.firmware_update._certifi_context", lambda: None)
    monkeypatch.setattr("gimbal_hmi.firmware_update.shutil.which", lambda name: "/usr/bin/curl" if name == "curl" else None)

    def run(argv, capture_output=True, check=False, timeout=None):
        assert argv[0] == "/usr/bin/curl"
        assert argv[1:4] == ["-fsSL", "--connect-timeout", "15"]
        assert "--max-time" in argv
        assert "-k" not in argv
        name = argv[-1].rsplit("/", 1)[-1]
        return subprocess.CompletedProcess(argv, 0, stdout=blobs[name], stderr=b"")

    monkeypatch.setattr("gimbal_hmi.firmware_update.subprocess.run", run)
    paths = download_verified(manifest, tmp_path, opener=_ssl_failure)
    assert paths["firmware.bin"].read_bytes() == b"firm"
    assert paths["bootloader.bin"].read_bytes() == b"boot"


def test_ssl_error_uses_curl_when_certifi_context_still_fails(monkeypatch):
    payload = _manifest_payload({"bootloader.bin": b"boot", "partitions.bin": b"part", "firmware.bin": b"firm"})
    monkeypatch.setattr("gimbal_hmi.firmware_update._certifi_context", lambda: object())

    def urlopen(request, timeout=None, context=None, data=None):
        assert context is not None
        raise urllib.error.URLError(ssl.SSLCertVerificationError(1, "unable to get local issuer certificate"))

    monkeypatch.setattr("gimbal_hmi.firmware_update.urllib.request.urlopen", urlopen)
    monkeypatch.setattr("gimbal_hmi.firmware_update.shutil.which", lambda name: "/usr/bin/curl" if name == "curl" else None)

    def run(argv, capture_output=True, check=False, timeout=None):
        assert "-k" not in argv
        return subprocess.CompletedProcess(argv, 0, stdout=json.dumps(payload).encode(), stderr=b"")

    monkeypatch.setattr("gimbal_hmi.firmware_update.subprocess.run", run)
    manifest = fetch_manifest(opener=_ssl_failure)
    assert manifest.firmware_commit == "88f408c"


def test_ssl_error_explains_when_curl_is_missing_or_fails(monkeypatch):
    monkeypatch.setattr("gimbal_hmi.firmware_update._certifi_context", lambda: None)
    monkeypatch.setattr("gimbal_hmi.firmware_update.shutil.which", lambda _name: None)
    with pytest.raises(FirmwareUpdateError, match="pip install certifi") as missing:
        fetch_manifest(opener=_ssl_failure)
    assert "Install Certificates.command" in str(missing.value)

    monkeypatch.setattr("gimbal_hmi.firmware_update.shutil.which", lambda name: "/usr/bin/curl" if name == "curl" else None)

    def run(argv, capture_output=True, check=False, timeout=None):
        return subprocess.CompletedProcess(argv, 60, stdout=b"", stderr=b"SSL certificate problem")

    monkeypatch.setattr("gimbal_hmi.firmware_update.subprocess.run", run)
    with pytest.raises(FirmwareUpdateError, match="SSL certificate problem") as failed:
        fetch_manifest(opener=_ssl_failure)
    assert "pip install certifi" in str(failed.value)
    assert "Install Certificates.command" in str(failed.value)


def test_sha256_mismatch_rejects_before_any_file_is_kept(tmp_path):
    blobs = {"bootloader.bin": b"boot", "partitions.bin": b"part", "firmware.bin": b"firm"}
    manifest = parse_manifest(_manifest_payload(blobs))
    bad = dict(blobs)
    bad["firmware.bin"] = b"corrupt"
    with pytest.raises(FirmwareUpdateError, match="不会烧录"):
        download_verified(manifest, tmp_path, opener=_opener(bad))
    assert not (tmp_path / "firmware.bin").exists()


def test_size_mismatch_is_rejected(tmp_path):
    blobs = {"bootloader.bin": b"boot", "partitions.bin": b"part", "firmware.bin": b"firm"}
    manifest = parse_manifest(_manifest_payload(blobs))
    short = dict(blobs)
    short["bootloader.bin"] = b"no"
    with pytest.raises(FirmwareUpdateError, match="大小"):
        download_verified(manifest, tmp_path, opener=_opener(short))


def test_verified_download_and_esptool_command(tmp_path):
    blobs = {"bootloader.bin": b"boot", "partitions.bin": b"part", "firmware.bin": b"firm"}
    manifest = parse_manifest(_manifest_payload(blobs))
    paths = download_verified(manifest, tmp_path, opener=_opener(blobs))
    argv = build_esptool_argv("COM5", manifest, paths)
    assert argv[:3] == [__import__("sys").executable, "-m", "esptool"]
    assert argv[3:] == [
        "--chip",
        "esp32s3",
        "--port",
        "COM5",
        "--baud",
        "460800",
        "--before",
        "default_reset",
        "--after",
        "hard_reset",
        "write_flash",
        "-z",
        "--flash_mode",
        "dio",
        "--flash_freq",
        "80m",
        "--flash_size",
        "16MB",
        "0x0",
        str(paths["bootloader.bin"]),
        "0x8000",
        str(paths["partitions.bin"]),
        "0x10000",
        str(paths["firmware.bin"]),
    ]


def test_missing_esptool_is_reported_and_does_not_flash(monkeypatch):
    monkeypatch.setattr("gimbal_hmi.firmware_update.importlib.util.find_spec", lambda _name: None)
    hint = probe_esptool()
    assert hint == esptool_install_hint()
    assert "py -m pip install esptool" in hint
    blobs = {"bootloader.bin": b"boot", "partitions.bin": b"part", "firmware.bin": b"firm"}
    manifest = parse_manifest(_manifest_payload(blobs))
    opened = []

    def opener(request, timeout):
        opened.append(request)
        raise AssertionError("不应下载")

    popped = []

    def popen(*_args, **_kwargs):
        popped.append(True)
        raise AssertionError("不应烧录")

    with pytest.raises(FirmwareUpdateError, match="esptool"):
        flash_release("COM5", manifest, opener=opener, popen=popen, probe=probe_esptool)
    assert opened == []
    assert popped == []


def test_esptool_process_without_module_uses_install_hint():
    class Process:
        stdout = io.StringIO("/usr/bin/python: No module named esptool\n")

        def wait(self) -> int:
            return 1

    with pytest.raises(FirmwareUpdateError, match="py -m pip install esptool"):
        run_esptool(["python", "-m", "esptool"], lambda _line: None, popen=lambda *_args, **_kwargs: Process())


def test_dialog_stops_script_disconnects_and_reports_success(monkeypatch):
    import os

    from gimbal_hmi.app import GimbalApp
    from gimbal_hmi.firmware_update import FirmwareUpdateDialog

    monkeypatch.setenv("GIMBAL_CONFIG_PATH", "/tmp/gimbal-hmi-fw-dialog.json")
    os.environ["GIMBAL_CONFIG_PATH"] = "/tmp/gimbal-hmi-fw-dialog.json"
    Path("/tmp/gimbal-hmi-fw-dialog.json").unlink(missing_ok=True)

    class ImmediateThread:
        def __init__(self, target=None, args=(), kwargs=None, name=None, daemon=None) -> None:
            self._target = target
            self._args = args
            self._kwargs = kwargs or {}

        def start(self) -> None:
            if self._target is not None:
                self._target(*self._args, **self._kwargs)

    monkeypatch.setattr("gimbal_hmi.firmware_update.threading.Thread", ImmediateThread)
    app = GimbalApp()
    try:
        app.port_var.set("")
        notes = {}
        monkeypatch.setattr(
            "gimbal_hmi.app.messagebox.showinfo",
            lambda title, body, **_kwargs: notes.update(title=title, body=body),
        )
        app.open_firmware_update()
        assert "COM" in notes["body"]
        assert "ESP32-S3" in notes["body"]

        app.port_var.set("COM5")
        app.connect_sim()
        app.recorder.recording = True
        app.player.state = "running"
        dialog = FirmwareUpdateDialog(app, "COM5", autoload=False)
        blobs = {"bootloader.bin": b"boot", "partitions.bin": b"part", "firmware.bin": b"firm"}
        dialog.show_manifest(parse_manifest(_manifest_payload(blobs)))
        assert "88f408c" in dialog.summary.get()
        assert "COM5" in dialog.summary.get()
        assert str(dialog.ok_button.cget("text")) == "确定"
        assert str(dialog.cancel_button.cget("text")) == "取消"

        def fake_flash(port, manifest, on_line=None, **_kwargs):
            assert port == "COM5"
            assert manifest.firmware_commit == "88f408c"
            assert app.link is None
            if on_line:
                on_line("Hash of data verified.")

        monkeypatch.setattr("gimbal_hmi.firmware_update.flash_release", fake_flash)
        dialog.confirm()
        app.update()
        dialog.update()
        assert app.link is None
        assert app.player.state == "aborted"
        assert app.recorder.recording is False
        assert "升级成功" in dialog.summary.get()
        assert "再点「连接」" in dialog.summary.get()
        log = app.log.text.get("1.0", "end")
        assert "Hash of data verified." in log
        assert "升级成功" in log
        assert str(dialog.ok_button.cget("state")) == "disabled"
        dialog.close()
    finally:
        app.destroy()


def test_version_comparison_and_optional_manifest_fields():
    from gimbal_hmi.firmware_update import compare_firmware

    same = compare_firmware(
        connected=True,
        reported=True,
        current_version="2026.12.12",
        current_commit="FE507E4",
        remote_version="2026.12.12",
        remote_commit="fe507e4d85e7f0064ffe8fe523f0bede02caa96a",
        remote_notes="左限位回零后清零",
    )
    assert same["up_to_date"] is True
    assert same["conclusion"] == "当前已是最新版本（如需重刷仍可点确定）"
    assert "2026.12.12 (FE507E4)" in same["current"]
    assert "2026.12.12 (fe507e4)" in same["remote"]
    assert "左限位回零后清零" in same["remote"]

    newer = compare_firmware(
        connected=True,
        reported=True,
        current_version="2026.12.12",
        current_commit="aaaaaaa",
        remote_version="2026.12.12",
        remote_commit="fe507e4",
    )
    assert newer["up_to_date"] is False
    assert newer["conclusion"].startswith("发现新版本，建议升级")
    assert "aaaaaaa → fe507e4" in newer["conclusion"]

    old = compare_firmware(
        connected=True,
        reported=False,
        remote_version="2026.12.12",
        remote_commit="fe507e4",
    )
    assert old["current"] == "旧版固件（未上报版本）"
    assert "发现新版本，建议升级" in old["conclusion"]

    offline = compare_firmware(connected=False, reported=False, remote_commit="fe507e4", remote_version="2026.12.12")
    assert offline["current"] == "未连接（无法读取当前版本）"
    assert offline["conclusion"] == "未连接设备，无法对比当前版本（可直接刷写）"

    bare = parse_manifest(_manifest_payload({"bootloader.bin": b"boot", "partitions.bin": b"part", "firmware.bin": b"firm"}))
    assert bare.version == ""
    assert bare.notes == ""
    payload = _manifest_payload({"bootloader.bin": b"boot", "partitions.bin": b"part", "firmware.bin": b"firm"})
    payload["version"] = "2026.12.12"
    payload["notes"] = "上报固件版本"
    noted = parse_manifest(payload)
    assert noted.version == "2026.12.12"
    assert noted.notes == "上报固件版本"
    assert noted.firmware_commit == "88f408c"


def test_sim_ping_records_version_and_dialog_compares(monkeypatch, tmp_path):
    monkeypatch.setenv("GIMBAL_CONFIG_PATH", str(tmp_path / "hmi.json"))
    from gimbal_hmi.app import GimbalApp
    from gimbal_hmi.firmware_update import FirmwareUpdateDialog

    app = GimbalApp()
    try:
        assert app.firmware_link_state()["connected"] is False
        app.connect_sim()
        state = app.firmware_link_state()
        assert state["reported"] is True
        assert state["version"] == "2026.12.12"
        assert state["commit"] == "sim"
        app.port_var.set("COM5")
        dialog = FirmwareUpdateDialog(app, "COM5", autoload=False)
        payload = _manifest_payload({"bootloader.bin": b"boot", "partitions.bin": b"part", "firmware.bin": b"firm"})
        payload["version"] = "2026.12.12"
        payload["notes"] = "上报版本"
        dialog.show_manifest(parse_manifest(payload))
        assert "发现新版本，建议升级" in dialog.version_badge.get()
        assert "2026.12.12 (sim)" in dialog.version_detail.get()
        assert str(dialog.ok_button.cget("text")) == "确定"
        assert str(dialog.ok_button.cget("state")) == "normal"
        app.device_fw_commit = payload["firmware_commit"]
        app._fw_reported = True
        dialog.refresh_version()
        assert "当前已是最新版本" in dialog.version_badge.get()
        assert str(dialog.ok_button.cget("state")) == "normal"
        app._write_log('{"evt":"ack","cmd":"ping","ok":true}')
        dialog.refresh_version()
        assert "旧版固件（未上报版本）" in dialog.version_detail.get()
        dialog.close()
        app.disconnect()
        assert app.firmware_link_state()["connected"] is False
    finally:
        app.destroy()
