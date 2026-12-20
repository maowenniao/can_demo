import json
import os
import threading
import time
from pathlib import Path

_config_path = Path("/tmp/gimbal-hmi-serial-test-config.json")
os.environ["GIMBAL_CONFIG_PATH"] = str(_config_path)
_config_path.unlink(missing_ok=True)

import serial

from gimbal_hmi.app import GimbalApp
from gimbal_hmi.link import RX_BUFFER_MAX, SEND_QUEUE_MAX, SerialLink, encode_host_lines
from gimbal_hmi.presence import build_devices_event


class BlockingPort:
    def __init__(self) -> None:
        self.is_open = True
        self.started = threading.Event()
        self.release = threading.Event()
        self.writes: list[bytes] = []

    def write(self, data: bytes) -> int:
        self.started.set()
        self.release.wait(timeout=5)
        if not self.is_open:
            raise serial.SerialException("closed")
        self.writes.append(data)
        return len(data)

    def read(self, _size: int = 1) -> bytes:
        self.release.wait(timeout=0.05)
        return b""

    def close(self) -> None:
        self.is_open = False
        self.release.set()

    def cancel_write(self) -> None:
        self.release.set()

    def cancel_read(self) -> None:
        self.release.set()


def test_stalled_write_does_not_block_send_or_close():
    notes: list[str] = []
    port = BlockingPort()
    link = SerialLink(notes.append)
    link.attach(port)
    try:
        started = time.monotonic()
        link.send({"cmd": "ping"})
        assert time.monotonic() - started < 0.2
        assert port.started.wait(1)
        assert not any(item for item in notes)
        closed = time.monotonic()
        link.close()
        assert time.monotonic() - closed < 1.0
    finally:
        port.release.set()
        link.close()


def test_full_queue_returns_without_waiting_for_the_stalled_write():
    port = BlockingPort()
    link = SerialLink(lambda _line: None)
    link.attach(port)
    try:
        assert port.started.wait(1) or True
        link.send({"cmd": "ping"})
        assert port.started.wait(1)
        failures = 0
        started = time.monotonic()
        for index in range(SEND_QUEUE_MAX + 4):
            try:
                link.send({"cmd": "ping", "n": index})
            except RuntimeError as exc:
                failures += 1
                assert "队列已满" in str(exc)
        assert time.monotonic() - started < 0.5
        assert failures >= 1
    finally:
        port.release.set()
        link.close()


class _Boom:
    def send(self, _payload: dict) -> None:
        raise RuntimeError("写入超时")

    def close(self) -> None:
        return None


class _Quiet:
    def __init__(self) -> None:
        self.sent: list[dict] = []

    def send(self, payload: dict) -> None:
        self.sent.append(payload)

    def close(self) -> None:
        return None


def test_refresh_and_config_report_write_errors_without_raising():
    app = GimbalApp()
    try:
        app.sim = False
        app.link = _Boom()
        app.send_gimbal_config(0)
        log = app.log.text.get("1.0", "end")
        assert "发送失败" in log
        assert "写入超时" in log
        assert "写入超时" in app.device_hint.get()
        app.refresh_devices()
        assert "发送失败" in app.log.text.get("1.0", "end")
    finally:
        app.link = None
        app.destroy()


def test_scan_timeout_hint_and_cancellation():
    app = GimbalApp()
    try:
        quiet = _Quiet()
        app.sim = False
        app.link = quiet
        app.scan_reply_ms = 80
        app.refresh_devices()
        assert len(quiet.sent) == 5
        assert quiet.sent[-1]["cmd"] == "scan"
        assert [item["cmd"] for item in quiet.sent[:4]] == ["config", "config", "config", "config"]
        assert "正在刷新设备" in app.device_hint.get()
        time.sleep(0.15)
        app.update()
        assert "没有收到控制器应答" in app.device_hint.get()
        assert "COM" in app.device_hint.get()
        assert "上电" in app.log.text.get("1.0", "end")

        app.scan_reply_ms = 400
        app.refresh_devices()
        app.apply_devices(build_devices_event({1: "online", 11: "online"}))
        assert "在线站号" in app.device_hint.get()
        time.sleep(0.5)
        app.update()
        assert "没有收到控制器应答" not in app.device_hint.get()

        app.refresh_devices()
        app.disconnect()
        assert "未扫描" in app.device_hint.get()
        time.sleep(0.5)
        app.update()
        assert "没有收到控制器应答" not in app.device_hint.get()
    finally:
        app.link = None
        app.destroy()


def test_scan_ack_cancels_the_timeout():
    app = GimbalApp()
    try:
        app.sim = False
        app.link = _Quiet()
        app.scan_reply_ms = 80
        app.refresh_devices()
        app._observe_devices(json.dumps({"evt": "ack", "cmd": "scan", "ok": True}))
        time.sleep(0.15)
        app.update()
        assert "没有收到控制器应答" not in app.device_hint.get()
    finally:
        app.link = None
        app.destroy()


def test_config_lines_fit_the_cdc_buffer_and_keep_nulls():
    from gimbal_hmi.link import MAX_HOST_LINE, encode_host_lines

    payload = {
        "cmd": "config",
        "target": "gimbal",
        "gimbal": 1,
        "crc_high_first": False,
        "servo_station": None,
        "target_reg": None,
        "torque_reg": None,
        "zero_counts": None,
        "counts_per_rev": None,
        "counts_per_mm": 1706.666666666667,
        "position_reg": None,
        "lock_reg": None,
        "fault_reset_reg": None,
        "servo_zero_set": False,
    }
    lines = encode_host_lines(payload)
    assert len(lines) >= 2
    blob = "\n".join(lines)
    assert " " not in blob
    assert '"target_reg":null' in blob
    assert "crc_high_first" not in blob
    for line in lines:
        assert len(line.encode("utf-8")) <= MAX_HOST_LINE
        assert line.startswith('{"cmd":"config"')
    assert encode_host_lines({"cmd": "scan"}) == ['{"cmd":"scan"}']


class _InstantPort:
    def __init__(self) -> None:
        self.is_open = True
        self.writes: list[tuple[float, bytes]] = []

    def write(self, data: bytes) -> int:
        self.writes.append((time.monotonic(), data))
        return len(data)

    def flush(self) -> None:
        return None

    def read(self, _size: int = 1) -> bytes:
        time.sleep(0.01)
        return b""

    def close(self) -> None:
        self.is_open = False

    def cancel_write(self) -> None:
        return None

    def cancel_read(self) -> None:
        return None


def test_writer_paces_consecutive_lines():
    port = _InstantPort()
    link = SerialLink(lambda _line: None)
    link.attach(port)
    try:
        link.send({"cmd": "ping"})
        link.send({"cmd": "scan"})
        deadline = time.monotonic() + 1.0
        while len(port.writes) < 2 and time.monotonic() < deadline:
            time.sleep(0.01)
        assert len(port.writes) >= 2
        assert port.writes[1][0] - port.writes[0][0] >= 0.025
        assert b"\n" in port.writes[0][1]
    finally:
        link.close()


def test_multiline_config_does_not_partially_fill_the_queue():
    port = BlockingPort()
    link = SerialLink(lambda _line: None)
    link.attach(port)
    payload = {
        "cmd": "config",
        "target": "gimbal",
        "gimbal": 1,
        "note": "n" * 160,
        "label": "l" * 160,
    }
    try:
        assert len(encode_host_lines(payload)) > 1
        link.send({"cmd": "ping"})
        assert port.started.wait(1)
        while True:
            try:
                link.send({"cmd": "ping"})
            except RuntimeError:
                break
        before = link._out.qsize()
        try:
            link.send(payload)
            raise AssertionError("nearly full queue should reject the whole config")
        except RuntimeError as exc:
            assert "队列已满" in str(exc)
        assert link._out.qsize() == before
    finally:
        port.release.set()
        link.close()


class OverflowPort:
    def __init__(self) -> None:
        self.is_open = True
        self._sent = False
        self._hold = threading.Event()

    def write(self, data: bytes) -> int:
        return len(data)

    def read(self, _size: int = 1) -> bytes:
        if not self._sent:
            self._sent = True
            return b"x" * (RX_BUFFER_MAX + 8)
        self._hold.wait(0.05)
        return b""

    def close(self) -> None:
        self.is_open = False
        self._hold.set()

    def cancel_write(self) -> None:
        self._hold.set()

    def cancel_read(self) -> None:
        self._hold.set()


def test_reader_drops_an_unterminated_overflow():
    notes: list[str] = []
    port = OverflowPort()
    link = SerialLink(notes.append)
    link.attach(port)
    try:
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline and not any("rx_overflow" in item for item in notes):
            time.sleep(0.01)
        assert any("rx_overflow" in item for item in notes)
    finally:
        link.close()
