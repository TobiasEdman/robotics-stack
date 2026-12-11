"""Mock-serial tests for ``ugv_driver.serial_link``.

No real hardware, no pyserial required — uses a paired ``io.BytesIO``
loopback so the tests run in any environment.
"""
from __future__ import annotations

import io
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ugv_driver import protocol  # noqa: E402
from ugv_driver.serial_link import SerialLink  # noqa: E402


class LoopbackStream:
    """Crude loopback: writes append to an internal buffer; reads consume it.

    Mimics the half-duplex behaviour we need for unit testing without
    pulling in ``pyserial`` or threading.
    """

    def __init__(self) -> None:
        self._buf = bytearray()

    def write(self, data: bytes) -> int:
        self._buf.extend(data)
        return len(data)

    def read(self, n: int) -> bytes:
        chunk = bytes(self._buf[:n])
        del self._buf[:n]
        return chunk

    def flush(self) -> None:
        pass

    def close(self) -> None:
        self._buf.clear()


def test_write_command_emits_newline_terminated_json():
    s = LoopbackStream()
    link = SerialLink(s)
    n = link.write_command(protocol.build_drive(0.5, -0.5))
    raw = s.read(4096)
    assert raw.endswith(b"\n")
    assert n == len(raw)
    assert json.loads(raw) == {"T": 1, "L": 0.5, "R": -0.5}


def test_write_command_returns_bytes_written_count():
    s = LoopbackStream()
    link = SerialLink(s)
    cmd = protocol.build_oled_reset()
    expected = len(protocol.encode(cmd))
    assert link.write_command(cmd) == expected


def test_read_command_parses_single_line():
    s = LoopbackStream()
    s.write(b'{"T":1003,"status":"ok"}\n')
    link = SerialLink(s)
    assert link.read_command() == {"T": 1003, "status": "ok"}


def test_read_command_returns_none_when_no_newline_yet():
    s = LoopbackStream()
    s.write(b'{"T":1003,"sta')  # partial — no newline
    link = SerialLink(s)
    assert link.read_command() is None


def test_read_command_returns_none_for_invalid_json():
    s = LoopbackStream()
    s.write(b"not json\n")
    link = SerialLink(s)
    assert link.read_command() is None


def test_read_command_discards_a_line_that_is_not_utf8():
    """Boot noise must not raise: the supervisor treats a raise as a lost link."""
    s = LoopbackStream()
    s.write(b'\x80\xff garbage\n{"T":1003}\n')
    link = SerialLink(s)
    assert link.read_command() is None
    assert link.read_command() == {"T": 1003}


def test_read_command_handles_split_arrival():
    s = LoopbackStream()
    link = SerialLink(s)
    s.write(b'{"T":')
    assert link.read_command() is None  # buffered, no full line yet
    s.write(b'1003}\n')
    assert link.read_command() == {"T": 1003}


def test_read_command_handles_multiple_lines_buffered():
    s = LoopbackStream()
    s.write(b'{"T":1}\n{"T":2}\n')
    link = SerialLink(s)
    assert link.read_command() == {"T": 1}
    assert link.read_command() == {"T": 2}
    assert link.read_command() is None


def test_round_trip_through_loopback():
    """Sanity: encode → write → read → decode preserves the payload."""
    s = LoopbackStream()
    link = SerialLink(s)
    cmd = protocol.build_gimbal(0.123, -0.456, 60)
    link.write_command(cmd)
    assert link.read_command() == cmd


# --- URL-form dispatch (sim integration) -------------------------------------


def test_open_with_url_scheme_dispatches_to_serial_for_url():
    """``SerialLink.open("socket://...")`` must route through ``serial_for_url``,
    not ``Serial`` — that's how the sim path connects without /dev/serial0.

    We patch the lazily-imported ``serial`` module to an in-memory stub so the
    test runs without pyserial installed. Asserts the right factory is called
    with the right kwargs.
    """
    import sys
    import types

    calls: list[tuple[str, dict]] = []

    fake_serial = types.ModuleType("serial")

    def fake_serial_for_url(url, **kwargs):
        calls.append(("serial_for_url", {"url": url, **kwargs}))
        return LoopbackStream()

    def fake_Serial(**kwargs):  # noqa: N802 — mirrors pyserial casing
        calls.append(("Serial", kwargs))
        return LoopbackStream()

    fake_serial.serial_for_url = fake_serial_for_url
    fake_serial.Serial = fake_Serial

    saved = sys.modules.get("serial")
    sys.modules["serial"] = fake_serial
    try:
        SerialLink.open("socket://localhost:9000", 115200)
        SerialLink.open("/dev/serial0", 115200)
    finally:
        if saved is not None:
            sys.modules["serial"] = saved
        else:
            del sys.modules["serial"]

    assert calls[0][0] == "serial_for_url"
    assert calls[0][1]["url"] == "socket://localhost:9000"
    assert calls[0][1]["baudrate"] == 115200
    assert calls[0][1]["timeout"] == 0
    assert calls[1][0] == "Serial"
    assert calls[1][1]["port"] == "/dev/serial0"
