"""Wire layer for the JSON-over-UART link to the ESP32 lower computer.

Wraps a binary stream (real ``pyserial.Serial`` in production, ``io.BytesIO``
pair in tests). Strict newline-delimited framing: every command goes out
as ``<json>\n``; every response comes back the same way.

Usage::

    link = SerialLink.open("/dev/serial0", 115200)
    link.write_command(protocol.build_drive(0.5, 0.3))
    response = link.read_command(timeout=0.1)  # dict | None

The ``stream`` argument lets tests pipe a paired ``io.BytesIO`` without
opening a real serial port.
"""
from __future__ import annotations

import json
from typing import Any, BinaryIO, Optional

from ugv_driver import protocol


class SerialLink:
    """Newline-delimited JSON wrapper around a binary stream."""

    def __init__(self, stream: BinaryIO):
        self._stream = stream
        self._rx_buffer = bytearray()

    @classmethod
    def open(cls, port: str, baud: int = 115200) -> "SerialLink":
        """Open a serial device or a pyserial URL.

        Accepts both real device paths (``/dev/serial0``) and pyserial
        URL schemes (``socket://host:port``, ``loop://``, ``rfc2217://``).
        URL form is detected by the presence of ``://`` in ``port`` and
        dispatched to ``serial.serial_for_url``; otherwise a plain
        ``serial.Serial`` is opened. Used by the sim path to point the
        driver at a mock ESP32 over TCP without changing any other code.

        See https://pyserial.readthedocs.io/en/latest/url_handlers.html
        """
        import serial  # type: ignore[import-not-found]

        if "://" in port:
            s = serial.serial_for_url(port, baudrate=baud, timeout=0)
        else:
            s = serial.Serial(port=port, baudrate=baud, timeout=0)
        return cls(s)

    def close(self) -> None:
        close = getattr(self._stream, "close", None)
        if callable(close):
            close()

    def write_command(self, command: dict[str, Any]) -> int:
        """Serialize ``command`` and write it as a single ``\\n``-terminated line.

        Returns the number of bytes written.
        """
        raw = protocol.encode(command)
        n = self._stream.write(raw)
        flush = getattr(self._stream, "flush", None)
        if callable(flush):
            flush()
        # Some streams (BytesIO) return None from write; treat that as full write.
        return len(raw) if n is None else n

    def read_command(self) -> Optional[dict[str, Any]]:
        """Read one JSON line. Returns the parsed dict, or ``None`` if no full
        line is yet available, or if the line is not valid JSON.

        Non-blocking: pulls whatever bytes the underlying stream surfaces and
        returns the first complete line found in the rx buffer. Caller is
        responsible for retrying.

        Only stream errors raise. A line that is not valid UTF-8 (line noise
        while the ESP32 boots) is discarded like any other invalid line, so
        a caller can treat an exception as a lost link.
        """
        chunk = self._stream.read(4096)
        if chunk:
            self._rx_buffer.extend(chunk)
        nl = self._rx_buffer.find(b"\n")
        if nl < 0:
            return None
        line = bytes(self._rx_buffer[:nl])
        del self._rx_buffer[: nl + 1]
        try:
            return json.loads(line)
        except ValueError:  # JSONDecodeError and UnicodeDecodeError
            return None
