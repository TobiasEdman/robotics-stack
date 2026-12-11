"""The signal table, and which signal has each lamp. No ROS.

The rover has two lamps the driver dims from 0 to 255: ``base``, the
chassis lamps (the ESP32's IO4), and ``head``, the pan-tilt lamp (IO5).
A signal puts a pattern on one or both, at a brightness, with a
priority and a hold time. The table (``config/signals.yaml``) names the
signals; ``parse_table`` checks every entry, so a bad table stops the
node at start-up instead of at the first request.

A request is a signal's name, or ``name:number`` for a ``code`` signal,
which flashes that number for other rovers; asked for without a number,
a code signal flashes the rover's own id. A request holds for the
signal's ``hold_s`` from the latest asking, or, with ``hold_s`` 0, until
it is cleared. Asking again for the same signal and number extends it
without restarting its pattern; another number restarts it. Each lamp
shows the active signal with the highest priority, the newest of equals,
and is off while none is active.
"""
from __future__ import annotations

import math
import re
from collections.abc import Mapping
from dataclasses import dataclass

from ugv_lights.patterns import Pattern, from_spec, is_number

CHANNELS = ("base", "head")
FIELDS = ("channels", "pattern", "brightness", "priority", "hold_s")
NAME = re.compile(r"[a-z][a-z0-9_]*\Z")


@dataclass(frozen=True)
class Signal:
    name: str
    channels: tuple[str, ...]
    pattern: Mapping[str, object]  # as the table writes it, for ``from_spec``
    brightness: int
    priority: int
    hold_s: float
    compiled: Pattern | None = None  # the pattern, but for a code, whose number varies

    @property
    def takes_number(self) -> bool:
        return self.pattern["kind"] == "code"


def _whole(value: object) -> bool:
    return isinstance(value, int) and not isinstance(value, bool)


def parse_signal(name: object, entry: object) -> Signal:
    if not (isinstance(name, str) and NAME.match(name)):
        raise ValueError(f"signal name {name!r} must be lower case letters, digits and _")
    if not isinstance(entry, Mapping):
        raise ValueError(f"{name}: an entry must be a mapping")
    unknown, absent = sorted(set(entry) - set(FIELDS)), sorted(set(FIELDS) - set(entry))
    if unknown or absent:
        wrong = [f"{label} {', '.join(keys)}"
                 for label, keys in (("unknown", unknown), ("missing", absent)) if keys]
        raise ValueError(f"{name}: needs exactly {', '.join(FIELDS)}; {'; '.join(wrong)}")
    channels = entry["channels"]
    if not (isinstance(channels, list) and channels and set(channels) <= set(CHANNELS)
            and len(set(channels)) == len(channels)):
        raise ValueError(f"{name}: channels must list one or both of {', '.join(CHANNELS)}")
    pattern = entry["pattern"]
    if not isinstance(pattern, Mapping):
        raise ValueError(f"{name}: pattern must be a mapping")
    try:
        compiled = from_spec(pattern, payload=0)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name}: {exc}") from None
    brightness, priority, hold_s = entry["brightness"], entry["priority"], entry["hold_s"]
    if not (_whole(brightness) and 0 <= brightness <= 255):
        raise ValueError(f"{name}: brightness must be a whole number from 0 to 255")
    if not _whole(priority):
        raise ValueError(f"{name}: priority must be a whole number")
    if not (is_number(hold_s) and math.isfinite(hold_s) and hold_s >= 0):
        raise ValueError(f"{name}: hold_s must be 0 (until cleared) or a positive time")
    return Signal(name, tuple(channels), dict(pattern), brightness, priority, float(hold_s),
                  None if pattern["kind"] == "code" else compiled)


def parse_table(table: object) -> dict[str, Signal]:
    """The signals of a loaded table: ``{"signals": {name: entry, ...}}``."""
    signals = table.get("signals") if isinstance(table, Mapping) else None
    if not (isinstance(signals, Mapping) and signals):
        raise ValueError("the table needs a 'signals' mapping with at least one signal")
    return {name: parse_signal(name, entry) for name, entry in signals.items()}


@dataclass
class _Active:
    signal: Signal
    number: int | None
    pattern: Pattern
    start_s: float
    until_s: float | None  # None: until cleared


class Arbiter:
    """The active requests, and what each lamp shows at a given time."""

    def __init__(self, signals: Mapping[str, Signal], rover_id: int = 0):
        if not (_whole(rover_id) and rover_id >= 0):
            raise ValueError(f"rover_id must be a whole number from 0, not {rover_id}")
        self.signals, self.rover_id = dict(signals), rover_id
        self._active: dict[str, _Active] = {}

    def _signal(self, name: str) -> Signal:
        if name not in self.signals:
            raise ValueError(f"no signal {name!r}; known: {', '.join(sorted(self.signals))}")
        return self.signals[name]

    def request(self, text: str, now_s: float) -> None:
        """Start or extend ``name`` or ``name:number``; ValueError if it cannot be shown."""
        name, colon, number_text = text.strip().partition(":")
        signal = self._signal(name)
        if colon and not signal.takes_number:
            raise ValueError(f"{name} takes no number")
        number = None
        if signal.takes_number:
            if not colon:
                number = self.rover_id
            elif re.fullmatch(r"[0-9]+", number_text.strip()):
                number = int(number_text)
            else:
                raise ValueError(f"{name}: {number_text!r} is not a whole number")
        until = now_s + signal.hold_s if signal.hold_s > 0 else None
        active = self._active.get(name)
        if active is not None and active.number == number and not self._expired(active, now_s):
            active.until_s = until
            return
        pattern = signal.compiled
        if pattern is None:
            pattern = from_spec(signal.pattern, payload=number)  # ValueError if it does not fit
        self._active[name] = _Active(signal, number, pattern, now_s, until)

    def clear(self, name: str) -> bool:
        """End ``name`` now; False if it was not active."""
        self._signal(name)
        return self._active.pop(name, None) is not None

    @staticmethod
    def _expired(active: _Active, now_s: float) -> bool:
        return active.until_s is not None and now_s >= active.until_s

    def lamps(self, now_s: float) -> dict[str, tuple[int, str | None]]:
        """Each channel's PWM (0-255) and the signal showing on it, if any."""
        self._active = {n: a for n, a in self._active.items() if not self._expired(a, now_s)}
        shown = {}
        for channel in CHANNELS:
            candidates = [a for a in self._active.values() if channel in a.signal.channels]
            if not candidates:
                shown[channel] = (0, None)
                continue
            top = max(candidates, key=lambda a: (a.signal.priority, a.start_s))
            level = top.pattern.level(now_s - top.start_s)
            shown[channel] = (round(level * top.signal.brightness), top.signal.name)
        return shown
