"""The light code: a small number flashed by one rover, read by another. No ROS.

The receiver sees the lamp through a camera at a few frames a second and
shares no clock with the sender, so the code is pulse-width coded and
self-timed. In units of ``unit_s``, a frame is:

    mark      on 4, off 2
    each bit  on 1 for a 0, on 2 for a 1, then off 1; most significant first
    check     4 more bits, the number's CRC-4 (x^4 + x + 1)
    gap       3 more off after the last bit's off, before the frame repeats

The mark sets the time scale: the receiver measures its unit from rising
edge to rising edge (mark plus first bit's start, 6 units), which a
threshold too high or too low does not shift, and how much longer or
shorter the threshold makes each flash look from the mark's own length.
Each bit is then read from its flash, and checked against when the next
flash starts. The CRC rejects every frame with one or two bits read
wrong, for numbers of up to ``MAX_BITS`` (11) bits. A frame with 8 bits
lasts 33 to 45 units.

How short a unit can be depends on the receiving camera. It sees each
level for whole frames only, so it must tell a flash of 1 unit from one
of 2 within a frame either way. In the tests' simulated camera (frame
jitter, noise, exposure blur) 3 frames a unit read about 98 % of frames
and 2.5 frames about 90 %; 2 frames only about 60 %. The default 0.5 s
is 2.5 to 3.5 frames at the OAK-D's 5-7 frames a second, measured on
2026-11-23; a camera at 30 frames a second can read 0.1-0.15 s. These
are simulated, not measured between rovers.
"""
from __future__ import annotations

import math
from collections import deque

DEFAULT_BITS = 8
DEFAULT_UNIT_S = 0.5
MAX_BITS = 11  # the CRC-4 finds any two wrong bits in a word of up to 15
CHECK_BITS = 4
CRC_POLY = 0b10011  # x^4 + x + 1
MARK_ON, MARK_OFF, GAP = 4, 2, 3


def crc4(value: int, bits: int) -> int:
    """The CRC-4 of ``value``'s ``bits`` bits, most significant first."""
    register = value << CHECK_BITS
    for i in reversed(range(bits)):
        if register & (1 << (i + CHECK_BITS)):
            register ^= CRC_POLY << i
    return register


def _check(bits: int, unit_s: float) -> None:
    if not (isinstance(bits, int) and 1 <= bits <= MAX_BITS):
        raise ValueError(f"bits must be from 1 to {MAX_BITS}, not {bits}")
    if not (unit_s > 0 and math.isfinite(unit_s)):
        raise ValueError(f"unit_s must be a positive time, not {unit_s}")


def encode(payload: int, bits: int = DEFAULT_BITS,
           unit_s: float = DEFAULT_UNIT_S) -> list[tuple[float, float]]:
    """One frame of ``payload`` as ``(level, seconds)`` steps, gap included."""
    _check(bits, unit_s)
    if not (isinstance(payload, int) and 0 <= payload < 2 ** bits):
        raise ValueError(f"{bits} bits carry 0 to {2 ** bits - 1}, not {payload}")
    word = payload << CHECK_BITS | crc4(payload, bits)
    data = [(word >> i) & 1 for i in reversed(range(bits + CHECK_BITS))]
    units = [(1.0, MARK_ON), (0.0, MARK_OFF)]
    for bit in data:
        units += [(1.0, 1 + bit), (0.0, 1)]
    units[-1] = (0.0, 1 + GAP)
    return [(level, n * unit_s) for level, n in units]


class Slicer:
    """Brightness samples to on or off, at the middle of what was seen lately.

    The threshold sits halfway between the dimmest and brightest samples of
    the last ``window_s``, with ``hysteresis`` of that range either side.
    ``window_s`` must hold both levels: longer than twice the code's longest
    run (mark or gap, 4 units). ``feed`` says None, no lamp to read, until
    it has seen a whole window, and while the window's range is under
    ``min_contrast``: with a dark lamp the range is the camera's noise,
    which must not be read as flashes.
    """

    def __init__(self, window_s: float = 5.0, min_contrast: float = 40.0,
                 hysteresis: float = 0.1):
        if not window_s > 0:
            raise ValueError(f"window_s must be positive, not {window_s}")
        if not 0 <= hysteresis < 0.5:
            raise ValueError(f"hysteresis must be from 0 to under 0.5, not {hysteresis}")
        self.window_s, self.min_contrast, self.hysteresis = window_s, min_contrast, hysteresis
        self._samples: deque[tuple[float, float]] = deque()
        self._since: float | None = None
        self._on = False

    def feed(self, t: float, brightness: float) -> bool | None:
        if self._since is None:
            self._since = t
        self._samples.append((t, brightness))
        while self._samples[0][0] < t - self.window_s:
            self._samples.popleft()
        values = [x for _, x in self._samples]
        low, high = min(values), max(values)
        if t - self._since < self.window_s or high - low < self.min_contrast:
            self._on = False
            return None
        middle, band = (low + high) / 2, self.hysteresis * (high - low)
        if self._on and brightness < middle - band:
            self._on = False
        elif not self._on and brightness > middle + band:
            self._on = True
        return self._on


class Decoder:
    """On/off samples to the numbers their frames carry.

    ``feed`` takes each sample's time and level (None: no lamp, which
    drops any frame begun) and returns a number when a frame completes.
    An edge is taken halfway between the samples either side of it. The
    unit measured from a mark may differ from ``unit_s`` by ``tolerance``:
    enough for the camera's frame steps, not for a sender set to another
    unit. A looser tolerance lets a flash merged with noise pass as a mark
    on a wrong time scale, and its bits then read wrong together.
    """

    # How far, in measured units, a flash or a cycle may be from its nominal length.
    BIT_ON = (0.4, 2.7)
    ONE_FROM = 1.5
    CYCLE_SLACK = 0.5
    MARK_RATIO = (0.45, 0.9)  # mark on / (mark on + off), nominally 4 / 6
    MARK_SLACK = 0.5  # units a mark candidate may lie beyond ``tolerance``

    def __init__(self, bits: int = DEFAULT_BITS, unit_s: float = DEFAULT_UNIT_S,
                 tolerance: float = 0.2):
        _check(bits, unit_s)
        if not 0 < tolerance < 1:
            raise ValueError(f"tolerance must be between 0 and 1, not {tolerance}")
        self.bits, self.unit_s, self.tolerance = bits, unit_s, tolerance
        self._level: bool | None = None
        self._last_t = 0.0
        self._rise: float | None = None
        self._frame: list[tuple[float, float]] = []  # (rise, fall) of the mark and bits
        self._unit = self._bias = 0.0
        self._data: list[int] = []

    def _drop_frame(self) -> None:
        self._frame, self._data = [], []

    def feed(self, t: float, on: bool | None) -> int | None:
        previous, self._level = self._level, on
        edge, self._last_t = (self._last_t + t) / 2, t
        if on is None:
            self._rise = None
            self._drop_frame()
        elif previous is not None and on != previous:
            if on:
                self._rise = edge
            elif self._rise is not None:
                return self._flash(self._rise, edge)
        return None

    def _could_be_mark(self, rise: float, fall: float) -> bool:
        units = (fall - rise) / self.unit_s
        return (MARK_ON * (1 - self.tolerance) - self.MARK_SLACK <= units
                <= MARK_ON * (1 + self.tolerance) + self.MARK_SLACK)

    def _flash(self, rise: float, fall: float) -> int | None:
        if self._frame and self._take(rise, fall):
            if len(self._data) == self.bits + CHECK_BITS:
                word = int("".join(map(str, self._data)), 2)
                self._drop_frame()
                value = word >> CHECK_BITS
                return value if crc4(value, self.bits) == word & 0b1111 else None
            return None
        self._drop_frame()
        if self._could_be_mark(rise, fall):
            self._frame = [(rise, fall)]
        return None

    def _take(self, rise: float, fall: float) -> bool:
        """Read one flash of a frame begun; False if it cannot belong to it."""
        mark_rise, mark_fall = self._frame[0]
        if len(self._frame) == 1:
            cycle = rise - mark_rise
            unit = cycle / (MARK_ON + MARK_OFF)
            if not (1 - self.tolerance <= unit / self.unit_s <= 1 + self.tolerance):
                return False
            if not self.MARK_RATIO[0] <= (mark_fall - mark_rise) / cycle <= self.MARK_RATIO[1]:
                return False
            self._unit, self._bias = unit, (mark_fall - mark_rise) - MARK_ON * unit
        else:
            last_rise, _ = self._frame[-1]
            cycle = (rise - last_rise) / self._unit
            if abs(cycle - (2 + self._data[-1])) > self.CYCLE_SLACK:
                return False
        units = ((fall - rise) - self._bias) / self._unit
        if not self.BIT_ON[0] <= units <= self.BIT_ON[1]:
            return False
        self._frame.append((rise, fall))
        self._data.append(int(units >= self.ONE_FROM))
        return True
