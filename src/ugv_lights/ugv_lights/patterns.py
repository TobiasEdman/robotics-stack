"""Light patterns: how bright a lamp is over time. No ROS.

A pattern maps the seconds since its signal started to a level from 0
(off) to 1 (full); the signal's brightness (0-255 PWM) scales it. Every
pattern is a cycle of steps, each a level held for some seconds, and
repeats for as long as its signal holds.

The kinds, as the signal table writes them (``from_spec``):

* ``steady``: always on.
* ``blink``: on for ``duty`` (0.5) of each ``1 / hz`` seconds, starting on.
* ``flash``: ``count`` flashes of ``on_s``, ``off_s`` apart, then dark
  until ``period_s`` ends.
* ``pulse``: up and down over ``period_s`` in ``levels`` (8) steps each
  way, so the lamp changes at most ``2 * levels`` times a period.
* ``sequence``: ``steps``, a list of ``[level, seconds]``.
* ``code``: a number as ``lightcode`` flashes it, for other rovers:
  ``bits`` (8) and ``unit_s`` (0.5); the number is the request's.
"""
from __future__ import annotations

import math
from bisect import bisect_right
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field

from ugv_lights import lightcode

PULSE_LEVELS = 8


@dataclass(frozen=True)
class Pattern:
    """A cycle of ``(level, seconds)`` steps."""

    steps: tuple[tuple[float, float], ...]
    _ends: tuple[float, ...] = field(init=False, repr=False, compare=False)

    def __post_init__(self):
        if not self.steps:
            raise ValueError("a pattern needs at least one step")
        ends, total = [], 0.0
        for level, seconds in self.steps:
            if not 0.0 <= level <= 1.0:
                raise ValueError(f"a level must be from 0 to 1, not {level}")
            if not (seconds > 0 and math.isfinite(seconds)):
                raise ValueError(f"a step must last a positive time, not {seconds}")
            total += seconds
            ends.append(total)
        object.__setattr__(self, "_ends", tuple(ends))

    @property
    def period(self) -> float:
        return self._ends[-1]

    def level(self, t: float) -> float:
        """The level ``t`` seconds after the start (before it: the first step's)."""
        phase = max(t, 0.0) % self.period
        return self.steps[min(bisect_right(self._ends, phase), len(self.steps) - 1)][0]


def steady() -> Pattern:
    return Pattern(((1.0, 1.0),))


def blink(hz: float, duty: float = 0.5) -> Pattern:
    if not (hz > 0 and math.isfinite(hz)):
        raise ValueError(f"blink needs hz > 0, not {hz}")
    if not 0.0 < duty < 1.0:
        raise ValueError(f"blink needs 0 < duty < 1, not {duty}")
    period = 1.0 / hz
    return Pattern(((1.0, duty * period), (0.0, (1.0 - duty) * period)))


def flash(count: int, on_s: float, off_s: float, period_s: float) -> Pattern:
    if not (isinstance(count, int) and count >= 1):
        raise ValueError(f"flash needs a count of at least 1, not {count}")
    dark = period_s - count * (on_s + off_s)
    if not dark >= 0:
        raise ValueError(f"{count} flashes of {on_s} + {off_s} s do not fit in {period_s} s")
    steps = [(1.0, on_s), (0.0, off_s)] * count
    steps[-1] = (0.0, off_s + dark)
    return Pattern(tuple(steps))


def pulse(period_s: float, levels: int = PULSE_LEVELS) -> Pattern:
    if not (isinstance(levels, int) and levels >= 2):
        raise ValueError(f"pulse needs at least 2 levels, not {levels}")
    step = period_s / (2 * levels)
    up = [(i / levels, step) for i in range(levels)]
    down = [(1.0 - i / levels, step) for i in range(levels)]
    return Pattern(tuple(up + down))


def is_number(value: object) -> bool:
    """A number that is not a bool: YAML's true would otherwise pass as 1."""
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def sequence(steps: Sequence[Sequence[float]]) -> Pattern:
    if not all(isinstance(s, Sequence) and len(s) == 2 and all(map(is_number, s))
               for s in steps):
        raise ValueError("sequence steps must each be [level, seconds], both numbers")
    return Pattern(tuple((float(level), float(seconds)) for level, seconds in steps))


def code(payload: int, bits: int = lightcode.DEFAULT_BITS,
         unit_s: float = lightcode.DEFAULT_UNIT_S) -> Pattern:
    return Pattern(tuple(lightcode.encode(payload, bits, unit_s)))


# The parameters each kind takes, with their defaults (None: required).
KINDS: dict[str, dict[str, object]] = {
    "steady": {},
    "blink": {"hz": None, "duty": 0.5},
    "flash": {"count": None, "on_s": None, "off_s": None, "period_s": None},
    "pulse": {"period_s": None, "levels": PULSE_LEVELS},
    "sequence": {"steps": None},
    "code": {"bits": lightcode.DEFAULT_BITS, "unit_s": lightcode.DEFAULT_UNIT_S},
}


def from_spec(spec: Mapping[str, object], payload: int | None = None) -> Pattern:
    """The pattern a signal table entry describes; ``code`` flashes ``payload``."""
    kind = spec.get("kind")
    if kind not in KINDS:
        raise ValueError(f"unknown pattern kind {kind!r}; known: {', '.join(KINDS)}")
    params = dict(KINDS[kind])
    unknown = set(spec) - set(params) - {"kind"}
    if unknown:
        raise ValueError(f"{kind} takes no {', '.join(sorted(unknown))}")
    params.update({k: v for k, v in spec.items() if k != "kind"})
    missing = [k for k, v in params.items() if v is None]
    if missing:
        raise ValueError(f"{kind} needs {', '.join(missing)}")
    not_numbers = [k for k, v in params.items() if k != "steps" and not is_number(v)]
    if not_numbers:
        raise ValueError(f"{kind}: {', '.join(not_numbers)} must be numbers")
    if kind == "steady":
        return steady()
    if kind == "blink":
        return blink(float(params["hz"]), float(params["duty"]))
    if kind == "flash":
        return flash(params["count"], float(params["on_s"]), float(params["off_s"]),
                     float(params["period_s"]))
    if kind == "pulse":
        return pulse(float(params["period_s"]), params["levels"])
    if kind == "sequence":
        return sequence(params["steps"])
    if payload is None:
        raise ValueError("a code pattern needs a number to send")
    return code(payload, params["bits"], float(params["unit_s"]))
