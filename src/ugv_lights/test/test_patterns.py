"""Tests for the light patterns. No ROS."""
from __future__ import annotations

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ugv_lights import lightcode  # noqa: E402
from ugv_lights.patterns import (  # noqa: E402
    KINDS, Pattern, blink, code, flash, from_spec, pulse, sequence, steady)


def levels(pattern, times):
    return [pattern.level(t) for t in times]


def changes(pattern, seconds, dt=0.001):
    values = levels(pattern, [i * dt for i in range(round(seconds / dt))])
    return sum(a != b for a, b in zip(values, values[1:]))


def test_steady_is_always_on():
    assert set(levels(steady(), [0, 0.5, 7.3, 1e6])) == {1.0}


def test_blink_starts_on_and_repeats():
    b = blink(2.0)  # 0.25 s on, 0.25 s off
    assert levels(b, [0, 0.2, 0.3, 0.49, 0.5, 0.74, 0.76]) == [1, 1, 0, 0, 1, 1, 0]
    assert b.period == pytest.approx(0.5)
    assert levels(blink(1.0, 0.2), [0.1, 0.3, 1.1]) == [1, 0, 1]


def test_flash_ends_dark_until_the_period():
    f = flash(2, 0.1, 0.1, 1.0)
    assert levels(f, [0.05, 0.15, 0.25, 0.35, 0.5, 0.95, 1.05]) == [1, 0, 1, 0, 0, 0, 1]
    assert f.period == pytest.approx(1.0)


def test_pulse_climbs_and_falls_in_steps():
    p = pulse(2.0, levels=4)  # steps of 0.25 s: 0, .25, .5, .75, 1, .75, .5, .25
    assert levels(p, [0.1, 0.3, 0.6, 0.8, 1.1, 1.3, 1.6, 1.8]) == [
        0, 0.25, 0.5, 0.75, 1, 0.75, 0.5, 0.25]
    assert changes(p, 2.0) == 7  # the 8th step's change is the next period's start


def test_sequence_plays_its_steps():
    s = sequence([[1, 0.2], [0.5, 0.3], [0, 0.5]])
    assert levels(s, [0.1, 0.3, 0.6, 1.1]) == [1, 0.5, 0, 1]


def test_code_is_the_light_code():
    assert code(5, bits=3).steps == tuple(lightcode.encode(5, bits=3))


def test_time_before_the_start_is_the_first_step():
    assert blink(1.0).level(-3.0) == 1.0


@pytest.mark.parametrize("make", [
    lambda: Pattern(()),
    lambda: Pattern(((1.5, 1.0),)),
    lambda: Pattern(((1.0, 0.0),)),
    lambda: Pattern(((1.0, float("inf")),)),
    lambda: blink(0.0),
    lambda: blink(1.0, 1.0),
    lambda: flash(0, 0.1, 0.1, 1.0),
    lambda: flash(3, 0.2, 0.2, 1.0),
    lambda: pulse(2.0, levels=1),
    lambda: sequence([[1.0]]),
])
def test_refuses_unusable_patterns(make):
    with pytest.raises(ValueError):
        make()


def test_from_spec_kinds_and_defaults():
    assert from_spec({"kind": "steady"}) == steady()
    assert from_spec({"kind": "blink", "hz": 2.0}) == blink(2.0)
    assert from_spec({"kind": "pulse", "period_s": 2.0}) == pulse(2.0)
    assert from_spec({"kind": "code"}, payload=7) == code(7)
    assert from_spec({"kind": "code", "bits": 4, "unit_s": 0.2}, payload=7) == code(7, 4, 0.2)
    assert set(KINDS) == {"steady", "blink", "flash", "pulse", "sequence", "code"}


@pytest.mark.parametrize("spec,payload", [
    ({"kind": "strobe"}, None),
    ({"hz": 2.0}, None),
    ({"kind": "blink"}, None),                      # hz is required
    ({"kind": "blink", "hz": 2.0, "hertz": 3}, None),  # a typo is not ignored
    ({"kind": "code"}, None),                       # nothing to send
    ({"kind": "code", "bits": 4}, 16),              # does not fit
    ({"kind": "blink", "hz": True}, None),          # YAML's true is not 1 Hz
    ({"kind": "code", "bits": True}, 1),
    ({"kind": "flash", "count": True, "on_s": 0.1, "off_s": 0.1, "period_s": 1.0}, None),
    ({"kind": "pulse", "period_s": "2"}, None),
    ({"kind": "sequence", "steps": [[True, 1.0]]}, None),
])
def test_from_spec_refuses(spec, payload):
    with pytest.raises(ValueError):
        from_spec(spec, payload=payload)
