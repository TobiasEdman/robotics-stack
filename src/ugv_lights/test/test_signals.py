"""Tests for the signal table and the lamps' arbitration. No ROS."""
from __future__ import annotations

import copy
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ugv_lights.patterns import blink, code  # noqa: E402
from ugv_lights.signals import Arbiter, parse_table  # noqa: E402


def entry(channels=("base",), pattern=None, brightness=255, priority=50, hold_s=1.0):
    return {"channels": list(channels), "pattern": pattern or {"kind": "steady"},
            "brightness": brightness, "priority": priority, "hold_s": hold_s}


TABLE = {"signals": {
    "warn": entry(pattern={"kind": "blink", "hz": 2.0}, priority=80, hold_s=3.0),
    "moving": entry(pattern={"kind": "blink", "hz": 1.0}, priority=60, hold_s=0.6),
    "glow": entry(brightness=100, priority=60, hold_s=0.6),
    "code": entry(pattern={"kind": "code", "bits": 4, "unit_s": 0.5}, priority=50, hold_s=0),
    "headlight": entry(channels=("head",), priority=20, hold_s=0),
    "lamps_on": entry(channels=("base", "head"), brightness=128, priority=10, hold_s=0),
}}


def arbiter(rover_id=3):
    return Arbiter(parse_table(TABLE), rover_id=rover_id)


def test_dark_until_asked():
    assert arbiter().lamps(0.0) == {"base": (0, None), "head": (0, None)}


def test_a_signal_holds_then_ends():
    a = arbiter()
    a.request("moving", 10.0)
    assert a.lamps(10.0)["base"] == (255, "moving")
    assert a.lamps(10.55)["base"] == (0, "moving")  # its blink's dark half, still held
    assert a.lamps(10.6)["base"] == (0, None)


def test_asking_again_extends_without_restarting():
    a = arbiter()
    a.request("moving", 0.0)
    a.request("moving", 0.5)
    a.request("moving", 1.0)
    # Still the blink that started at 0: dark from 0.5 to 1.0 into each second.
    assert a.lamps(1.2) == {"base": (255, "moving"), "head": (0, None)}
    assert a.lamps(1.55)["base"] == (0, "moving")
    assert a.lamps(1.65)["base"] == (0, None)


def test_asking_after_the_end_restarts():
    a = arbiter()
    a.request("moving", 0.0)
    a.lamps(0.7)
    a.request("moving", 0.75)
    assert a.lamps(0.8)["base"] == (255, "moving")  # its blink begins on again


def test_higher_priority_wins_and_lower_shows_again():
    a = arbiter()
    a.request("moving", 0.0)
    a.request("warn", 0.1)
    assert a.lamps(0.2)["base"][1] == "warn"
    for t in (0.5, 1.0, 1.5, 2.0, 2.5, 3.0):
        a.request("moving", t)
    assert a.lamps(3.2)["base"][1] == "moving"


def test_newest_of_equal_priority_wins():
    a = arbiter()
    a.request("glow", 0.0)
    a.request("moving", 0.1)
    assert a.lamps(0.2)["base"] == (255, "moving")
    a.clear("moving")
    assert a.lamps(0.3)["base"] == (100, "glow")


def test_hold_zero_lasts_until_cleared():
    a = arbiter()
    a.request("headlight", 0.0)
    assert a.lamps(1e5)["head"] == (255, "headlight")
    assert a.clear("headlight") is True
    assert a.lamps(1e5)["head"] == (0, None)
    assert a.clear("headlight") is False


def test_a_signal_on_both_lamps_and_one_lamp_taken():
    a = arbiter()
    a.request("lamps_on", 0.0)
    a.request("moving", 0.0)
    assert a.lamps(0.1) == {"base": (255, "moving"), "head": (128, "lamps_on")}


def shown(a, pattern, start):
    """The base level the arbiter shows, and the one ``pattern`` gives, every 0.1 s."""
    times = [start + 0.1 * i + 0.05 for i in range(round(pattern.period / 0.1))]
    return ([a.lamps(t)["base"][0] for t in times],
            [round(255 * pattern.level(t - start)) for t in times])


def test_code_sends_the_number_or_the_rovers_own():
    a = arbiter(rover_id=3)
    a.request("code", 0.0)
    own = code(3, bits=4, unit_s=0.5)
    got, want = shown(a, own, 0.0)
    assert got == want
    a.request("code:9", 100.0)  # another number restarts the pattern at 100 s
    other = code(9, bits=4, unit_s=0.5)
    got, want = shown(a, other, 100.0)
    assert got == want and want != shown(a, own, 100.0)[1]
    a.request("code:9", 101.0)  # the same number again: no restart
    assert a.lamps(102.1)["base"][0] == round(255 * other.level(2.1))


@pytest.mark.parametrize("text", ["nope", "moving:3", "code:16", "code:-1", "code:x", "code:"])
def test_refused_requests(text):
    with pytest.raises(ValueError):
        arbiter().request(text, 0.0)


def test_a_rover_id_that_does_not_fit_is_refused_when_sent():
    a = arbiter(rover_id=200)  # 4 bits in this table
    with pytest.raises(ValueError):
        a.request("code", 0.0)
    with pytest.raises(ValueError):
        Arbiter(parse_table(TABLE), rover_id=-1)


def test_clear_of_an_unknown_signal_is_refused():
    with pytest.raises(ValueError):
        arbiter().clear("nope")


def broken(edit):
    table = copy.deepcopy(TABLE)
    edit(table["signals"])
    return table


@pytest.mark.parametrize("table", [
    None,
    {},
    {"signals": {}},
    broken(lambda s: s.update({"Bad-Name": entry()})),
    broken(lambda s: s.update({"x": "steady"})),
    broken(lambda s: s["warn"].pop("priority")),
    broken(lambda s: s["warn"].update(colour="red")),
    broken(lambda s: s["warn"].update(channels=["tail"])),
    broken(lambda s: s["warn"].update(channels=[])),
    broken(lambda s: s["warn"].update(channels=["base", "base"])),
    broken(lambda s: s["warn"].update(channels="base")),
    broken(lambda s: s["warn"].update(pattern={"kind": "strobe"})),
    broken(lambda s: s["warn"].update(pattern="steady")),
    broken(lambda s: s["warn"].update(brightness=256)),
    broken(lambda s: s["warn"].update(brightness=1.5)),
    broken(lambda s: s["warn"].update(brightness=True)),
    broken(lambda s: s["warn"].update(priority=1.5)),
    broken(lambda s: s["warn"].update(hold_s=-1)),
    broken(lambda s: s["warn"].update(hold_s=float("nan"))),
    broken(lambda s: s["warn"].update(hold_s="1")),
])
def test_parse_table_refuses(table):
    with pytest.raises(ValueError):
        parse_table(table)


def test_parse_table_reads_every_field():
    signals = parse_table(TABLE)
    assert set(signals) == set(TABLE["signals"])
    warn = signals["warn"]
    assert (warn.channels, warn.brightness, warn.priority, warn.hold_s) == (
        ("base",), 255, 80, 3.0)
    assert signals["code"].takes_number and not warn.takes_number
    assert warn.compiled == blink(2.0) and signals["code"].compiled is None


def test_parse_table_names_both_unknown_and_missing_fields():
    table = broken(lambda s: s["warn"].update(colour="red") or s["warn"].pop("priority"))
    with pytest.raises(ValueError, match="unknown colour; missing priority"):
        parse_table(table)
