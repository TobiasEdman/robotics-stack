"""Tests for the light code, through a simulated camera. No ROS.

The camera takes frames at ``fps`` with jitter, each the lamp's mean
level over a short exposure, with sensor noise, a dim background, an
offset that makes flashes look longer (blooming), and dropped frames. The
sender's clock may run off the receiver's nominal unit.
"""
from __future__ import annotations

import random
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ugv_lights import lightcode  # noqa: E402
from ugv_lights.lightcode import CHECK_BITS, Decoder, Slicer, crc4, encode  # noqa: E402
from ugv_lights.patterns import Pattern, blink, code, flash, pulse  # noqa: E402


def frames(pattern, seconds, fps, seed, jitter=0.2, exposure_s=0.02, noise=6.0,
           drop=0.0, start=None):
    """``(t, brightness)`` of a camera filming ``pattern`` for ``seconds``."""
    rng = random.Random(seed)
    t = rng.uniform(0, pattern.period) if start is None else start
    shots = []
    while t < seconds:
        t += (1 + rng.uniform(-jitter, jitter)) / fps
        if rng.random() < drop:
            continue
        lit = sum(pattern.level(t - exposure_s * k / 4) for k in range(5)) / 5
        shots.append((t, 30 + 180 * lit + rng.gauss(0, noise)))
    return shots


def decode(shots, **decoder):
    slicer, decoder_ = Slicer(), Decoder(**decoder)
    out = []
    for t, x in shots:
        value = decoder_.feed(t, slicer.feed(t, x))
        if value is not None:
            out.append(value)
    return out


# (frames a second, unit): the default unit at the OAK-D's rates, shorter ones faster.
CAMERAS = [(5, 0.5), (6, 0.5), (7, 0.5), (10, 0.3), (15, 0.2), (30, 0.15)]


def test_frame_layout():
    assert crc4(0b10, 2) == 0b0110  # 0b100110 = (x^4 + x + 1) * x
    steps = encode(0b10, bits=2, unit_s=1.0)
    one, zero = [(1.0, 2.0), (0.0, 1.0)], [(1.0, 1.0), (0.0, 1.0)]
    # mark, the bits 1 0, the check 0 1 1 0, the last off with the gap
    assert steps == ([(1.0, 4.0), (0.0, 2.0)] + one + zero + zero + one + one
                     + [(1.0, 1.0), (0.0, 4.0)])


def test_crc_finds_any_two_wrong_bits():
    for bits in (1, 4, 8, lightcode.MAX_BITS):
        n = bits + CHECK_BITS
        for value in range(2 ** bits):
            word = value << CHECK_BITS | crc4(value, bits)
            for i in range(n):
                for j in range(i, n):
                    bad = word ^ (1 << i) ^ (1 << j) if i != j else word ^ (1 << i)
                    assert crc4(bad >> CHECK_BITS, bits) != bad & 0b1111


@pytest.mark.parametrize("payload,bits", [(-1, 8), (256, 8), (1.0, 8), (0, 0), (0, 12)])
def test_encode_refuses(payload, bits):
    with pytest.raises(ValueError):
        encode(payload, bits)


def test_encode_refuses_bad_unit():
    with pytest.raises(ValueError):
        encode(1, 8, 0.0)


@pytest.mark.parametrize("fps,unit", CAMERAS)
@pytest.mark.parametrize("payload", [0, 1, 0x55, 0xAA, 0x7F, 255])
def test_round_trip(fps, unit, payload):
    pattern = code(payload, unit_s=unit)
    got = decode(frames(pattern, 5 * pattern.period, fps, seed=payload * 31 + fps),
                 unit_s=unit)
    assert len(got) >= 2 and set(got) == {payload}  # of 3.5 to 5 frames after warm-up


@pytest.mark.parametrize("fps,unit,share", [(6, 0.5, 0.95), (30, 0.15, 0.95), (5, 0.5, 0.8)])
def test_read_rate(fps, unit, share):
    """Of 20 frames each for 10 numbers, nearly all are read, none wrong."""
    read = 0
    for seed in range(10):
        payload = random.Random(seed).randrange(256)
        pattern = code(payload, unit_s=unit)
        got = decode(frames(pattern, 21 * pattern.period, fps, seed=seed, start=0.0),
                     unit_s=unit)
        assert set(got) <= {payload}
        read += len(got)
    assert read >= share * 200


@pytest.mark.parametrize("seed", range(20))
def test_round_trip_random(seed):
    rng = random.Random(seed)
    payload = rng.randrange(256)
    fps, unit = rng.choice(CAMERAS)
    pattern = code(payload, unit_s=unit)
    got = decode(frames(pattern, 5 * pattern.period, fps, seed=seed, drop=0.03), unit_s=unit)
    assert got and set(got) == {payload}


@pytest.mark.parametrize("sender_unit", [0.36, 0.38, 0.42, 0.44])
def test_sender_clock_off_nominal(sender_unit):
    pattern = code(0xA5, unit_s=sender_unit)
    got = decode(frames(pattern, 4 * pattern.period, 10, seed=7), unit_s=0.4)
    assert got and set(got) == {0xA5}


@pytest.mark.parametrize("sender_unit", [0.2, 0.3, 0.5, 0.8])
def test_another_unit_is_not_read(sender_unit):
    pattern = code(0xA5, unit_s=sender_unit)
    assert decode(frames(pattern, 4 * pattern.period, 10, seed=7), unit_s=0.4) == []


@pytest.mark.parametrize("seed", range(30))
def test_noise_before_the_first_mark(seed):
    """Filming starts in the dark just before a mark: noise is not a flash.

    Found by the sampling test at 7 fps: noise read as on merged with the
    next mark, whose wrong time scale then read the frame's bits wrong.
    """
    pattern = code(0xF3)
    shots = frames(pattern, 3 * pattern.period, 7, seed=seed, noise=8.0,
                   start=pattern.period - 1.0 + seed * 0.03)
    assert set(decode(shots)) <= {0xF3}


def test_blooming_offset():
    """A threshold that makes every flash look 0.15 s longer still reads."""
    pattern = code(0x3C)
    shots = frames(pattern, 4 * pattern.period, 10, seed=3)
    bloom = [(t, max(x, 30 + 180 * pattern.level(t - 0.15))) for t, x in shots]
    assert set(decode(bloom)) == {0x3C}


def test_short_payloads():
    pattern = code(5, bits=3)
    got = decode(frames(pattern, 4 * pattern.period, 6, seed=1), bits=3)
    assert got and set(got) == {5}


@pytest.mark.parametrize("flipped", [0, 1, 3, 5])
def test_a_wrong_bit_is_dropped(flipped):
    """Sent with one bit flipped, a frame fails its check and is not read."""
    steps = encode(0b1011, bits=4)
    level, seconds = steps[2 + 2 * flipped]
    steps[2 + 2 * flipped] = (level, 1.5 - seconds)  # 0.5 s <-> 1.0 s
    bad = Pattern(tuple(steps))
    assert decode(frames(bad, 4 * bad.period, 15, seed=2), bits=4) == []
    good = code(0b1011, bits=4)
    assert set(decode(frames(good, 4 * good.period, 15, seed=2), bits=4)) == {0b1011}


@pytest.mark.parametrize("other", [blink(1.0), blink(4.0), blink(5.0), blink(0.5, 0.3),
                                   flash(2, 0.1, 0.1, 1.0), flash(1, 0.2, 0.2, 2.0),
                                   pulse(2.0)], ids=repr)
@pytest.mark.parametrize("fps", [6, 30])
def test_other_signals_are_not_codes(other, fps):
    assert decode(frames(other, 120, fps, seed=fps)) == []


def test_random_flicker_is_not_a_code():
    rng = random.Random(11)
    steps = tuple((rng.choice([0.0, 1.0]), rng.uniform(0.1, 2.0)) for _ in range(400))
    noise = Pattern(steps)
    assert decode(frames(noise, noise.period, 15, seed=5)) == []


def test_dark_and_steady_lamps_say_nothing():
    slicer = Slicer()
    assert [slicer.feed(t / 10, 100.0) for t in range(50)] == [None] * 50
    decoder = Decoder()
    assert [decoder.feed(t / 10, None) for t in range(50)] == [None] * 50


def test_losing_the_lamp_drops_the_frame():
    """One sample with no lamp among a frame's bits drops that frame; the next reads."""
    pattern = code(0x81)
    period = pattern.period
    shots = frames(pattern, 3.2 * period, 30, seed=4, start=0.0)
    # Mid-flash (bit 1's 1 s on), not on an edge: a lost edge alone also drops a frame.
    lost = min(range(len(shots)), key=lambda i: abs(shots[i][0] - (period + 3.5)))

    def read(dropped):
        decoder, slicer, out = Decoder(), Slicer(), []
        for i, (t, x) in enumerate(shots):
            on = slicer.feed(t, x)
            value = decoder.feed(t, None if i == dropped else on)
            if value is not None:
                out.append((t, value))
        return out

    # Frame 1's mark falls in the slicer's warm-up, frame 4 is cut off.
    assert [v for _, v in read(None)] == [0x81, 0x81]
    cut = read(lost)
    assert [v for _, v in cut] == [0x81] and cut[0][0] > 2 * period


def test_slicer_refuses():
    with pytest.raises(ValueError):
        Slicer(window_s=0)
    with pytest.raises(ValueError):
        Slicer(hysteresis=0.5)


def test_decoder_refuses():
    with pytest.raises(ValueError):
        Decoder(tolerance=1.0)
    with pytest.raises(ValueError):
        Decoder(bits=lightcode.MAX_BITS + 1)
