"""Tests for wheel odometry and the IMU's scaling and bias. No ROS."""
from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest

# Make the package importable when running pytest outside colcon.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ugv_driver.imu import GyroBias, scale_imu  # noqa: E402
from ugv_driver.odometry import WheelOdometry, yaw_quaternion  # noqa: E402

KL, KR, TRACK = 0.010, 0.0104, 0.30
RATE = 20.0


def drive(odometry, counts, t0=0.0, start=(1000, -500)):
    """Feed (left, right) count offsets at 20 Hz; return the steps."""
    steps = []
    for i, (left, right) in enumerate(counts):
        steps.append(odometry.update(t0 + i / RATE, start[0] + left, start[1] + right))
    return steps


def odometry(**kwargs):
    args = dict(m_per_count_left=KL, m_per_count_right=KR, track_width=TRACK,
                max_speed=1.3)
    args.update(kwargs)
    return WheelOdometry(**args)


# --- WheelOdometry -----------------------------------------------------------

def test_first_message_only_sets_the_baseline():
    odom = odometry()
    assert odom.update(0.0, 1000, -500) is None
    assert (odom.x, odom.y, odom.yaw) == (0.0, 0.0, 0.0)


def test_straight_drive_moves_along_x():
    # 2 m at 0.25 m/s: 200 left counts, 192.3 right counts.
    odom = odometry()
    n = 161
    steps = drive(odom, [(round(i * 200 / (n - 1)), round(i * 2.0 / KR / (n - 1)))
                         for i in range(n)])
    assert odom.x == pytest.approx(2.0, abs=0.01)
    # The right wheel's 192 counts are 3 mm short of 2 m: 0.01 rad of yaw.
    assert abs(odom.y) < 0.02 and abs(odom.yaw) < 0.02
    v = [s.v for s in steps[1:]]
    assert sum(v) / len(v) == pytest.approx(0.25, rel=0.02)


def turn(odom, angle, n):
    """Turn in place by about ``angle``; return the yaw the counts give."""
    wheel = TRACK / 2 * angle
    left, right = round(-wheel / KL), round(wheel / KR)
    drive(odom, [(round(left * i / (n - 1)), round(right * i / (n - 1))) for i in range(n)])
    return (right * KR - left * KL) / TRACK


def test_turn_in_place_turns_counter_clockwise():
    odom = odometry()
    expected = turn(odom, math.pi / 2, 41)
    assert expected == pytest.approx(math.pi / 2, abs=0.05)
    assert odom.yaw == pytest.approx(expected, abs=1e-9)
    assert math.hypot(odom.x, odom.y) < 0.01


def test_yaw_wraps_to_plus_minus_pi():
    odom = odometry()
    expected = turn(odom, 1.5 * math.pi, 121)
    assert odom.yaw == pytest.approx(math.remainder(expected, 2 * math.pi), abs=1e-9)
    assert odom.yaw == pytest.approx(-math.pi / 2, abs=0.05)


def test_counter_reset_is_skipped_not_integrated():
    odom = odometry()
    drive(odom, [(0, 0), (2, 2), (4, 4)])
    x_before = odom.x
    step = odom.update(3 / RATE, 0, 0)  # both counters back to 0 from ~1000
    assert step.skipped and step.reason == "jump"
    assert odom.x == x_before and odom.skipped == 1
    after = odom.update(4 / RATE, 2, 2)  # integrates again from the new baseline
    assert not after.skipped and odom.x > x_before


def test_reset_after_a_gap_is_skipped():
    # An ESP32 reboot: silence, then counts from 0. A limit that grew with
    # the gap would take the 4 m back as motion.
    odom = odometry()
    odom.update(0.0, 400, 400)
    step = odom.update(3.0, 0, 0)
    assert step.skipped and step.reason == "gap"
    assert (odom.x, odom.y, odom.yaw) == (0.0, 0.0, 0.0)
    assert not odom.update(3.05, 2, 2).skipped and odom.x > 0


def test_speed_stays_sane_after_a_long_read_stall():
    # 1 m/s; the host stops reading for 0.55 s, then the buffered lines
    # (one every 50 ms of travel) arrive 1 ms apart.
    odom = odometry(m_per_count_right=KL)
    counts, t, speeds = 0, 0.0, []
    for _ in range(11):
        odom.update(t, counts, counts)
        t, counts = t + 0.05, counts + 5
    t += 0.5
    for _ in range(12):
        step = odom.update(t, counts, counts)
        if not step.skipped:
            speeds.append(step.v)
        t, counts = t + 0.001, counts + 5
    assert speeds and all(0 <= v < 1.3 for v in speeds), speeds


def test_speed_history_stays_bounded_when_every_message_is_a_gap():
    # A feed slower than 2 Hz: each step is a gap and only re-baselines.
    odom = odometry()
    odom.update(0.0, 0, 0)
    for i in range(1, 200):
        assert odom.update(float(i), 2 * i, 2 * i).reason == "gap"
    assert len(odom._history) <= 3  # the window's entries, not every gap


def test_a_lost_message_at_full_speed_is_not_a_reset():
    # 1.3 m/s with one 50 ms message lost: 0.13 m in one step.
    odom = odometry(m_per_count_right=KL)
    odom.update(0.0, 0, 0)
    step = odom.update(0.1, 13, 13)
    assert not step.skipped
    assert odom.x == pytest.approx(0.13)


def test_arc_follows_the_circle():
    # A quarter of a 1 m radius circle, counter-clockwise, in 90 steps of
    # equal (fractional) counts: the midpoint rule keeps to the circle.
    k = 0.001
    odom = odometry(m_per_count_left=k, m_per_count_right=k)
    left, right = (1 - TRACK / 2) * math.pi / 2 / k, (1 + TRACK / 2) * math.pi / 2 / k
    for i in range(91):
        odom.update(i / RATE, left * i / 90, right * i / 90)
    assert odom.yaw == pytest.approx(math.pi / 2)
    assert odom.x == pytest.approx(1.0, abs=1e-4)
    assert odom.y == pytest.approx(1.0, abs=1e-4)


def test_one_count_at_a_crawl_is_not_a_reset():
    odom = odometry(max_speed=0.01)
    odom.update(0.0, 0, 0)
    assert not odom.update(1 / RATE, 1, 1).skipped


def test_messages_read_in_a_burst_are_integrated_in_full():
    # The UART delivers lines in bursts, so receive times can bunch up
    # or repeat; the distance still counts.
    odom = odometry()
    odom.update(1.0, 0, 0)
    steps = [odom.update(1.0 + 1e-3 * i, 2 * i, 2 * i) for i in range(1, 11)]
    steps.append(odom.update(1.0 + 1e-3 * 10, 22, 22))  # the same stamp again
    assert not any(step.skipped for step in steps)
    # Both sides count 22, which on these scales curves the path slightly.
    assert math.hypot(odom.x, odom.y) == pytest.approx((22 * KL + 22 * KR) / 2, abs=1e-4)
    assert odom.yaw == pytest.approx((22 * KR - 22 * KL) / TRACK)


def test_speed_is_taken_over_a_window_not_one_message():
    # 0.3 m/s (3 counts per 0.1 s), but the messages arrive in pairs 1 ms
    # apart: per message the speed would read 30 m/s, then 0.
    odom = odometry()
    t, odl, speeds = 0.0, 0, []
    odom.update(t, 0, 0)
    for i in range(1, 41):
        t += 0.099 if i % 2 else 0.001
        odl += 3 if i % 2 else 0
        speeds.append(odom.update(t, odl, round(odl * KL / KR)).v)
    assert all(0.15 < v < 0.45 for v in speeds[6:]), speeds


@pytest.mark.parametrize("bad", [
    dict(m_per_count_left=0.0), dict(m_per_count_right=math.nan),
    dict(track_width=0.0), dict(track_width=-0.3), dict(max_speed=0.0),
])
def test_refuses_unusable_scales(bad):
    with pytest.raises(ValueError):
        odometry(**bad)


def test_negative_scale_follows_a_counter_that_counts_down():
    # odl falls as its wheel moves forward: the calibrated scale is negative.
    odom = odometry(m_per_count_left=-KL)
    drive(odom, [(-i * 2, round(i * 2 * KL / KR)) for i in range(11)])
    assert odom.x == pytest.approx(0.2, abs=0.01) and abs(odom.yaw) < 0.02


def test_yaw_quaternion():
    assert yaw_quaternion(0.0) == (0.0, 0.0, 0.0, 1.0)
    x, y, z, w = yaw_quaternion(math.pi / 2)
    assert (x, y) == (0.0, 0.0)
    assert (z, w) == pytest.approx((math.sqrt(0.5), math.sqrt(0.5)))


# --- IMU ---------------------------------------------------------------------

def test_scale_imu_converts_counts():
    accel, gyro = scale_imu((0, 0, 8440), (-26, 12, 103), bias=(-26.0, 12.0, 3.0),
                            accel_scale=9.80665 / 8440, gyro_scale=0.001)
    assert accel == pytest.approx((0.0, 0.0, 9.80665))
    assert gyro == pytest.approx((0.0, 0.0, 0.1))


def test_gyro_bias_is_estimated_while_the_rover_stands():
    bias = GyroBias(window_s=1.0, fallback=(0.0, 0.0, 0.0))
    results = [bias.update(i / RATE, (-26 + i % 2, 12, 3), (1000, -500)) for i in range(21)]
    assert results[:20] == [None] * 20 and results[20] == "estimated"
    assert bias.ready and bias.source == "estimated"
    assert bias.bias == pytest.approx((-25.5, 12.0, 3.0), abs=0.03)


def test_gyro_bias_tolerates_a_count_of_encoder_jitter():
    bias = GyroBias(window_s=0.5, fallback=(0.0, 0.0, 0.0))
    for i in range(11):
        bias.update(i / RATE, (5, 5, 5), (1000 + i % 2, -500))
    assert bias.source == "estimated"


def test_gyro_bias_falls_back_when_the_rover_moves():
    bias = GyroBias(window_s=1.0, fallback=(-26.0, 12.0, 3.0))
    bias.update(0.0, (500, 0, 0), (1000, -500))
    assert bias.update(0.05, (500, 0, 0), (1003, -497)) == "moved"
    assert bias.ready and bias.source == "calibrated"
    assert bias.bias == (-26.0, 12.0, 3.0)


def test_gyro_bias_falls_back_without_encoders():
    bias = GyroBias(window_s=1.0, fallback=(1.0, 2.0, 3.0))
    assert bias.update(0.0, (0, 0, 0), None) == "no encoders"
    assert bias.bias == (1.0, 2.0, 3.0)


def test_gyro_bias_is_decided_once():
    bias = GyroBias(window_s=0.0, fallback=(0.0, 0.0, 0.0))
    assert bias.update(0.0, (1, 1, 1), (0, 0)) is None
    assert bias.update(0.05, (3, 3, 3), (0, 0)) == "estimated"
    assert bias.update(0.10, (99, 99, 99), (50, 50)) is None
    assert bias.bias == (2.0, 2.0, 2.0)
