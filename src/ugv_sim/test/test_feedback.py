"""Tests for the mock ESP32's T=1001 feedback model.

No ROS: the model is fed a simulated drive, and the driver's own
odometry and ugv_calibrate's solvers must recover what was set.
"""
from __future__ import annotations

import json
import math
import sys
from dataclasses import replace
from pathlib import Path

import pytest

# Make ugv_sim and ugv_driver importable when running pytest outside colcon.
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ugv_sim"))
sys.path.insert(0, str(ROOT / "ugv_driver"))

import yaml  # noqa: E402  (a test_depend; a missing one must fail, not skip)

from ugv_driver import calibration, protocol  # noqa: E402
from ugv_driver.imu import scale_imu  # noqa: E402
from ugv_driver.odometry import MAX_GAP_S, WheelOdometry  # noqa: E402
from ugv_sim import feedback  # noqa: E402
from ugv_sim.feedback import Config, Feedback, Pacer  # noqa: E402

G = 9.80665
TRACK = 0.172
STILL = ((0.0, 0.0, G), (0.0, 0.0, 0.0))  # accel, gyro of a level rover at rest
# The T=1001 message the rover sent on 2026-11-05.
ROVER = {"T": 1001, "L": 0.19, "R": 0, "ax": 98, "ay": -64, "az": 8440,
         "gx": -26, "gy": 12, "gz": 3, "mx": -118, "my": 1, "mz": 964,
         "odl": 26, "odr": 23, "v": 1086}
QUIET = Config(accel_noise_counts=0.0, gyro_noise_counts=0.0, voltage_noise=0.0)


def message(config=QUIET, travel=(0.0, 0.0), speed=(0.0, 0.0), imu=STILL, seed=0):
    return Feedback(replace(config, seed=seed)).message(*travel, *speed, *imu)


# --- the message --------------------------------------------------------------

def test_message_has_the_rovers_fields_in_order_without_the_magnetometer():
    msg = message()
    assert list(msg) == [k for k in ROVER if k not in ("mx", "my", "mz")]
    assert msg["T"] == protocol.T_FEEDBACK
    assert all(type(msg[k]) is int for k in msg if k not in ("L", "R"))
    assert all(type(msg[k]) is float for k in ("L", "R"))
    assert protocol.parse_feedback(msg) == {k: v for k, v in msg.items() if k != "T"}


def test_a_level_rover_at_rest_reads_as_the_rover_did():
    msg = message()
    # 1 g on az, 8440 counts, and the gyro bias, as on 2026-11-05.
    assert (msg["ax"], msg["ay"], msg["az"]) == (0, 0, 8440)
    assert (msg["gx"], msg["gy"], msg["gz"]) == (-26, 12, 3)
    assert protocol.parse_voltage(msg) == pytest.approx(11.1)


def test_imu_counts_scale_back_with_the_drivers_arithmetic():
    accel, gyro = (0.5, -1.2, 9.6), (0.01, -0.02, 0.8)
    msg = message(imu=(accel, gyro))
    c = QUIET
    got_accel, got_gyro = scale_imu(
        [msg[k] for k in ("ax", "ay", "az")], [msg[k] for k in ("gx", "gy", "gz")],
        (c.gyro_bias_x, c.gyro_bias_y, c.gyro_bias_z),
        c.accel_m_s2_per_count, c.gyro_rad_s_per_count)
    assert got_accel == pytest.approx(accel, abs=c.accel_m_s2_per_count / 2)
    assert got_gyro == pytest.approx(gyro, abs=c.gyro_rad_s_per_count / 2)


def test_encoders_count_whole_steps_passed_on_each_side():
    k_left, k_right = QUIET.encoder_m_per_count_left, QUIET.encoder_m_per_count_right
    assert k_left != k_right  # so a swapped side shows
    msg = message(travel=(5 * k_left + 1e-6, 5 * k_right - 1e-6))
    assert (msg["odl"], msg["odr"]) == (5, 4)
    assert feedback.counts(-1e-6, k_left) == -1
    assert feedback.counts(0.0, k_left) == 0


def test_wheel_speeds_are_sent_in_m_s():
    msg = message(speed=(0.2, -0.1))
    assert (msg["L"], msg["R"]) == (pytest.approx(0.2), pytest.approx(-0.1))


def test_noise_is_seeded_and_spread_as_set():
    assert message(Config(), seed=7) == message(Config(), seed=7)
    model = Feedback(Config(seed=3))
    gz = [model.message(0, 0, 0, 0, *STILL)["gz"] for _ in range(4000)]
    az = [model.message(0, 0, 0, 0, *STILL)["az"] for _ in range(4000)]
    mean = sum(gz) / len(gz)
    assert mean == pytest.approx(3, abs=0.1)
    std = math.sqrt(sum((g - mean) ** 2 for g in gz) / len(gz))
    assert std == pytest.approx(math.hypot(Config().gyro_noise_counts, 0.29), rel=0.1)
    assert len(set(az)) > 5


@pytest.mark.parametrize("change", [
    {"rate_hz": 0.0}, {"encoder_m_per_count_left": 0.0}, {"accel_m_s2_per_count": -1.0},
    {"gyro_rad_s_per_count": math.nan}, {"gyro_noise_counts": -0.1},
    {"burst_probability": 1.5}, {"burst_hold_min_s": 0.5, "burst_hold_max_s": 0.2},
    {"jitter_s": -0.001}, {"voltage": math.inf}, {"rate_hz": True},
    # The driver's gap limit: too slow a rate, too long a hold.
    {"rate_hz": 2.0}, {"rate_hz": 10.0}, {"burst_hold_max_s": 0.45},
])
def test_config_refuses_settings_it_cannot_use(change):
    with pytest.raises(ValueError):
        replace(Config(), **change)


def test_imu_counts_saturate_at_16_bits():
    msg = message(imu=((100.0, -100.0, G), (50.0, -50.0, 0.0)))
    assert (msg["ax"], msg["ay"]) == (32767, -32768)
    assert (msg["gx"], msg["gy"]) == (32767, -32768)


def test_steady_rates_down_to_the_gap_limit_are_accepted():
    assert Config(rate_hz=10.0, bursts=False).max_send_gap_s < MAX_GAP_S


def test_noise_and_timing_draw_from_separate_streams():
    # So the burst schedule does not depend on when the topics arrived.
    config = Config(seed=5)
    alone = schedule(config, 200, seed=5)
    pacer, model = Pacer(config), Feedback(config)
    mixed = []
    for i in range(200):
        if i % 3:
            model.message(0, 0, 0, 0, *STILL)
        mixed.append(pacer.next())
    assert mixed == alone


# --- the wheels -------------------------------------------------------------

def test_side_travel_is_the_mean_of_a_sides_driven_joints():
    names = ["gimbal_pan", "rear_left_wheel_joint", "front_left_wheel_joint"]
    got = feedback.side_travel(names, [0.3, 2.0, 3.0], [0.0, 1.0, 2.0],
                               feedback.LEFT_WHEELS, 0.04)
    assert got == pytest.approx((0.1, 0.06))
    assert feedback.side_travel(names[:2], [0.3, 2.0], [0.0, 1.0],
                                feedback.LEFT_WHEELS, 0.04) is None
    # A JointState without velocities still gives the travel.
    assert feedback.side_travel(names, [0.3, 2.0, 3.0], [],
                                feedback.LEFT_WHEELS, 0.04) == pytest.approx((0.1, 0.0))


def test_wheel_defaults_are_the_controllers():
    config = yaml.safe_load(
        (ROOT / "ugv_sim" / "config" / "diff_drive_controller.yaml").read_text())
    drive = config["diff_drive_controller"]["ros__parameters"]
    assert list(feedback.LEFT_WHEELS) == drive["left_wheel_names"]
    assert list(feedback.RIGHT_WHEELS) == drive["right_wheel_names"]
    assert feedback.WHEEL_RADIUS == drive["wheel_radius"]
    assert TRACK == drive["wheel_separation"]


# --- the timing ---------------------------------------------------------------

def schedule(config, n, seed=0):
    pacer = Pacer(replace(config, seed=seed))
    return [pacer.next() for _ in range(n)]


def test_steady_pacing_sends_every_sample_near_20_hz():
    events = schedule(Config(bursts=False), 4000)
    assert all(send for _, send in events)
    times = [t for t, _ in events]
    gaps = [b - a for a, b in zip(times, times[1:])]
    assert sum(gaps) / len(gaps) == pytest.approx(0.05, rel=0.01)
    assert min(gaps) > 0 and max(gaps) < 0.05 * 1.9


def test_bursts_hold_samples_then_send_them_together():
    config = Config()
    events = schedule(config, 20000, seed=1)
    sends = [t for t, send in events if send]
    held = len(events) - len(sends)
    assert held > 0
    # A hold keeps the sample that starts it and those within the hold.
    per_hold = 1 + (config.burst_hold_min_s + config.burst_hold_max_s) / 2 / 0.05
    p = config.burst_probability
    expected = len(events) * p * per_hold / (1 + p * per_hold)
    assert held == pytest.approx(expected, rel=0.3)
    gaps = [b - a for a, b in zip(sends, sends[1:])]
    assert max(gaps) <= config.max_send_gap_s
    assert events == schedule(config, 20000, seed=1)


@pytest.mark.parametrize("config", [Config(), Config(bursts=False)], ids=["bursts", "steady"])
def test_no_gap_between_sends_reaches_the_drivers_limit(config):
    # A gap over MAX_GAP_S makes the driver skip that step's travel.
    assert config.max_send_gap_s < MAX_GAP_S
    for seed in range(10):
        sends = [t for t, send in schedule(config, 20000, seed=seed) if send]
        assert max(b - a for a, b in zip(sends, sends[1:])) <= config.max_send_gap_s


def test_bursts_false_ignores_the_burst_probability():
    events = schedule(Config(bursts=False, burst_probability=1.0), 200)
    assert all(send for _, send in events)


# --- end to end, without ROS ---------------------------------------------------

def drive(config, segments, seed=0, start=(0.0, 0.0)):
    """Read times and T=1001 messages for a drive, as the driver would read them.

    ``segments`` are (seconds, v, omega) of an ideal differential drive
    with the controller's track width. Lines held in a burst are read
    1 ms apart when the burst is sent, as from the rover's UART.
    """
    model, pacer = Feedback(replace(config, seed=seed)), Pacer(replace(config, seed=seed))
    plan, edge = [], 0.0
    for seconds, v, omega in segments:
        plan.append((edge, edge + seconds, v, omega))
        edge += seconds
    left, right = start
    out, kept, last = [], [], 0.0
    while True:
        t, send = pacer.next()
        if t > edge:
            break
        for t0, t1, v, omega in plan:
            overlap = max(0.0, min(t, t1) - max(last, t0))
            left += (v - omega * TRACK / 2) * overlap
            right += (v + omega * TRACK / 2) * overlap
        v, omega = next(((v, w) for t0, t1, v, w in plan if t0 <= t < t1), (0.0, 0.0))
        wl, wr = v - omega * TRACK / 2, v + omega * TRACK / 2
        kept.append(model.message(left, right, wl, wr, (0.0, 0.0, G), (0.0, 0.0, omega)))
        last = t
        if send:
            out.extend((t + i * 0.001, m) for i, m in enumerate(kept))
            kept = []
    return out


def test_driver_odometry_follows_the_drive_through_bursts():
    config = Config()
    # 2 m straight, a quarter turn left in place, 1 m straight: ends at (2, 1).
    lines = drive(config, [(1.0, 0, 0), (10.0, 0.2, 0), (math.pi, 0, 0.5),
                           (5.0, 0.2, 0), (1.0, 0, 0)], seed=2)
    odom = WheelOdometry(config.encoder_m_per_count_left, config.encoder_m_per_count_right,
                         TRACK, max_speed=1.3)
    for t, msg in lines:
        odom.update(t, msg["odl"], msg["odr"])
    assert odom.skipped == 0
    # Whole counts: each side is at most one count short, which bounds the yaw.
    yaw_error = (config.encoder_m_per_count_left + config.encoder_m_per_count_right) / TRACK
    assert odom.yaw == pytest.approx(math.pi / 2, abs=yaw_error)
    assert (odom.x, odom.y) == (pytest.approx(2.0, abs=0.05), pytest.approx(1.0, abs=0.05))


def recording(lines):
    return calibration.load_recording(
        json.dumps({"t": t, "fields": protocol.parse_feedback(m)}) for t, m in lines)


def test_ugv_calibrate_recovers_the_scales_that_were_set():
    config = Config(bursts=False)  # as the sim procedure records
    straight = calibration.solve_straight(
        recording(drive(config, [(3.0, 0, 0), (10.0, 0.2, 0), (2.0, 0, 0)], seed=4)),
        2.0, commanded=0.2)
    turn = calibration.solve_turn(
        recording(drive(config, [(3.0, 0, 0), (4 * math.pi, 0, 0.5), (2.0, 0, 0)],
                        seed=5, start=(5.0, 5.0))),
        360.0, m_per_count=(straight["encoders"]["odl"]["m_per_count"],
                            straight["encoders"]["odr"]["m_per_count"]))
    params, _ = calibration.driver_parameters([straight, turn])
    assert params["encoder_m_per_count_left"] == pytest.approx(
        config.encoder_m_per_count_left, rel=0.01)
    assert params["encoder_m_per_count_right"] == pytest.approx(
        config.encoder_m_per_count_right, rel=0.01)
    # Each side's travel is at most one count short.
    track_error = (config.encoder_m_per_count_left + config.encoder_m_per_count_right) / (
        2 * math.pi)
    assert params["odom_track_width"] == pytest.approx(TRACK, abs=track_error)
    assert params["accel_m_s2_per_count"] == pytest.approx(config.accel_m_s2_per_count, rel=0.002)
    assert params["gyro_rad_s_per_count"] == pytest.approx(config.gyro_rad_s_per_count, rel=0.01)
    for axis in "xyz":
        assert params[f"gyro_bias_{axis}"] == pytest.approx(
            getattr(config, f"gyro_bias_{axis}"), abs=0.5)
