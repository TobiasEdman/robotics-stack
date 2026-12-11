"""Tests for the calibration solvers and ``ugv_calibrate``.

The recordings are synthetic: a rover model with known scales is sampled
at the ESP32's 20 Hz, written as ``ugv_calibrate record`` writes them, and
the solvers must recover the scales to within one encoder count. No ROS.
"""
from __future__ import annotations

import json
import math
import random
import sys
import types
from pathlib import Path

import pytest

# Make the package importable when running pytest outside colcon.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ugv_driver import calibrate, calibration  # noqa: E402
from ugv_driver.calibration import CalibrationError  # noqa: E402

RATE_HZ = 20.0
# The still IMU readings the rover sent on 2026-11-05.
ACCEL = {"ax": 98, "ay": -64, "az": 8440}
GYRO_BIAS = {"gx": -26, "gy": 12, "gz": 3}
MAG = {"mx": -118, "my": 1, "mz": 964}


def sample(i, t, **fields):
    """One sample's fields: the still IMU with a little noise, then ``fields``."""
    noise = (-2, 1, 2, -1)[i % 4]
    base = {"L": 0.0, "R": 0.0}
    base.update({k: v + noise for k, v in ACCEL.items()})
    base.update({k: v + noise // 2 for k, v in GYRO_BIAS.items()})
    base.update(MAG)
    base["v"] = 1086
    base.update(fields)
    return {"t": t, "fields": base}


def lines(records):
    return [json.dumps(r) for r in records]


def straight_run(*, still_s=2.0, move_s=8.0, tail_s=1.0, speed=0.25,
                 m_per_count=(0.0100, 0.0104), speed_unit=(1.0, 1.0),
                 start=(1000, -500), jolt=500, t0=5000.0):
    """A straight drive: still, ``speed`` m/s for ``move_s``, still again.

    The feedback L/R alternate between 0 and twice the speed, as the rover's
    did on 2026-11-05, so only their average is the speed. For the first
    0.3 s of the motion the gyro reads ``jolt`` more on every axis, before
    the encoders have counted enough to show the motion.
    """
    records = []
    n = int((still_s + move_s + tail_s) * RATE_HZ) + 1
    for i in range(n):
        t = i / RATE_HZ
        x = speed * min(max(t - still_s, 0.0), move_s)
        moving = still_s < t <= still_s + move_s
        fields = {}
        sides = zip(("odl", "odr"), ("L", "R"), m_per_count, speed_unit, start)
        for key, side, k, unit, s0 in sides:
            fields[key] = s0 + int(x / k + math.copysign(1e-9, k))
            fields[side] = (2 * speed / unit) if moving and i % 2 else 0.0
        rec = sample(i, t0 + t, **fields)
        if still_s < t <= still_s + 0.3:
            for key in GYRO_BIAS:
                rec["fields"][key] += jolt
        records.append(rec)
    return records


def turn_run(*, still_s=2.0, rate=0.5, angle=2 * math.pi, tail_s=1.0,
             gyro_scale=0.0010653, track=0.30, m_per_count=(0.0100, 0.0104),
             axes=None, ramp_s=0.0, t0=100.0):
    """An in-place turn by ``angle`` rad at ``rate`` rad/s, still before and after.

    ``axes`` weights the rotation over the gyro axes, all of it on gz by
    default; a tilted IMU shares it. The rate rises linearly over
    ``ramp_s`` at the start, so the gyro shows the turn before the
    encoders count it.
    """
    axes = axes or {"gz": 1.0}
    records = []
    turn_s = angle / rate + ramp_s / 2
    n = int((still_s + turn_s + tail_s) * RATE_HZ) + 1
    for i in range(n):
        t = i / RATE_HZ
        tt = min(max(t - still_s, 0.0), turn_s)
        if tt < ramp_s:
            theta, omega = rate * tt * tt / (2 * ramp_s), rate * tt / ramp_s
        else:
            theta, omega = rate * (tt - ramp_s / 2), rate
        turning = still_s < t <= still_s + turn_s
        wheel = track / 2 * theta
        fields = {"odl": int(-wheel / m_per_count[0] - 1e-9),
                  "odr": int(wheel / m_per_count[1] + 1e-9)}
        rec = sample(i, t0 + t, **fields)
        if turning:
            for key, weight in axes.items():
                rec["fields"][key] += weight * omega / gyro_scale
        records.append(rec)
    return records


def mag_circle(*, offset=(-300.0, 140.0), radius=420.0, degrees=360.0, n=240):
    records = []
    for i in range(n):
        psi = math.radians(degrees * i / (n - 1))
        records.append({"t": 10.0 + i / RATE_HZ, "fields": {
            "mx": offset[0] + radius * math.cos(psi),
            "my": offset[1] + radius * math.sin(psi),
            "mz": 964 + (i % 3) - 1,
        }})
    return records


def load(records, **kwargs):
    return calibration.load_recording(lines(records), **kwargs)


# --- record lines ------------------------------------------------------------

def test_record_line_keeps_numbers_and_their_types():
    line = calibration.record_line(
        12.5, [("L", "0.19"), ("odl", "26"), ("x", "nan"), ("y", "abc"), ("z", "inf")])
    record = json.loads(line)
    assert record == {"t": 12.5, "fields": {"L": 0.19, "odl": 26}}
    assert type(record["fields"]["odl"]) is int


def test_record_lines_load_back():
    raw = [("L", "0.0"), ("odl", "3"), ("odr", "4")]
    samples = calibration.load_recording(
        [calibration.record_line(1.0, raw), "", calibration.record_line(1.05, raw)])
    assert [s.t for s in samples] == [1.0, 1.05]
    assert samples[1].fields == {"L": 0.0, "odl": 3, "odr": 4}
    assert samples[1].line == 3


# --- loading -----------------------------------------------------------------

@pytest.mark.parametrize("bad, reason", [
    ("{not json", "line 2: not JSON"),
    ('{"t": 1.1}', "line 2: expected"),
    ('{"t": "1.1", "fields": {}}', "line 2: expected"),
    ('{"t": 1.1, "fields": {"odl": "26"}}', "line 2: odl is not a finite number"),
    ('{"t": 1.1, "fields": {"odl": true}}', "line 2: odl is not a finite number"),
    ('{"t": 0.9, "fields": {}}', "line 2: the stamp does not advance"),
    ('{"t": 1.0, "fields": {}}', "line 2: the stamp does not advance"),
    ('{"t": 1.6, "fields": {}}', "line 2: 0.600 s since the previous message"),
])
def test_load_refuses_a_broken_recording(bad, reason):
    with pytest.raises(CalibrationError, match=reason):
        calibration.load_recording(['{"t": 1.0, "fields": {}}', bad])


def test_load_refuses_fewer_than_two_messages():
    with pytest.raises(CalibrationError, match="fewer than two"):
        calibration.load_recording(['{"t": 1.0, "fields": {}}', ""])


@pytest.mark.parametrize("gap", [0.0, -1.0, math.nan])
def test_load_refuses_a_bad_gap_limit(gap):
    with pytest.raises(CalibrationError, match="gap limit"):
        calibration.load_recording(['{"t": 1.0, "fields": {}}'], max_gap_s=gap)


def test_load_gap_limit_is_a_parameter():
    samples = calibration.load_recording(
        ['{"t": 1.0, "fields": {}}', '{"t": 1.6, "fields": {}}'], max_gap_s=1.0)
    assert len(samples) == 2


# --- straight run ------------------------------------------------------------

def test_straight_recovers_the_encoder_scales():
    result = calibration.solve_straight(load(straight_run()), 2.0)
    for key, true in (("odl", 0.0100), ("odr", 0.0104)):
        enc = result["encoders"][key]
        assert abs(enc["m_per_count"] - true) / true <= enc["resolution"], (key, enc)
        assert enc["counts_per_m"] == pytest.approx(1 / enc["m_per_count"])
    assert result["encoders"]["odl"]["delta_counts"] == 200
    assert result["encoders"]["odr"]["delta_counts"] == 192
    assert result["encoders"]["left_right_difference"] == pytest.approx(8 / 196)
    assert result["distance_m"] == 2.0
    assert result["recording"]["samples"] == 221
    assert result["recording"]["rate_hz"] == pytest.approx(RATE_HZ)


def test_straight_derives_the_feedback_speed_unit():
    result = calibration.solve_straight(load(straight_run(speed_unit=(1.0, 0.01))), 2.0)
    assert result["speed_feedback"]["L"]["m_s_per_unit"] == pytest.approx(1.0, rel=0.02)
    assert result["speed_feedback"]["R"]["m_s_per_unit"] == pytest.approx(0.01, rel=0.02)


def test_straight_compares_the_speed_with_the_command():
    result = calibration.solve_straight(load(straight_run()), 2.0, commanded=0.5)
    motion = result["motion"]
    assert motion["duration_s"] == pytest.approx(8.0, abs=0.5)
    assert motion["steady_speed_m_s"] == pytest.approx(0.25, rel=0.03)
    assert motion["commanded"] == 0.5
    assert motion["m_s_per_command_unit"] == pytest.approx(0.5, rel=0.03)


def test_straight_without_a_command_leaves_the_ratio_out():
    motion = calibration.solve_straight(load(straight_run()), 2.0)["motion"]
    assert motion["commanded"] is None and motion["m_s_per_command_unit"] is None


def test_straight_derives_the_still_imu():
    still = calibration.solve_straight(load(straight_run()), 2.0)["still"]
    norm = math.sqrt(sum(v * v for v in ACCEL.values()))
    # The encoders first change at 2.05 s, so 2.0 s is the last message at
    # their start values; the segment ends 0.5 s before it, within one
    # message, and the jolt at the start stays out of the gyro bias.
    assert 1.5 - 1 / RATE_HZ - 1e-6 < still["duration_s"] < 1.5
    assert still["accel"]["counts_per_g"] == pytest.approx(norm, rel=1e-3)
    assert still["accel"]["m_s2_per_count"] == pytest.approx(9.80665 / norm, rel=1e-3)
    assert still["accel"]["up_axis"] == "+az"
    for key, bias in GYRO_BIAS.items():
        assert still["gyro"]["bias"][key] == pytest.approx(bias, abs=1)
        assert still["gyro"]["std"][key] < 2


def test_straight_reports_a_counter_that_counts_down():
    result = calibration.solve_straight(
        load(straight_run(m_per_count=(-0.0100, 0.0104))), 2.0)
    assert result["encoders"]["odl"]["m_per_count"] == pytest.approx(-0.01)
    assert any("odl falls" in note for note in result["notes"])


def test_straight_backwards_takes_a_negative_distance():
    result = calibration.solve_straight(
        load(straight_run(m_per_count=(-0.0100, -0.0104))), -2.0)
    assert result["encoders"]["odl"]["m_per_count"] == pytest.approx(0.01)
    assert not any("falls" in note for note in result["notes"])


def test_straight_with_a_short_still_segment_skips_the_imu():
    result = calibration.solve_straight(load(straight_run(still_s=0.5)), 2.0)
    assert result["still"] is None
    assert any("still" in note for note in result["notes"])


def test_straight_ignores_jitter_at_rest_and_a_nudge_in_the_tail():
    records = straight_run(tail_s=30.0)
    for i, rec in enumerate(records[:40]):
        rec["fields"]["odl"] += i % 2
    for rec in records[600:]:
        rec["fields"]["odr"] += 1
    result = calibration.solve_straight(load(records), 2.0, commanded=0.25)
    assert result["still"] is not None
    assert result["motion"]["duration_s"] == pytest.approx(8.0, abs=0.5)
    assert result["motion"]["m_s_per_command_unit"] == pytest.approx(1.0, rel=0.03)


def test_straight_refuses_a_second_motion_in_the_tail():
    # A 10-count nudge 20 s after the run would add 5 % to odr's count.
    records = straight_run(tail_s=30.0)
    for rec in records[600:]:
        rec["fields"]["odr"] += 10
    with pytest.raises(CalibrationError, match="moved again"):
        calibration.solve_straight(load(records), 2.0, commanded=0.25)


def test_turn_refuses_a_second_motion_in_the_tail():
    records = turn_run(tail_s=30.0)
    for rec in records[-200:]:
        rec["fields"]["odl"] -= 10
        rec["fields"]["odr"] += 10
    with pytest.raises(CalibrationError, match="moved again"):
        calibration.solve_turn(load(records), 360.0)


@pytest.mark.parametrize("solve", [
    lambda: calibration.solve_straight(load(straight_run()[:136]), 1.2),
    lambda: calibration.solve_turn(load(turn_run()[:200]), 200.0),
])
def test_refuses_a_recording_stopped_while_the_rover_moved(solve):
    with pytest.raises(CalibrationError, match="after the rover stands still"):
        solve()


def test_straight_refuses_a_run_that_paused():
    # A 0.6 s deadman stop at half the travel (4.0 s: 0.5 of 1.0 m).
    records = straight_run(move_s=4.0)
    before, after = records[:81], records[81:]
    held = [{"t": before[-1]["t"] + (k + 1) / RATE_HZ,
             "fields": dict(before[-1]["fields"], L=0.0, R=0.0)} for k in range(12)]
    after = [dict(r, t=r["t"] + 0.6) for r in after]
    with pytest.raises(CalibrationError, match="did not drive steadily"):
        calibration.solve_straight(load(before + held + after), 1.0)


def test_straight_reports_how_steady_the_run_was():
    motion = calibration.solve_straight(load(straight_run()), 2.0)["motion"]
    assert abs(motion["speed_change"]) < 0.05


def test_straight_refuses_encoders_that_are_not_counts():
    records = straight_run()
    records[50]["fields"]["odl"] += 0.5
    with pytest.raises(CalibrationError, match="odl is not a whole count"):
        calibration.solve_straight(load(records), 2.0)


def test_straight_refuses_a_rover_that_did_not_move():
    with pytest.raises(CalibrationError, match="did not move"):
        calibration.solve_straight(load(straight_run(speed=0.0)), 2.0)


def test_straight_refuses_a_short_run():
    with pytest.raises(CalibrationError, match="drive further"):
        calibration.solve_straight(load(straight_run(move_s=0.4)), 0.1)


def test_straight_refuses_a_counter_reset():
    records = straight_run()
    for rec in records[120:]:
        rec["fields"]["odl"] -= 1100
    with pytest.raises(CalibrationError, match="odl jumped .* reset"):
        calibration.solve_straight(load(records), 2.0)


def test_straight_refuses_a_missing_encoder():
    records = straight_run()
    del records[30]["fields"]["odr"]
    with pytest.raises(CalibrationError, match="odr is missing on line 31"):
        calibration.solve_straight(load(records), 2.0)


@pytest.mark.parametrize("distance", [0.0, math.nan, math.inf])
def test_straight_refuses_a_bad_distance(distance):
    with pytest.raises(CalibrationError, match="distance"):
        calibration.solve_straight(load(straight_run()), distance)


def test_straight_refuses_a_zero_command():
    with pytest.raises(CalibrationError, match="commanded"):
        calibration.solve_straight(load(straight_run()), 2.0, commanded=0.0)


def test_straight_reports_a_speed_that_stayed_zero():
    records = straight_run()
    for rec in records:
        rec["fields"]["R"] = 0.0
    result = calibration.solve_straight(load(records), 2.0)
    assert result["speed_feedback"]["R"]["m_s_per_unit"] is None
    assert any("R stayed 0" in note for note in result["notes"])


# --- turn --------------------------------------------------------------------

def test_turn_recovers_the_gyro_scale_and_axis():
    result = calibration.solve_turn(load(turn_run()), 360.0)
    gyro = result["gyro"]
    assert gyro["axis"] == "gz"
    assert gyro["rad_s_per_count"] == pytest.approx(0.0010653, rel=0.01)
    assert gyro["deg_s_per_count"] == pytest.approx(math.degrees(0.0010653), rel=0.01)
    assert gyro["bias"]["gz"] == pytest.approx(3, abs=1)
    assert gyro["tilt_deg"] < 1
    assert "track_width_m" not in result
    assert any("--m-per-count" in note for note in result["notes"])


def test_turn_derives_the_track_width_from_the_encoder_scales():
    result = calibration.solve_turn(load(turn_run()), 360.0, m_per_count=(0.0100, 0.0104))
    assert result["track_width_m"] == pytest.approx(0.30, rel=0.02)
    assert result["wheel_travel_m"]["left"] < 0 < result["wheel_travel_m"]["right"]


def test_turn_reports_a_gyro_axis_that_points_down():
    result = calibration.solve_turn(load(turn_run(gyro_scale=-0.0010653)), 360.0)
    assert result["gyro"]["rad_s_per_count"] == pytest.approx(-0.0010653, rel=0.01)
    assert any("gz points down" in note for note in result["notes"])


def test_turn_clockwise_takes_a_negative_angle():
    result = calibration.solve_turn(load(turn_run(gyro_scale=-0.0010653)), -360.0)
    assert result["gyro"]["rad_s_per_count"] == pytest.approx(0.0010653, rel=0.01)


def test_turn_refuses_a_short_still_segment():
    with pytest.raises(CalibrationError, match="still"):
        calibration.solve_turn(load(turn_run(still_s=0.5)), 360.0)


def test_turn_refuses_a_straight_drive_for_the_track_width():
    with pytest.raises(CalibrationError, match="not a turn in place"):
        calibration.solve_turn(load(straight_run()), 360.0, m_per_count=(0.0100, 0.0104))


def test_turn_scale_holds_for_a_slow_start():
    gyro = calibration.solve_turn(load(turn_run(ramp_s=1.5)), 360.0)["gyro"]
    assert gyro["bias"]["gz"] == pytest.approx(3, abs=1)
    assert gyro["rad_s_per_count"] == pytest.approx(0.0010653, rel=0.005)


def test_turn_survives_a_count_that_settles_at_rest():
    # odl settles by one count at 0.25 s and stays there.
    records = turn_run()
    for rec in records[5:]:
        rec["fields"]["odl"] -= 1
    result = calibration.solve_turn(load(records), 360.0)
    assert result["still"]["samples"] >= 20
    assert result["gyro"]["rad_s_per_count"] == pytest.approx(0.0010653, rel=0.005)


def test_turn_survives_two_counts_settling_at_rest():
    # Pairs held 1.2 s, 0.9 s and 0.9 s before the turn: the first is held
    # longest, but the rover stood still throughout.
    records = turn_run(still_s=3.0)
    for rec in records:
        if rec["t"] - 100.0 >= 1.2:
            rec["fields"]["odl"] -= 1
        if rec["t"] - 100.0 >= 2.1:
            rec["fields"]["odr"] -= 1
    result = calibration.solve_turn(load(records), 360.0)
    assert result["still"]["samples"] >= 40
    assert result["gyro"]["rad_s_per_count"] == pytest.approx(0.0010653, rel=0.005)


def test_turn_window_covers_a_slow_end():
    # At 0.15 rad/s the last 2 % of the travel takes 0.84 s, more than the
    # 0.5 s margin after a tolerance-based end.
    gyro = calibration.solve_turn(load(turn_run(rate=0.15)), 360.0)["gyro"]
    assert gyro["rad_s_per_count"] == pytest.approx(0.0010653, rel=0.005)


def test_turn_ignores_a_small_bump_held_in_the_tail():
    # 2 s after the stop the rover is bumped by 0.067 rad (one count per
    # side, under the tolerance) and stays there until the recorder stops.
    records = turn_run(tail_s=10.0)
    stop = next(i for i, r in enumerate(records) if r["t"] > 100.0 + 2.0 + 2 * math.pi / 0.5)
    for rec in records[stop + 40:]:
        rec["fields"]["odl"] -= 1
        rec["fields"]["odr"] += 1
    for rec in records[stop + 40:stop + 43]:
        rec["fields"]["gz"] += 0.067 / 0.15 / 0.0010653
    gyro = calibration.solve_turn(load(records), 360.0)["gyro"]
    assert gyro["rad_s_per_count"] == pytest.approx(0.0010653, rel=0.005)


def test_turn_scale_holds_for_a_slightly_tilted_imu():
    tilt = math.radians(9)
    records = turn_run(axes={"gz": math.cos(tilt), "gx": math.sin(tilt)})
    gyro = calibration.solve_turn(load(records), 360.0)["gyro"]
    assert gyro["tilt_deg"] == pytest.approx(9, abs=0.5)
    assert gyro["rad_s_per_count"] == pytest.approx(0.0010653, rel=0.005)


def test_turn_refuses_a_rotation_shared_between_two_axes():
    tilt = math.radians(45)
    records = turn_run(axes={"gz": math.cos(tilt), "gx": math.sin(tilt)})
    with pytest.raises(CalibrationError, match="tilted by 45 degrees"):
        calibration.solve_turn(load(records), 360.0)


def test_turn_ignores_a_nudge_in_a_long_tail():
    records = turn_run(tail_s=60.0)
    records[-300]["fields"]["gz"] += 20000
    gyro = calibration.solve_turn(load(records), 360.0)["gyro"]
    assert gyro["rad_s_per_count"] == pytest.approx(0.0010653, rel=0.01)


def test_turn_refuses_an_angle_against_the_wheels():
    with pytest.raises(CalibrationError, match="counter-clockwise is a positive angle"):
        calibration.solve_turn(load(turn_run()), -360.0, m_per_count=(0.0100, 0.0104))


@pytest.mark.parametrize("scales", [(math.nan, 0.0104), (0.0, 0.0104)])
def test_turn_refuses_bad_encoder_scales(scales):
    with pytest.raises(CalibrationError, match="encoder scales"):
        calibration.solve_turn(load(turn_run()), 360.0, m_per_count=scales)


def test_turn_refuses_a_zero_angle():
    with pytest.raises(CalibrationError, match="angle"):
        calibration.solve_turn(load(turn_run()), 0.0)


# --- magnetometer ------------------------------------------------------------

def test_mag_recovers_the_hard_iron_offset():
    result = calibration.solve_mag(load(mag_circle()))
    assert result["horizontal_axes"] == ["mx", "my"]
    assert result["vertical_axis"] == "mz"
    assert result["offset"]["mx"] == pytest.approx(-300.0, abs=4)
    assert result["offset"]["my"] == pytest.approx(140.0, abs=4)
    assert result["radius"] == pytest.approx(420.0, abs=4)
    assert result["axis_ratio"] == pytest.approx(1.0, abs=0.01)
    assert result["vertical_mean"] == pytest.approx(964, abs=1)
    assert result["heading_sweep_deg"] == pytest.approx(360.0, abs=2)
    assert any("mz" in note and "tilt" in note for note in result["notes"])


def test_mag_offset_survives_one_spike():
    # Near heading 0, where mx peaks, so the spike stretches mx's range by
    # 200 and would move a range-midpoint offset by 100.
    records = mag_circle()
    records[1]["fields"]["mx"] += 200
    result = calibration.solve_mag(load(records))
    assert result["offset"]["mx"] == pytest.approx(-300.0, abs=0.02 * 420)
    assert result["offset"]["my"] == pytest.approx(140.0, abs=0.02 * 420)


def test_mag_axis_ratio_ignores_a_still_segment():
    circle = mag_circle()
    head = [{"t": circle[0]["t"] - (60 - k) / RATE_HZ, "fields": dict(circle[0]["fields"])}
            for k in range(60)]
    result = calibration.solve_mag(load(head + circle))
    assert result["axis_ratio"] == pytest.approx(1.0, abs=0.02)
    assert not any("soft-iron" in note for note in result["notes"])


def test_mag_refuses_less_than_a_full_turn():
    with pytest.raises(CalibrationError, match="turned only"):
        calibration.solve_mag(load(mag_circle(degrees=180.0)))


def test_mag_refuses_a_still_rover_whose_noise_covers_every_angle():
    rng = random.Random(7)
    records = mag_circle(radius=0.0)
    for rec in records:
        rec["fields"]["mx"] += rng.uniform(-3, 3)
        rec["fields"]["my"] += rng.uniform(-3, 3)
    # Either refusal is right for a rover that did not turn.
    with pytest.raises(CalibrationError, match="not on a circle|turned only"):
        calibration.solve_mag(load(records))


def test_mag_refuses_a_rover_that_did_not_turn():
    with pytest.raises(CalibrationError, match="did not turn"):
        calibration.solve_mag(load(mag_circle(radius=0.0)))


# --- ugv_calibrate -----------------------------------------------------------

def write(tmp_path, records, name="run.jsonl"):
    path = tmp_path / name
    path.write_text("\n".join(lines(records)) + "\n", encoding="utf-8")
    return str(path)


def test_cli_straight_prints_json(tmp_path, capsys):
    path = write(tmp_path, straight_run())
    assert calibrate.main(["straight", path, "--distance-m", "2.0", "--commanded", "0.25"]) == 0
    result = json.loads(capsys.readouterr().out)
    assert result["manoeuvre"] == "straight"
    assert result["motion"]["commanded"] == 0.25
    assert result["encoders"]["odl"]["delta_counts"] == 200


def test_cli_turn_takes_the_encoder_scales(tmp_path, capsys):
    path = write(tmp_path, turn_run())
    assert calibrate.main(["turn", path, "--angle-deg", "360",
                           "--m-per-count", "0.0100", "0.0104"]) == 0
    assert json.loads(capsys.readouterr().out)["track_width_m"] == pytest.approx(0.30, rel=0.02)


def test_cli_mag(tmp_path, capsys):
    assert calibrate.main(["mag", write(tmp_path, mag_circle())]) == 0
    assert json.loads(capsys.readouterr().out)["manoeuvre"] == "mag"


def test_cli_exits_1_with_the_reason(tmp_path, capsys):
    path = write(tmp_path, straight_run(speed=0.0))
    assert calibrate.main(["straight", path, "--distance-m", "2.0"]) == 1
    captured = capsys.readouterr()
    assert captured.out == ""
    assert "ugv_calibrate: " in captured.err and "did not move" in captured.err


def test_cli_reports_a_missing_recording(tmp_path, capsys):
    assert calibrate.main(["mag", str(tmp_path / "none.jsonl")]) == 1
    assert "cannot read" in capsys.readouterr().err


def test_cli_record_refuses_an_existing_file_before_ros(tmp_path, capsys, monkeypatch):
    path = write(tmp_path, mag_circle())
    before = Path(path).read_bytes()
    monkeypatch.setitem(sys.modules, "rclpy", None)  # any import of ROS fails
    assert calibrate.main(["record", path]) == 1
    assert "exists" in capsys.readouterr().err
    assert Path(path).read_bytes() == before


def test_cli_record_without_ros_leaves_no_file(tmp_path, capsys, monkeypatch):
    path = tmp_path / "new.jsonl"
    monkeypatch.setitem(sys.modules, "rclpy", None)
    monkeypatch.delitem(sys.modules, "ugv_driver.recorder", raising=False)
    assert calibrate.main(["record", str(path)]) == 1
    assert "record needs ROS" in capsys.readouterr().err
    assert not path.exists()


def fake_recorder(monkeypatch, record):
    module = types.ModuleType("ugv_driver.recorder")
    module.record = record
    monkeypatch.setitem(sys.modules, "ugv_driver.recorder", module)


LINE = '{"t":1.0,"fields":{"odl":26}}\n'


def test_cli_record_keeps_what_was_written_when_interrupted(tmp_path, monkeypatch):
    def record(out, topic, duration, ros_args):
        out.write(LINE)
        raise KeyboardInterrupt  # a second Ctrl-C while ROS shuts down

    fake_recorder(monkeypatch, record)
    path = tmp_path / "run.jsonl"
    with pytest.raises(KeyboardInterrupt):
        calibrate.main(["record", str(path)])
    assert path.read_text(encoding="utf-8") == LINE


def test_cli_record_reports_what_it_wrote(tmp_path, monkeypatch, capsys):
    def record(out, topic, duration, ros_args):
        assert topic == "/ugv_driver/feedback/raw" and duration == 2.0
        out.write(LINE * 2)
        return 2

    fake_recorder(monkeypatch, record)
    path = tmp_path / "run.jsonl"
    assert calibrate.main(["record", str(path), "--duration", "2"]) == 0
    assert "2 messages written" in capsys.readouterr().err
    assert path.read_text(encoding="utf-8") == LINE * 2


def test_cli_record_removes_an_empty_file(tmp_path, monkeypatch, capsys):
    fake_recorder(monkeypatch, lambda out, topic, duration, ros_args: 0)
    path = tmp_path / "run.jsonl"
    assert calibrate.main(["record", str(path), "--duration", "1"]) == 1
    assert "no message arrived" in capsys.readouterr().err
    assert not path.exists()


def test_cli_turn_refuses_a_nan_scale(tmp_path, capsys):
    path = write(tmp_path, turn_run())
    assert calibrate.main(["turn", path, "--angle-deg", "360",
                           "--m-per-count", "nan", "0.0104"]) == 1
    assert "encoder scales" in capsys.readouterr().err


def test_cli_usage_error_exits_2(capsys):
    with pytest.raises(SystemExit) as exit_:
        calibrate.main(["straight", "x.jsonl"])
    assert exit_.value.code == 2


def test_cli_keeps_ros_args_away_from_its_own_options(tmp_path, capsys):
    path = write(tmp_path, mag_circle())
    assert calibrate.main(["mag", path, "--ros-args", "-r", "__ns:=/x"]) == 0
    assert json.loads(capsys.readouterr().out)["manoeuvre"] == "mag"
