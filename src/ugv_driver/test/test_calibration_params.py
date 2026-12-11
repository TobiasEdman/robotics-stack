"""Tests for ugv_calibrate params: solver results to driver parameters.

The results come from the synthetic runs of test_calibration, solved as
on the floor, so the parameters must recover the generators' scales.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import pytest

# Make the package importable when running pytest outside colcon.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from test_calibration import load, straight_run, turn_run  # noqa: E402
from ugv_driver import calibrate, calibration  # noqa: E402
from ugv_driver.calibration import CalibrationError  # noqa: E402


def straight(**kwargs):
    return calibration.solve_straight(load(straight_run(**kwargs)), 2.0)


def turn(scales=(0.0100, 0.0104), **kwargs):
    return calibration.solve_turn(load(turn_run(**kwargs)), 360.0, m_per_count=scales)


def test_parameters_recover_the_generators_scales():
    params, notes = calibration.driver_parameters([straight(), turn()])
    assert list(params) == list(calibration.DRIVER_PARAMETERS)
    assert params["encoder_m_per_count_left"] == pytest.approx(0.0100, rel=0.01)
    assert params["encoder_m_per_count_right"] == pytest.approx(0.0104, rel=0.01)
    assert params["odom_track_width"] == pytest.approx(0.30, rel=0.02)
    assert params["gyro_rad_s_per_count"] == pytest.approx(0.0010653, rel=0.01)
    norm = math.sqrt(98 ** 2 + 64 ** 2 + 8440 ** 2)
    assert params["accel_m_s2_per_count"] == pytest.approx(9.80665 / norm, rel=1e-3)
    for axis, bias in (("x", -26), ("y", 12), ("z", 3)):
        assert params[f"gyro_bias_{axis}"] == pytest.approx(bias, abs=1)
    assert notes == []


def test_parameters_average_several_runs():
    runs = [straight(), straight(m_per_count=(0.0102, 0.0104)), turn((0.0101, 0.0104))]
    params, _ = calibration.driver_parameters(runs)
    assert params["encoder_m_per_count_left"] == pytest.approx(0.0101, rel=0.01)


def test_parameters_note_runs_that_disagree():
    runs = [straight(), straight(m_per_count=(0.0110, 0.0104)), turn((0.0105, 0.0104))]
    _, notes = calibration.driver_parameters(runs)
    assert any("odl" in n and "varies" in n for n in notes)


def test_parameters_take_the_gyro_scales_magnitude_and_note_a_flipped_axis():
    params, notes = calibration.driver_parameters(
        [straight(), turn(gyro_scale=-0.0010653)])
    assert params["gyro_rad_s_per_count"] == pytest.approx(0.0010653, rel=0.01)
    assert any("gz" in n and "points down" in n for n in notes)


def test_parameters_name_the_flipped_axis_the_turn_showed_on():
    params, notes = calibration.driver_parameters(
        [straight(), turn(gyro_scale=-0.0010653, axes={"gx": 1.0})])
    assert any("sensor's gx points down" in n for n in notes)


def test_turn_records_the_encoder_scales_it_was_solved_with():
    assert turn((0.0100, 0.0104))["m_per_count"] == [0.0100, 0.0104]


def test_parameters_rescale_a_turn_solved_with_other_encoder_scales():
    # The doc's example scales instead of the straight run's: the turn's
    # counts are the same, so its track width follows the runs' scales.
    turned = turn((0.0100, 0.0104))
    params, notes = calibration.driver_parameters(
        [straight(m_per_count=(0.0120, 0.0104)), turned])
    left = turned["wheel_travel_m"]["left"] / 0.0100 * params["encoder_m_per_count_left"]
    right = turned["wheel_travel_m"]["right"] / 0.0104 * params["encoder_m_per_count_right"]
    assert params["odom_track_width"] == pytest.approx(
        (right - left) / math.radians(360.0))
    assert any("rescaled" in n for n in notes)


def test_parameters_refuse_a_turn_without_its_encoder_scales():
    turned = dict(turn())
    del turned["m_per_count"]  # a result from before turns recorded them
    with pytest.raises(CalibrationError, match="--m-per-count"):
        calibration.driver_parameters([straight(), turned])


@pytest.mark.parametrize("runs, reason", [
    (lambda: [turn()], "straight run"),
    (lambda: [straight()], "turn"),
    (lambda: [straight(), calibration.solve_turn(load(turn_run()), 360.0)], "--m-per-count"),
    (lambda: [straight(), turn(), {"manoeuvre": "mag"}], "not a straight or turn"),
    (lambda: [straight(), straight(m_per_count=(-0.0100, 0.0104)), turn()], "changes sign"),
])
def test_parameters_refuse_what_they_cannot_use(runs, reason):
    with pytest.raises(CalibrationError, match=reason):
        calibration.driver_parameters(runs())


def test_parameters_need_a_still_segment():
    runs = [straight(still_s=0.5), calibration.solve_turn(
        load(turn_run()), 360.0, m_per_count=(0.0100, 0.0104))]
    runs[1] = dict(runs[1], still=None)
    with pytest.raises(CalibrationError, match="still"):
        calibration.driver_parameters(runs)


# --- the CLI -----------------------------------------------------------------

def save(tmp_path, name, result):
    path = tmp_path / name
    path.write_text(json.dumps(result), encoding="utf-8")
    return str(path)


def test_cli_params_writes_a_parameter_file(tmp_path, capsys):
    files = [save(tmp_path, "straight-1.json", straight()),
             save(tmp_path, "turn-1.json", turn())]
    out = tmp_path / "calibration.yaml"
    assert calibrate.main(["params", *files, "-o", str(out)]) == 0
    text = out.read_text(encoding="utf-8")
    assert "straight-1.json" in text and "turn-1.json" in text
    assert text.splitlines()[-9:-8] == ["  ros__parameters:"]
    assert "ugv_driver:\n  ros__parameters:\n    encoder_m_per_count_left: " in text
    assert "written to" in capsys.readouterr().err


def test_cli_params_file_loads_as_ros_parameters(tmp_path):
    yaml = pytest.importorskip("yaml")
    files = [save(tmp_path, "s.json", straight()), save(tmp_path, "t.json", turn())]
    out = tmp_path / "calibration.yaml"
    assert calibrate.main(["params", *files, "-o", str(out)]) == 0
    params = yaml.safe_load(out.read_text())["ugv_driver"]["ros__parameters"]
    assert set(params) == set(calibration.DRIVER_PARAMETERS)
    assert all(type(v) is float for v in params.values())


def test_cli_params_prints_without_an_output_file(tmp_path, capsys):
    files = [save(tmp_path, "s.json", straight()), save(tmp_path, "t.json", turn())]
    assert calibrate.main(["params", *files]) == 0
    assert "odom_track_width: " in capsys.readouterr().out


def test_cli_params_shows_its_notes_on_stderr_in_both_modes(tmp_path, capsys):
    files = [save(tmp_path, "s.json", straight()),
             save(tmp_path, "t.json", turn(gyro_scale=-0.0010653))]
    assert calibrate.main(["params", *files]) == 0
    captured = capsys.readouterr()
    assert "# NOTE: gz falls" in captured.out
    assert "note: gz falls" in captured.err


def test_cli_params_never_overwrites(tmp_path, capsys):
    files = [save(tmp_path, "s.json", straight()), save(tmp_path, "t.json", turn())]
    out = tmp_path / "calibration.yaml"
    out.write_text("keep", encoding="utf-8")
    assert calibrate.main(["params", *files, "-o", str(out)]) == 1
    assert "exists" in capsys.readouterr().err
    assert out.read_text(encoding="utf-8") == "keep"


def test_cli_params_refuses_a_file_that_is_not_a_result(tmp_path, capsys):
    bad = tmp_path / "bad.json"
    bad.write_text("{not json", encoding="utf-8")
    assert calibrate.main(["params", str(bad)]) == 1
    assert "bad.json" in capsys.readouterr().err
