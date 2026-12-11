"""Unit tests for ``ugv_driver.kinematics`` skid-steer math."""
from __future__ import annotations

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ugv_driver.kinematics import saturate, twist_to_wheel_speeds  # noqa: E402

# Waveshare UGV Rover PT — Waveshare's track width for this rover.
TRACK = 0.172


def test_zero_twist_yields_zero_wheels():
    assert twist_to_wheel_speeds(0.0, 0.0, TRACK) == (0.0, 0.0)


def test_pure_forward_drives_both_wheels_equally():
    left, right = twist_to_wheel_speeds(0.5, 0.0, TRACK)
    assert left == 0.5
    assert right == 0.5


def test_pure_reverse():
    left, right = twist_to_wheel_speeds(-0.3, 0.0, TRACK)
    assert left == -0.3
    assert right == -0.3


def test_pure_ccw_rotation_left_back_right_forward():
    # angular_z > 0 -> CCW -> left wheel reverses, right wheel goes forward.
    left, right = twist_to_wheel_speeds(0.0, 1.0, TRACK)
    assert math.isclose(left, -TRACK / 2.0)
    assert math.isclose(right, TRACK / 2.0)


def test_pure_cw_rotation_is_mirror():
    left_ccw, right_ccw = twist_to_wheel_speeds(0.0, 1.0, TRACK)
    left_cw, right_cw = twist_to_wheel_speeds(0.0, -1.0, TRACK)
    assert left_cw == -left_ccw
    assert right_cw == -right_ccw


def test_arc_left_inner_slower_than_outer():
    # Forward + CCW yaw -> right wheel (outer) faster than left (inner).
    left, right = twist_to_wheel_speeds(0.5, 0.5, TRACK)
    assert right > left
    assert math.isclose(left, 0.5 - 0.5 * TRACK / 2.0)
    assert math.isclose(right, 0.5 + 0.5 * TRACK / 2.0)


def test_track_width_scales_yaw_contribution():
    # Doubling track width doubles each wheel's yaw-induced delta.
    _, r_narrow = twist_to_wheel_speeds(0.0, 1.0, TRACK)
    _, r_wide = twist_to_wheel_speeds(0.0, 1.0, TRACK * 2)
    assert math.isclose(r_wide, r_narrow * 2)


def test_saturate_passthrough_when_under_envelope():
    assert saturate(0.5, 0.3, max_speed=1.0) == (0.5, 0.3)


def test_saturate_zero_input_does_not_divide_by_zero():
    assert saturate(0.0, 0.0, max_speed=1.0) == (0.0, 0.0)


def test_saturate_scales_both_wheels_equally_when_one_exceeds():
    left, right = saturate(2.0, 1.0, max_speed=1.0)
    assert math.isclose(left, 1.0)
    assert math.isclose(right, 0.5)


def test_saturate_preserves_curvature_direction():
    # Negative + positive: both should keep their signs after saturation.
    left, right = saturate(-3.0, 1.5, max_speed=1.0)
    assert left < 0
    assert right > 0
    assert math.isclose(left, -1.0)
    assert math.isclose(right, 0.5)


def test_saturate_handles_symmetric_overshoot():
    left, right = saturate(2.0, 2.0, max_speed=1.0)
    assert math.isclose(left, 1.0)
    assert math.isclose(right, 1.0)


def test_saturated_top_speed_matches_documented_envelope():
    # Documented top speed: 1.3 m/s. Pure forward at 5 m/s should clip to 1.3.
    left, right = saturate(*twist_to_wheel_speeds(5.0, 0.0, TRACK), max_speed=1.3)
    assert math.isclose(left, 1.3)
    assert math.isclose(right, 1.3)
