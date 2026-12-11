"""Skid-steer differential kinematics for the UGV Rover.

Pure functions — no I/O, no rclpy. Inputs come from a ROS2 ``Twist``
message; outputs are left/right wheel linear speeds in m/s, ready to
hand to ``protocol.build_drive``.

Skid-steer model (6-wheel, treated as 2-track for ``cmd_vel`` purposes):

    L = linear_x - angular_z * track_width / 2
    R = linear_x + angular_z * track_width / 2

The firmware-side unit interpretation of the T=1 ``{L, R}`` payload
(true m/s vs. PWM-scaled) is unverified until hardware bringup. The
node documents this; ``kinematics.py`` returns m/s.
"""
from __future__ import annotations


def twist_to_wheel_speeds(
    linear_x: float,
    angular_z: float,
    track_width: float,
) -> tuple[float, float]:
    """Convert a 2D twist to (left, right) wheel linear speeds.

    Args:
        linear_x: forward velocity (m/s); positive = forward.
        angular_z: yaw rate (rad/s); positive = counter-clockwise (left turn).
        track_width: distance between left and right wheel centers (m).

    Returns:
        ``(left_speed, right_speed)`` in m/s.
    """
    half = track_width / 2.0
    left = linear_x - angular_z * half
    right = linear_x + angular_z * half
    return left, right


def saturate(
    left: float,
    right: float,
    max_speed: float,
) -> tuple[float, float]:
    """Symmetrically scale (left, right) so neither exceeds ``max_speed``.

    If either wheel exceeds ``max_speed`` in absolute value, both wheels
    are scaled by the same factor — preserving the commanded direction
    of curvature. If both already fit the envelope, returns unchanged.
    """
    peak = max(abs(left), abs(right))
    if peak <= max_speed or peak == 0.0:
        return left, right
    scale = max_speed / peak
    return left * scale, right * scale
