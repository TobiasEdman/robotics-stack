import math

import pytest

from ugv_turret.tracker import Detection
from ugv_follow.controller import (
    HW_MAX_SPEED,
    FollowConfig,
    FollowController,
    estimate_distance_m,
    front_min_m,
    safe_speed_limit,
)

CFG = FollowConfig()


def person_at(dist_m: float, cx: float = 0.5) -> Detection:
    w = CFG.fx_px * CFG.person_width_m / dist_m / CFG.image_width_px
    return Detection(cx=cx, cy=0.5, w=w, h=min(0.95, w * 3.2), score=0.9, label="person")


def armed_ctl(cfg: FollowConfig = CFG) -> FollowController:
    c = FollowController(cfg)
    c.arm()
    return c


def run(ctl, target, pan, front, steps, dt=0.1, scan_age=0.05, t0=0.0):
    cmd = None
    for i in range(steps):
        cmd = ctl.step(target, pan, front, scan_age, t0 + i * dt, dt)
    return cmd


def test_config_rejects_unsafe_values():
    with pytest.raises(ValueError):
        FollowConfig(max_speed=0.9)
    with pytest.raises(ValueError):
        FollowConfig(max_speed=0.0)
    with pytest.raises(ValueError):
        FollowConfig(follow_dist_m=0.5)
    with pytest.raises(ValueError):
        FollowConfig(max_turn=2.0)
    with pytest.raises(ValueError):
        FollowConfig(override_speed=0.7)
    assert FollowConfig().max_speed == 0.60 and HW_MAX_SPEED == 0.80


def test_disarmed_never_moves():
    c = FollowController(CFG)
    cmd = c.step(person_at(5.0), 0.0, None, 0.05, 0.0, 0.1)
    assert (cmd.linear, cmd.angular, cmd.mode) == (0.0, 0.0, "disarmed")


def test_far_person_reaches_but_never_exceeds_speed_cap_and_ramps():
    c = armed_ctl()
    prev = 0.0
    peak = 0.0
    for i in range(60):
        cmd = c.step(person_at(6.0), 0.0, None, 0.05, i * 0.1, 0.1)
        assert cmd.linear <= CFG.max_speed + 1e-9
        assert cmd.linear - prev <= max(CFG.max_accel * 0.1, CFG.min_drive_speed) + 1e-9
        prev = cmd.linear
        peak = max(peak, cmd.linear)
    assert peak == pytest.approx(0.60)


def test_distance_estimate_from_width():
    assert estimate_distance_m(person_at(2.0), CFG) == pytest.approx(2.0, rel=0.01)
    face = Detection(cx=0.5, cy=0.5, w=CFG.fx_px * CFG.face_width_m / 1.5 / CFG.image_width_px, h=0.1, label="face")
    assert estimate_distance_m(face, CFG) == pytest.approx(1.5, rel=0.01)
    assert estimate_distance_m(Detection(cx=0.5, cy=0.5, w=0.001, h=0.1), CFG) is None


def test_holds_inside_band_and_never_reverses_when_too_close():
    c = armed_ctl()
    assert run(c, person_at(1.25), 0.0, None, 20).linear == 0.0
    assert run(c, person_at(0.6), 0.0, None, 20).linear == 0.0


def test_turns_towards_turret_pan_with_right_sign_and_limits():
    c = armed_ctl()
    right = run(c, person_at(2.0, 0.7), +30.0, None, 5)  # turret pointing right -> turn right (negative z)
    assert right.angular < 0.0 and abs(right.angular) <= CFG.max_turn
    left = run(armed_ctl(), person_at(2.0, 0.3), -30.0, None, 5)
    assert left.angular > 0.0
    assert run(armed_ctl(), person_at(2.0), 1.0, None, 5).angular == 0.0  # inside pan deadband


def test_forward_speed_scales_down_when_turret_is_far_off_axis():
    straight = run(armed_ctl(), person_at(4.0), 0.0, None, 40).linear
    turned = run(armed_ctl(), person_at(4.0), 50.0, None, 40).linear
    assert turned < straight * 0.5
    assert run(armed_ctl(), person_at(4.0), 70.0, None, 40).linear == 0.0


def test_lidar_guard_limits_speed_and_hard_stops():
    assert safe_speed_limit(None, CFG) == HW_MAX_SPEED
    assert safe_speed_limit(CFG.stop_dist_m, CFG) == 0.0
    assert safe_speed_limit(CFG.stop_dist_m - 0.1, CFG) == 0.0
    # from the limit speed, reacting then braking at brake_decel stops exactly at stop_dist
    d = 1.0
    v = safe_speed_limit(d, CFG)
    assert v * CFG.reaction_s + v * v / (2 * CFG.brake_decel) == pytest.approx(d - CFG.stop_dist_m)

    c = armed_ctl()
    cmd = run(c, person_at(6.0), 0.0, 0.45, 30)
    assert cmd.linear <= safe_speed_limit(0.45, CFG) + 1e-9
    cmd = run(c, person_at(6.0), 0.0, 0.30, 5, t0=10.0)
    assert cmd.linear == 0.0 and cmd.mode == "blocked"


def test_stale_or_missing_scan_blocks_forward_motion():
    c = armed_ctl()
    assert run(c, person_at(6.0), 0.0, None, 20, scan_age=2.0).linear == 0.0
    c2 = armed_ctl()
    assert c2.step(person_at(6.0), 0.0, None, None, 0.0, 0.1).linear == 0.0


def test_target_loss_coasts_briefly_then_brakes_to_zero():
    c = armed_ctl()
    run(c, person_at(6.0), 0.0, None, 40)
    assert c._v > 0.4
    t = 4.0
    speeds = []
    for k in range(15):
        cmd = c.step(None, 0.0, None, 0.05, t + k * 0.1, 0.1)
        speeds.append(cmd.linear)
    assert speeds[-1] == 0.0
    assert cmd.mode == "searching"
    # decel is bounded (no instant jump from cruise to zero)
    assert all(a - b <= CFG.max_decel * 0.1 + 1e-9 for a, b in zip([0.6] + speeds, speeds))


def test_voice_stop_overrides_following_until_follow_me():
    c = armed_ctl()
    run(c, person_at(6.0), 0.0, None, 40)
    c.stop()
    cmd = c.step(person_at(6.0), 0.0, None, 0.05, 5.0, 0.1)
    assert cmd.linear == 0.0 and cmd.mode == "hold"
    assert run(c, person_at(6.0), 0.0, None, 30, t0=5.1).linear == 0.0  # still held
    c.follow()
    assert run(c, person_at(6.0), 0.0, None, 30, t0=9.0).linear > 0.0


def test_voice_manual_override_is_timed_slow_limited_and_leaves_following_paused():
    c = armed_ctl()
    c.manual(0.9, 0.0, now=0.0)  # asks for 0.9: clipped to override_speed
    cmd = c.step(person_at(1.2), 0.0, None, 0.05, 0.1, 0.1)
    assert cmd.mode == "manual" and cmd.linear == pytest.approx(CFG.override_speed)
    cmd = c.step(person_at(6.0), 0.0, 0.5, 0.05, 0.2, 0.1)  # obstacle limit still applies
    assert cmd.linear <= safe_speed_limit(0.5, CFG) + 1e-9
    after = c.step(person_at(6.0), 0.0, None, 0.05, CFG.override_sec + 0.5, 0.1)
    assert after.linear == 0.0 and after.mode == "hold"
    c.manual(0.0, 5.0, now=10.0)
    assert c.step(None, 0.0, None, 0.05, 10.1, 0.1).angular == pytest.approx(CFG.override_turn)


def test_faster_slower_stay_in_bounds():
    c = armed_ctl()
    for _ in range(10):
        c.slower()
    assert c.speed_cap == pytest.approx(CFG.min_speed_cap)
    for _ in range(20):
        c.faster()
    assert c.speed_cap == pytest.approx(CFG.max_speed)
    c.slower()
    c.slower()
    assert run(c, person_at(6.0), 0.0, None, 60).linear <= c.speed_cap + 1e-9


def test_front_min_uses_forward_offset_and_ignores_rear_mast():
    # 360 rays at 1 degree; forward is at scan angle -90 deg (= 270 deg)
    n = 360
    inc = math.radians(1.0)
    ranges = [5.0] * n
    ranges[270] = 0.8  # straight ahead
    ranges[0] = 0.3  # to the side (scan 0 deg = rover +90 deg): must not count
    ranges[90] = 0.05  # closer than near_ignore (mast)
    assert front_min_m(0.0, inc, ranges, CFG) == pytest.approx(0.8)
    assert front_min_m(0.0, inc, [5.0] * n, CFG) == pytest.approx(5.0)
    assert front_min_m(0.0, inc, [float("inf")] * n, CFG) is None
