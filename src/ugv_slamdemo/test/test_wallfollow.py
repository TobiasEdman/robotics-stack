import math
import random

import pytest

from ugv_slamdemo import sim2d
from ugv_slamdemo.wallfollow import WallFollowConfig, step

ROVER_RADIUS = 0.15  # about half the rover's diagonal


def run(world, pose, cfg, seconds=200.0, dt=0.1, noise_m=0.0, seed=1):
    rng = random.Random(seed)
    clear, yaw_total, modes, traj = [], 0.0, [], []
    for _ in range(int(seconds / dt)):
        a0, inc, rr = sim2d.scan(world, pose, cfg.forward_offset_deg, cfg.angle_sign, noise_m=noise_m, rng=rng)
        cmd = step(a0, inc, rr, cfg)
        assert 0.0 <= cmd.linear <= cfg.max_speed + 1e-9
        assert abs(cmd.angular) <= cfg.max_turn + 1e-9
        new = sim2d.drive(pose, cmd.linear, cmd.angular, dt)
        yaw_total += new.yaw - pose.yaw
        pose = new
        clear.append(sim2d.clearance(world, pose))
        modes.append(cmd.mode)
        traj.append((pose.x, pose.y))
    return clear, yaw_total, modes, traj


def test_parallel_to_right_wall_goes_straight():
    cfg = WallFollowConfig()
    world = sim2d.box(0, 0, 5, 2)
    a0, inc, rr = sim2d.scan(world, sim2d.Pose(-2, -2 + cfg.target_m, 0.0))
    cmd = step(a0, inc, rr, cfg)
    assert cmd.mode == "follow" and abs(cmd.angular) < 0.05 and cmd.linear > 0.9 * cfg.max_speed


def test_too_close_turns_away_too_far_turns_towards():
    cfg = WallFollowConfig()
    world = sim2d.box(0, 0, 5, 2)
    close = step(*sim2d.scan(world, sim2d.Pose(-2, -2 + 0.25, 0.0)), cfg)
    far = step(*sim2d.scan(world, sim2d.Pose(-2, -2 + 0.80, 0.0)), cfg)
    assert close.angular > 0  # left, away from the right wall
    assert far.angular < 0  # right, towards it


def test_left_wall_is_the_mirror_image():
    cfg = WallFollowConfig(side="left")
    world = sim2d.box(0, 0, 5, 2)
    close = step(*sim2d.scan(world, sim2d.Pose(-2, 2 - 0.25, 0.0)), cfg)
    assert close.angular < 0  # right, away from the left wall


def test_obstacle_in_front_stops_and_turns_away_from_wall():
    cfg = WallFollowConfig()
    world = sim2d.box(0, 0, 5, 2) + sim2d.box(-1.65, -1.5, 0.05, 0.4)  # post 0.30 m ahead
    cmd = step(*sim2d.scan(world, sim2d.Pose(-2, -2 + cfg.target_m, 0.0)), cfg)
    assert cmd.mode == "turn" and cmd.linear == 0.0 and cmd.angular > 0


def test_open_space_searches_curving_towards_the_wall_side():
    cfg = WallFollowConfig()
    world = sim2d.box(0, 0, 6, 6)
    cmd = step(*sim2d.scan(world, sim2d.Pose(0, 0, 0.0)), cfg)
    assert cmd.mode == "search" and cmd.linear > 0 and cmd.angular < 0


def test_end_of_a_wall_swings_round_it():
    cfg = WallFollowConfig()
    # A wall on the right that ends just behind the rover (a door frame).
    world = sim2d.box(0, 0, 6, 6) + [((-3.0, -0.45), (-0.2, -0.45))]
    cmd = step(*sim2d.scan(world, sim2d.Pose(0, 0, 0.0)), cfg)
    assert cmd.mode == "find" and cmd.linear > 0 and cmd.angular < 0
    assert cmd.linear / abs(cmd.angular) == pytest.approx(cfg.target_m, rel=0.01)  # swing radius


def test_something_inside_the_body_margin_is_avoided_first():
    cfg = WallFollowConfig()
    world = sim2d.box(0, 0, 6, 6) + sim2d.box(0.1, 0.25, 0.03, 0.03)  # chair leg front-left, 0.2 m away
    cmd = step(*sim2d.scan(world, sim2d.Pose(0, 0, 0.0)), cfg)
    assert cmd.mode == "avoid" and cmd.linear == 0.0 and cmd.angular < 0  # turn right, away from it


def test_office_floor_for_fifteen_minutes_without_touching_anything():
    cfg = WallFollowConfig()
    clear, _, modes, traj = run(sim2d.office_world(), sim2d.Pose(4.0, -4 + cfg.target_m, 0.0), cfg,
                                seconds=900, noise_m=0.01)
    assert min(clear) > ROVER_RADIUS, f"came within {min(clear):.2f} m of a wall"
    assert any(y > 0.5 and x < 0 for x, y in traj) and any(y > 0.5 and x > 0 for x, y in traj), "missed a room"


def test_empty_scan_does_not_crash_and_is_bounded():
    cfg = WallFollowConfig()
    cmd = step(-math.pi, 2 * math.pi / 360, [math.inf] * 360, cfg)
    assert cmd.linear <= cfg.max_speed and abs(cmd.angular) <= cfg.max_turn


def test_rear_mast_is_ignored():
    cfg = WallFollowConfig()
    ranges = [math.inf] * 360
    # LiDAR angle 90 deg = rover rear (offset -90): the mast at 4 cm
    for i in range(265, 276):
        ranges[i] = 0.04
    cmd = step(-math.pi, 2 * math.pi / 360, ranges, cfg)
    assert cmd.mode == "search"  # treated as open space, not as an obstacle


def test_bad_config_is_rejected():
    with pytest.raises(ValueError):
        WallFollowConfig(side="up")
    with pytest.raises(ValueError):
        WallFollowConfig(front_stop_m=1.0, front_slow_m=0.5)


@pytest.mark.parametrize("noise_m", [0.0, 0.02])
def test_full_lap_of_a_room_without_hitting_anything(noise_m):
    cfg = WallFollowConfig()
    world = sim2d.box(0, 0, 3, 2)
    clear, yaw_total, modes, _ = run(world, sim2d.Pose(-1.0, -2 + cfg.target_m, 0.0), cfg, seconds=220, noise_m=noise_m)
    assert min(clear) > ROVER_RADIUS, f"came within {min(clear):.2f} m of a wall"
    # Inside a room, keeping the wall on the right means going round anticlockwise.
    assert yaw_total > 2 * math.pi, "did not go all the way round"
    settled = clear[100:]
    near_target = sum(1 for c in settled if abs(c - cfg.target_m) < 0.15) / len(settled)
    assert near_target > 0.8


def test_goes_round_a_pillar_and_an_alcove():
    cfg = WallFollowConfig()
    # Room with a pillar sticking out of the bottom wall and an alcove in the right wall.
    world = sim2d.polygon([(-3, -2), (0, -2), (0, -1.2), (0.6, -1.2), (0.6, -2), (3, -2), (3, -0.5),
                           (3.8, -0.5), (3.8, 0.7), (3, 0.7), (3, 2), (-3, 2)])
    clear, yaw_total, modes, traj = run(world, sim2d.Pose(-2.0, -2 + cfg.target_m, 0.0), cfg, seconds=300)
    assert min(clear) > ROVER_RADIUS, f"came within {min(clear):.2f} m of a wall"
    assert yaw_total > 2 * math.pi
    assert any(0.0 < x < 0.6 and y > -1.2 for x, y in traj), "did not go over the pillar"
    assert any(x > 3.0 for x, _ in traj), "did not go into the alcove"


def test_something_close_behind_never_drives_into_something_in_front():
    # Gemini's finding on #12: rear obstacle inside the body margin + obstacle close in front.
    cfg = WallFollowConfig()
    world = sim2d.box(0, 0, 6, 6) + sim2d.box(-0.22, 0.0, 0.02, 0.02) + sim2d.box(0.32, 0.0, 0.02, 0.3)
    cmd = step(*sim2d.scan(world, sim2d.Pose(0, 0, 0.0)), cfg)
    assert cmd.linear == 0.0


def test_something_close_behind_with_a_clear_way_ahead_creeps_forward():
    cfg = WallFollowConfig()
    world = sim2d.box(0, 0, 6, 6) + sim2d.box(-0.22, 0.05, 0.02, 0.02)
    cmd = step(*sim2d.scan(world, sim2d.Pose(0, 0, 0.0)), cfg)
    assert cmd.mode == "avoid" and 0 < cmd.linear <= cfg.max_speed


def test_no_forward_motion_whenever_something_is_inside_front_stop():
    # Property check over random clutter: never move forward with an obstacle within front_stop_m ahead.
    import random as _r
    cfg = WallFollowConfig()
    rng = _r.Random(7)
    for _ in range(200):
        world = sim2d.box(0, 0, 4, 4)
        for _ in range(4):
            world += sim2d.box(rng.uniform(-0.8, 0.8), rng.uniform(-0.8, 0.8), 0.03, 0.03)
        a0, inc, rr = sim2d.scan(world, sim2d.Pose(0, 0, 0.0))
        cmd = step(a0, inc, rr, cfg)
        front = [r for i, r in enumerate(rr)
                 if abs(((math.degrees(a0 + i * inc) + 90 + 180) % 360) - 180) <= cfg.front_half_width_deg
                 and cfg.near_ignore_m <= r]
        if front and min(front) < cfg.front_stop_m:
            assert cmd.linear == 0.0, (cmd, min(front))
