import math

import pytest

from ugv_follow.controller import FollowConfig
from ugv_follow.sim_world import PERSON_R, World, lap_path, run

CFG = FollowConfig()


def test_two_minute_walk_keeps_distance_never_exceeds_cap_or_hits_anything():
    world, res = run(120.0, lap_path)
    assert res.max_speed <= CFG.max_speed + 1e-9
    assert res.max_speed > 0.45  # it really does use the speed budget when the person walks away
    assert res.min_front_driving >= CFG.stop_dist_m * 0.9  # never drove forward closer than the guard
    # (the person may walk up to a stopped rover; it cannot reverse, so total clearance is not asserted)
    assert res.min_person_dist > 0.0  # no overlap with the person
    after_lock = [d for t, d in res.dist_samples if t > 8.0]
    within = sum(1 for d in after_lock if 0.6 <= d <= 3.0) / len(after_lock)
    assert within > 0.93, f"only {within:.0%} of samples within 0.6-3.0 m"
    sorted_d = sorted(after_lock)
    assert 0.9 <= sorted_d[len(sorted_d) // 2] <= 1.9  # median close to the 1.2 m follow distance


def test_runs_at_cap_when_person_is_far_down_a_long_room():
    world = World(room=(-4.0, -3.0, 25.0, 3.0), rover=[-3.0, 0.0, 0.0], person=[3.0, 0.0])

    def walks_away(t):
        return min(3.0 + 0.55 * t, 22.0), 0.0, True

    _, res = run(25.0, walks_away, world=world)
    assert res.max_speed == pytest.approx(CFG.max_speed, abs=1e-6)
    assert res.min_front_driving >= CFG.stop_dist_m * 0.9


def test_stops_before_a_wall_even_if_person_keeps_walking_through_it():
    # person "walks" out of the room (ghost through wall): rover must stop at the wall guard
    world = World(room=(-4.0, -3.0, 4.0, 3.0), rover=[-3.0, 0.0, 0.0], person=[0.0, 0.0])

    def ghost(t):
        return min(0.0 + 0.6 * t, 12.0), 0.0, True

    w, res = run(40.0, ghost, world=world)
    assert res.min_front >= CFG.stop_dist_m * 0.95
    assert w.rover[0] < 4.0 - CFG.stop_dist_m * 0.95  # stopped short of the +x wall
    assert res.speeds[-1][1] == 0.0


def test_voice_stop_halts_within_half_a_second_then_follow_resumes():
    def straight(t):
        return min(1.0 + 0.5 * t, 3.5), 0.0, True

    script = {10.0: lambda ctl, t: ctl.stop(), 16.0: lambda ctl, t: ctl.follow()}
    world = World(room=(-4.0, -3.0, 25.0, 3.0), rover=[-3.0, 0.0, 0.0], person=[1.0, 0.0])

    def far_walker(t):
        return min(1.0 + 0.5 * t, 20.0), 0.0, True

    _, res = run(25.0, far_walker, voice_script=script, world=world)
    moving_before = [v for t, v, _ in res.speeds if 9.0 <= t < 10.0]
    assert max(moving_before) > 0.3
    right_after = [v for t, v, m in res.speeds if 10.5 <= t < 16.0]
    assert right_after and max(right_after) == 0.0
    assert any(m == "hold" for t, v, m in res.speeds if 10.5 <= t < 16.0)
    resumed = [v for t, v, _ in res.speeds if t > 17.0]
    assert max(resumed) > 0.3


def test_person_lost_means_rover_stops_and_does_not_wander():
    def vanishes(t):
        return (1.5 + 0.4 * t, 0.0, t < 6.0)

    world = World(room=(-4.0, -3.0, 25.0, 3.0), rover=[-3.0, 0.0, 0.0], person=[1.5, 0.0])
    w, res = run(15.0, vanishes, world=world)
    tail = [v for t, v, _ in res.speeds if t > 8.0]
    assert max(tail) == 0.0
    assert abs(w.rover[1]) < 0.5
