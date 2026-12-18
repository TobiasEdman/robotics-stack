import math
import random

from ugv_slamdemo import sim2d
from ugv_slamdemo.liteslam import LiteSlam, LiteSlamConfig, scan_to_points
from ugv_slamdemo.wallfollow import WallFollowConfig, step


def test_standing_still_stays_put():
    slam = LiteSlam()
    world = sim2d.box(0, 0, 3, 2)
    rng = random.Random(1)
    for _ in range(20):
        a0, inc, rr = sim2d.scan(world, sim2d.Pose(0.5, 0.3, 0.2), noise_m=0.01, rng=rng)
        pose = slam.update(scan_to_points(a0, inc, rr, slam.cfg))
    assert math.hypot(pose[0], pose[1]) < 0.03 and abs(pose[2]) < math.radians(1.5)


def test_tracks_the_wall_follower_round_the_office_without_odometry():
    cfg = WallFollowConfig()
    world = sim2d.office_world()
    start = pose = sim2d.Pose(4.0, -4 + cfg.target_m, 0.0)
    slam = LiteSlam(LiteSlamConfig())
    rng = random.Random(3)
    worst = 0.0
    for k in range(int(180 / 0.1)):  # 3 minutes
        a0, inc, rr = sim2d.scan(world, pose, n_rays=450, max_range=8.0, noise_m=0.015, rng=rng)
        if k % 2 == 0:
            est = slam.update(scan_to_points(a0, inc, rr, slam.cfg))  # no motion hint at all
            true_xy = (pose.x - start.x, pose.y - start.y)
            worst = max(worst, math.hypot(est[0] - true_xy[0], est[1] - true_xy[1]))
        cmd = step(a0, inc, rr, cfg)
        pose = sim2d.drive(pose, cmd.linear, cmd.angular, 0.1)
    assert worst < 0.2, f"position error reached {worst:.2f} m"


def test_cropped_map_has_walls_and_free_space():
    slam = LiteSlam()
    world = sim2d.box(0, 0, 2, 1.5)
    a0, inc, rr = sim2d.scan(world, sim2d.Pose(0, 0, 0))
    slam.update(scan_to_points(a0, inc, rr, slam.cfg))
    w, h, ox, oy, data = slam.cropped()
    assert len(data) == w * h and 100 in data and 0 in data
    assert 3.5 < w * slam.cfg.resolution < 4.6  # about the room's 4 m width


def test_empty_first_scans_do_not_spoil_the_start():
    # Gemini's note on #13: a LiDAR spinning up can send empty scans first.
    slam = LiteSlam()
    for _ in range(3):
        assert slam.update([]) == (0.0, 0.0, 0.0)
    assert slam.scans == 0 and slam.cropped() is None
    world = sim2d.box(0, 0, 3, 2)
    a0, inc, rr = sim2d.scan(world, sim2d.Pose(0, 0, 0))
    slam.update(scan_to_points(a0, inc, rr, slam.cfg))
    slam.update(scan_to_points(a0, inc, rr, slam.cfg))
    assert slam.last_score > 0.5  # the map started from a real scan, so matching works


def test_reset_clears_map_and_allows_remapping():
    slam = LiteSlam()
    world = sim2d.box(0, 0, 2, 1.5)
    a0, inc, rr = sim2d.scan(world, sim2d.Pose(0.2, 0.1, 0.1))
    pts = scan_to_points(a0, inc, rr, slam.cfg)
    slam.update(pts)
    slam.update(pts, (0.1, 0.0, 0.0))
    assert slam.scans == 2 and slam.cropped() is not None
    slam.reset()
    assert slam.scans == 0 and slam.pose == (0.0, 0.0, 0.0) and slam.cropped() is None
    slam.update(pts)
    assert slam.scans == 1 and slam.cropped() is not None
