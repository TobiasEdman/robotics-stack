import json
import math
import urllib.request

import pytest

from ugv_pong.detect import PongConfig, detect, find_player
from ugv_pong.sim import PAGE, PLAYER_RADIUS_M
from ugv_theremin.server import ThereminServer
from ugv_theremin.simscan import synth_scan


def scan(players, cfg=None, **kw):
    cfg = cfg or PongConfig()
    kw.setdefault("room_half_size_m", 3.5)
    return synth_scan(players, cfg, hand_radius_m=PLAYER_RADIUS_M, **kw)


def test_empty_room_has_no_players():
    cfg = PongConfig()
    msg = detect(scan([], cfg), cfg)
    assert msg["left"] is None and msg["right"] is None
    assert msg["points"]  # the room walls are still drawn


def test_players_on_each_side_are_found():
    cfg = PongConfig()
    msg = detect(scan([(0.5, 1.0), (-0.4, -1.2)], cfg), cfg)
    assert msg["left"]["y"] > 0 and msg["right"]["y"] < 0
    assert msg["left"]["paddle"] == pytest.approx(0.5, abs=0.06)
    assert msg["right"]["paddle"] == pytest.approx(-0.4, abs=0.06)


def test_walking_forward_moves_the_paddle_up():
    cfg = PongConfig()
    back = find_player(scan([(-0.6, 1.0)], cfg), cfg.left_sector_deg, cfg)
    fwd = find_player(scan([(0.6, 1.0)], cfg), cfg.left_sector_deg, cfg)
    assert fwd.paddle > 0 > back.paddle


def test_paddle_is_clamped_at_the_court_ends():
    cfg = PongConfig(court_half_m=0.5)
    p = find_player(scan([(1.2, 1.0)], cfg), cfg.left_sector_deg, cfg)
    assert p.paddle == 1.0


def test_player_too_close_or_too_far_is_ignored():
    cfg = PongConfig()
    assert find_player(scan([(0.0, 0.2)], cfg), cfg.left_sector_deg, cfg) is None  # leaning over the rover
    assert find_player(scan([(0.0, 3.0)], cfg), cfg.left_sector_deg, cfg) is None  # out in the room


def test_player_in_front_does_not_count():
    cfg = PongConfig()
    msg = detect(scan([(1.0, 0.0)], cfg), cfg)
    assert msg["left"] is None and msg["right"] is None


def test_nearest_person_wins_and_is_not_averaged_with_a_second():
    cfg = PongConfig()
    p = find_player(scan([(0.5, 0.8), (-0.7, 2.0)], cfg), cfg.left_sector_deg, cfg)
    assert p.paddle == pytest.approx(0.5, abs=0.08)


def test_a_few_stray_points_are_not_a_player():
    from ugv_theremin.mapping import Scan, lidar_to_rover_deg

    cfg = PongConfig()
    n = 360
    inc = 2 * math.pi / n
    angle_min = -math.pi
    ranges = [math.inf] * n
    # Place min_points - 1 (2) adjacent returns in the left sector (rover +90, +91 deg).
    for rover_deg in (90.0, 91.0):
        lidar_deg = rover_deg / cfg.angle_sign + cfg.forward_offset_deg
        idx = round((math.radians(lidar_deg) - angle_min) / inc) % n
        assert cfg.left_sector_deg[0] <= lidar_to_rover_deg(angle_min + idx * inc, cfg) <= cfg.left_sector_deg[1]
        ranges[idx] = 1.0
    s = Scan(angle_min=angle_min, angle_increment=inc, ranges=ranges)
    assert find_player(s, cfg.left_sector_deg, cfg) is None
    # Adding a 3rd adjacent return crosses min_points and detects a player.
    idx3 = round((math.radians(92.0 / cfg.angle_sign + cfg.forward_offset_deg) - angle_min) / inc) % n
    ranges[idx3] = 1.0
    p = find_player(s, cfg.left_sector_deg, cfg)
    assert p is not None and p.points == 3


def test_scattered_points_in_sector_are_not_a_player():
    from ugv_theremin.mapping import Scan

    cfg = PongConfig()
    n = 360
    inc = 2 * math.pi / n
    angle_min = -math.pi
    ranges = [math.inf] * n
    # Four points in the left sector, each > cluster_m (0.35 m) apart.
    for rover_deg, dist in ((30.0, 1.0), (65.0, 1.5), (105.0, 1.0), (145.0, 1.8)):
        lidar_deg = rover_deg / cfg.angle_sign + cfg.forward_offset_deg
        idx = round((math.radians(lidar_deg) - angle_min) / inc) % n
        ranges[idx] = dist
    s = Scan(angle_min=angle_min, angle_increment=inc, ranges=ranges)
    assert find_player(s, cfg.left_sector_deg, cfg) is None


def test_stray_closer_return_does_not_hide_player():
    cfg = PongConfig()
    s = scan([(0.4, 1.4)], cfg)
    # Inject one closer stray return at (0.0, 0.5) (rover +90 deg) in front of the player.
    lidar_deg = 90.0 / cfg.angle_sign + cfg.forward_offset_deg
    idx = round((math.radians(lidar_deg) - s.angle_min) / s.angle_increment) % len(s.ranges)
    s.ranges[idx] = 0.5
    p = find_player(s, cfg.left_sector_deg, cfg)
    assert p is not None
    assert p.paddle == pytest.approx(0.4, abs=0.08)


def test_wide_wall_in_sector_is_rejected():
    cfg = PongConfig()
    # A square room with half-size 1.5 m puts flat walls inside [near_m, far_m].
    s = synth_scan([], cfg, hand_radius_m=PLAYER_RADIUS_M, room_half_size_m=1.5)
    assert find_player(s, cfg.left_sector_deg, cfg) is None
    assert find_player(s, cfg.right_sector_deg, cfg) is None


def test_bad_config_is_rejected():
    with pytest.raises(ValueError):
        PongConfig(near_m=3.0, far_m=1.0)
    with pytest.raises(ValueError):
        PongConfig(court_half_m=0)


def test_message_is_json_ready():
    cfg = PongConfig()
    json.dumps(detect(scan([(0.2, 1.0)], cfg), cfg))


def test_server_serves_the_pong_page_and_config():
    cfg = PongConfig()
    srv = ThereminServer(cfg, "127.0.0.1", 0, on_hands=lambda h: None, page=PAGE)
    srv.start()
    try:
        page = urllib.request.urlopen(f"http://127.0.0.1:{srv.port}/", timeout=5).read().decode()
        assert "LiDAR Pong" in page
        conf = json.loads(urllib.request.urlopen(f"http://127.0.0.1:{srv.port}/config", timeout=5).read())
        assert conf["sim"] is True and conf["far_m"] == cfg.far_m
        resp = urllib.request.urlopen(f"http://127.0.0.1:{srv.port}/events", timeout=5)
        srv.publish(detect(scan([(0.3, 1.0)], cfg), cfg))
        line = b""
        while not line.startswith(b"data: "):
            line = resp.readline()
        assert json.loads(line[6:])["left"]["paddle"] > 0
        resp.close()
    finally:
        srv.stop()
