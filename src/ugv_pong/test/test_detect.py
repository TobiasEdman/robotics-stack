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
    cfg = PongConfig()
    n = 360
    ranges = [math.inf] * n
    ranges[0] = 1.0  # one stray return on the left (LiDAR angle -180 = rover +90)
    from ugv_theremin.mapping import Scan

    s = Scan(angle_min=-math.pi, angle_increment=2 * math.pi / n, ranges=ranges)
    assert find_player(s, cfg.left_sector_deg, cfg) is None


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
