import math

import pytest

from ugv_theremin.mapping import (
    Scan,
    ThereminConfig,
    closeness,
    lidar_to_rover_deg,
    nearest_in_sector,
    note_name,
    play,
    snap_to_scale,
    wrap_deg,
)
from ugv_theremin.simscan import synth_scan


def scan_with(points_deg_m, n=360, cfg=None):
    """A scan in the LiDAR frame with returns at given rover-frame angles (1 degree per ray)."""
    cfg = cfg or ThereminConfig()
    ranges = [math.inf] * n
    angle_min = -math.pi
    inc = 2 * math.pi / n
    for rover_deg, r in points_deg_m:
        lidar_deg = rover_deg / cfg.angle_sign + cfg.forward_offset_deg
        i = round((math.radians(lidar_deg) - angle_min) / inc) % n
        ranges[i] = r
    return Scan(angle_min=angle_min, angle_increment=inc, ranges=ranges)


def test_wrap_deg():
    assert wrap_deg(190) == -170
    assert wrap_deg(-180) == 180
    assert wrap_deg(540) == 180
    assert wrap_deg(0) == 0


def test_default_forward_offset_maps_lidar_to_rover_frame():
    cfg = ThereminConfig()  # forward is LiDAR -90 degrees
    assert lidar_to_rover_deg(math.radians(-90), cfg) == pytest.approx(0)
    assert lidar_to_rover_deg(math.radians(0), cfg) == pytest.approx(90)  # left
    assert lidar_to_rover_deg(math.radians(180), cfg) == pytest.approx(-90)  # right


def test_angle_sign_flips_left_and_right():
    cfg = ThereminConfig(forward_offset_deg=0, angle_sign=-1)
    assert lidar_to_rover_deg(math.radians(30), cfg) == pytest.approx(-30)


def test_no_hand_is_silent():
    cfg = ThereminConfig()
    v = play(scan_with([], cfg=cfg), cfg)
    assert v.amp == 0 and v.freq_hz == 0 and v.note == ""


def test_single_spike_is_not_a_hand():
    cfg = ThereminConfig()
    v = play(scan_with([(-90, 0.3)], cfg=cfg), cfg)
    assert v.pitch_hand is None and v.amp == 0


def test_invalid_and_out_of_zone_returns_are_ignored():
    cfg = ThereminConfig()
    scan = scan_with([(-90, 0.05), (-91, 0.05), (-92, 0.9), (-93, 0.9)], cfg=cfg)  # too near, too far
    scan.ranges[0] = float("nan")
    scan.ranges[1] = 0.0
    assert nearest_in_sector(scan, cfg.pitch_sector_deg, cfg) is None


def test_rear_mast_never_plays():
    cfg = ThereminConfig()
    scan = synth_scan([], cfg)  # mast and room only
    v = play(scan, cfg)
    assert v.amp == 0 and v.pitch_hand is None and v.volume_hand is None


def test_closer_right_hand_plays_higher():
    cfg = ThereminConfig(scale="none")
    far = play(scan_with([(-90, 0.5), (-91, 0.5)], cfg=cfg), cfg)
    near = play(scan_with([(-90, 0.2), (-91, 0.2)], cfg=cfg), cfg)
    assert near.freq_hz > far.freq_hz > 0
    assert far.amp == 1.0  # no volume hand: full volume


def test_pitch_range_is_base_to_base_plus_octaves():
    cfg = ThereminConfig(scale="none")
    assert cfg.base_hz * 2 ** (cfg.octaves * closeness(cfg.far_m, cfg)) == pytest.approx(cfg.base_hz)
    assert cfg.base_hz * 2 ** (cfg.octaves * closeness(cfg.near_m, cfg)) == pytest.approx(cfg.base_hz * 4)


def test_left_hand_closer_is_quieter():
    cfg = ThereminConfig()
    right = [(-90, 0.3), (-91, 0.3)]
    loud = play(scan_with(right + [(90, 0.55), (91, 0.55)], cfg=cfg), cfg)
    quiet = play(scan_with(right + [(90, 0.15), (91, 0.15)], cfg=cfg), cfg)
    assert 1.0 >= loud.amp > quiet.amp >= 0.0


def test_left_hand_alone_is_silent():
    cfg = ThereminConfig()
    v = play(scan_with([(90, 0.3), (91, 0.3)], cfg=cfg), cfg)
    assert v.amp == 0 and v.volume_hand is not None


def test_front_and_back_do_not_play():
    cfg = ThereminConfig()
    v = play(scan_with([(0, 0.3), (1, 0.3), (180, 0.3), (179, 0.3)], cfg=cfg), cfg)
    assert v.pitch_hand is None and v.volume_hand is None


@pytest.mark.parametrize("freq", [220.0, 233.0, 300.0, 410.0, 600.0, 870.0])
def test_snap_lands_on_minor_pentatonic(freq):
    cfg = ThereminConfig(scale="minor_pentatonic", scale_root_hz=220.0)
    f = snap_to_scale(freq, cfg)
    semis = round(12 * math.log2(f / 220.0))
    assert 12 * math.log2(f / 220.0) == pytest.approx(semis)
    assert semis % 12 in (0, 3, 5, 7, 10)
    assert abs(12 * math.log2(f / freq)) <= 1.5


def test_snap_none_is_identity():
    assert snap_to_scale(301.7, ThereminConfig(scale="none")) == 301.7


def test_note_names():
    assert note_name(440.0) == "A4"
    assert note_name(220.0) == "A3"
    assert note_name(261.63) == "C4"


def test_bad_config_is_rejected():
    with pytest.raises(ValueError):
        ThereminConfig(scale="bagpipes")
    with pytest.raises(ValueError):
        ThereminConfig(near_m=0.5, far_m=0.2)


def test_voice_to_dict_is_json_ready():
    import json

    cfg = ThereminConfig()
    v = play(scan_with([(-90, 0.3), (-91, 0.3)], cfg=cfg), cfg)
    d = json.loads(json.dumps(v.to_dict()))
    assert d["pitch_hand"]["y"] < 0  # right side
    assert d["note"]
