import json
import math
import pytest

from ugv_turret.sim import project_person
from ugv_turret.tracker import Detection, TurretConfig, TurretTracker, select_target


def test_config_rejects_out_of_envelope_limits():
    with pytest.raises(ValueError):
        TurretConfig(pan_min_deg=-200.0)
    with pytest.raises(ValueError):
        TurretConfig(pan_max_deg=200.0)
    with pytest.raises(ValueError):
        TurretConfig(tilt_min_deg=-40.0)
    with pytest.raises(ValueError):
        TurretConfig(tilt_max_deg=100.0)
    with pytest.raises(ValueError):
        TurretConfig(pan_min_deg=10.0, pan_max_deg=90.0)
    with pytest.raises(ValueError):
        TurretConfig(max_speed_deg_s=0.0)
    with pytest.raises(ValueError):
        TurretConfig(deadband=0.2, lock_error=0.1)
    with pytest.raises(ValueError):
        TurretConfig(led_locked=300)
    with pytest.raises(ValueError):
        TurretConfig(pan_sign=2.0)


def test_disarmed_does_not_move_or_light_led():
    tr = TurretTracker()
    assert tr.armed is False
    cmd = tr.step([Detection(cx=0.9, cy=0.1, w=0.2, h=0.4, score=0.9)], dt=0.1, now=1.0)
    assert cmd.mode == "disarmed"
    assert cmd.pan_deg == 0.0 and cmd.tilt_deg == 0.0 and cmd.led_head == 0 and cmd.locked is False


def test_proportional_direction_and_sign_flips():
    # Target to the right (cx > 0.5) and above (cy < 0.5) -> +pan, +tilt
    tr = TurretTracker()
    tr.arm()
    cmd = tr.step([Detection(cx=0.8, cy=0.2, w=0.2, h=0.4, score=0.9)], dt=0.1, now=1.0)
    assert cmd.pan_deg > 0.0 and cmd.tilt_deg > 0.0
    assert cmd.mode == "tracking" and cmd.locked is False and cmd.led_head == tr.cfg.led_searching

    # Flipped signs invert motion cleanly
    tr_flip = TurretTracker(TurretConfig(pan_sign=-1.0, tilt_sign=-1.0))
    tr_flip.arm()
    cmd2 = tr_flip.step([Detection(cx=0.8, cy=0.2, w=0.2, h=0.4, score=0.9)], dt=0.1, now=1.0)
    assert cmd2.pan_deg < 0.0 and cmd2.tilt_deg < 0.0


def test_deadband_holds_steady_and_brightens_led_on_lock():
    tr = TurretTracker()
    tr.arm()
    cmd = tr.step([Detection(cx=0.52, cy=0.48, w=0.2, h=0.4, score=0.95)], dt=0.1, now=1.0)
    assert cmd.pan_deg == 0.0 and cmd.tilt_deg == 0.0
    assert cmd.locked is True and cmd.mode == "locked" and cmd.led_head == tr.cfg.led_locked


def test_hard_angle_and_slew_rate_limits_never_exceeded():
    cfg = TurretConfig(pan_min_deg=-45.0, pan_max_deg=45.0, tilt_min_deg=-15.0, tilt_max_deg=30.0, max_speed_deg_s=40.0)
    tr = TurretTracker(cfg)
    tr.arm()
    prev_pan, prev_tilt = 0.0, 0.0
    dt = 0.1
    for i in range(80):
        cmd = tr.step([Detection(cx=0.98, cy=0.02, w=0.2, h=0.4, score=0.9)], dt=dt, now=i * dt)
        assert abs(cmd.pan_deg - prev_pan) <= cfg.max_speed_deg_s * dt + 1e-6
        assert abs(cmd.tilt_deg - prev_tilt) <= cfg.max_speed_deg_s * dt + 1e-6
        assert cfg.pan_min_deg <= cmd.pan_deg <= cfg.pan_max_deg
        assert cfg.tilt_min_deg <= cmd.tilt_deg <= cfg.tilt_max_deg
        prev_pan, prev_tilt = cmd.pan_deg, cmd.tilt_deg
    assert cmd.pan_deg == pytest.approx(45.0)
    assert cmd.tilt_deg == pytest.approx(30.0)


def test_target_loss_holds_then_smoothly_centres_and_dims_led():
    cfg = TurretConfig(lost_center_sec=2.0, max_speed_deg_s=50.0)
    tr = TurretTracker(cfg)
    tr.arm()
    # Drive turret off-centre
    for i in range(25):
        tr.step([Detection(cx=0.85, cy=0.2, w=0.2, h=0.4, score=0.9)], dt=0.1, now=i * 0.1)
    off_pan, off_tilt = tr.pan_deg, tr.tilt_deg
    assert off_pan > 10.0 and off_tilt > 5.0

    # Within grace window -> searching, holds angle
    c1 = tr.step([], dt=0.1, now=3.0)
    assert c1.mode == "searching" and c1.pan_deg == pytest.approx(off_pan) and c1.led_head == cfg.led_searching

    # Past lost_center_sec -> centering back to (0, effective_home_tilt_deg), LED idle (0)
    t = 4.6
    for _ in range(40):
        c2 = tr.step([], dt=0.1, now=t)
        t += 0.1
    assert c2.mode == "idle" and c2.pan_deg == 0.0 and c2.tilt_deg == pytest.approx(cfg.effective_home_tilt_deg) and c2.led_head == 0


def test_home_tilt_defaults_to_40_and_clamps_to_tight_envelope():
    default_cfg = TurretConfig()
    assert default_cfg.home_tilt_deg == 40.0
    assert default_cfg.tilt_max_deg == 45.0
    assert default_cfg.effective_home_tilt_deg == 40.0

    # Tight +-5 deg smoke-test envelope clamps effective home tilt safely to +5 deg
    tight = TurretConfig(pan_min_deg=-5.0, pan_max_deg=5.0, tilt_min_deg=-5.0, tilt_max_deg=5.0)
    assert tight.effective_home_tilt_deg == 5.0
    tr = TurretTracker(tight)
    tr.arm()
    for i in range(20):
        cmd = tr.step([], dt=0.1, now=i * 0.1)
        assert -5.0 <= cmd.tilt_deg <= 5.0
    assert cmd.tilt_deg == pytest.approx(5.0) and cmd.mode == "idle"


def test_stop_immediately_disarms_centres_and_turns_led_off():
    tr = TurretTracker()
    tr.arm()
    for i in range(15):
        tr.step([Detection(cx=0.85, cy=0.2, w=0.2, h=0.4, score=0.9)], dt=0.1, now=i * 0.1)
    assert tr.pan_deg > 5.0
    stopped = tr.stop()
    assert tr.armed is False
    assert stopped.mode == "stopped" and stopped.pan_deg == 0.0 and stopped.tilt_deg == 0.0 and stopped.led_head == 0


def test_detection_to_dict_coerces_float_like_types_for_json():
    """Guard against numpy scalar types from OpenCV detectMultiScale breaking json.dumps."""
    class _FakeNpFloat:
        def __init__(self, v):
            self._v = v
        def __float__(self):
            return float(self._v)
        def __round__(self, n=None):
            return self  # mimics numpy.float64 returning numpy.float64 from round()

    d = Detection(cx=_FakeNpFloat(0.51234), cy=_FakeNpFloat(0.49), w=_FakeNpFloat(0.2), h=_FakeNpFloat(0.3), score=_FakeNpFloat(0.85))
    encoded = json.dumps(d.to_dict())
    assert json.loads(encoded) == {"cx": 0.5123, "cy": 0.49, "w": 0.2, "h": 0.3, "score": 0.85, "label": "person"}


def test_select_target_picks_largest_valid_person():
    dets = [
        Detection(cx=0.2, cy=0.5, w=0.05, h=0.1, score=0.9),
        Detection(cx=0.7, cy=0.5, w=0.3, h=0.6, score=0.8),
        Detection(cx=0.5, cy=0.5, w=0.5, h=0.8, score=0.1),  # below min_score
        Detection(cx=float("nan"), cy=0.5, w=0.5, h=0.8, score=0.99),
    ]
    best = select_target(dets, min_score=0.4)
    assert best is not None and best.cx == pytest.approx(0.7)


def test_two_minute_simulated_person_walk_stays_locked_and_within_limits():
    """Milestone 5 & Done-when gate: 2-minute simulated person walk around the rover."""
    cfg = TurretConfig()
    tr = TurretTracker(cfg)
    tr.arm()
    dt = 0.1
    locked_ticks = 0
    total_ticks = 1200  # 120 seconds

    for k in range(total_ticks):
        t = k * dt
        person_pan = 70.0 * math.sin(t * 0.35)
        person_tilt = 10.0 + 12.0 * math.sin(t * 0.25)
        det = project_person(person_pan, person_tilt, tr.pan_deg, tr.tilt_deg, present=True)
        cmd = tr.step([det] if det else [], dt, t)
        assert cfg.pan_min_deg <= cmd.pan_deg <= cfg.pan_max_deg
        assert cfg.tilt_min_deg <= cmd.tilt_deg <= cfg.tilt_max_deg
        assert 0 <= cmd.led_head <= 255
        if cmd.locked:
            locked_ticks += 1
            assert cmd.led_head == cfg.led_locked

    # Turret should achieve lock for the vast majority of the 2-minute walk.
    assert locked_ticks / total_ticks > 0.85

    # Stop works immediately at the end of the run.
    stopped = tr.stop()
    assert stopped.pan_deg == 0.0 and stopped.tilt_deg == 0.0 and stopped.led_head == 0 and not tr.armed


def test_frozen_or_repeated_camera_frame_never_slews_to_pan_limit():
    """Regression test for Claude Code's PR #17 review: a frozen frame with an off-centre face must not keep panning."""
    from ugv_turret.node import DEFAULT_MAX_FRAME_AGE_SEC, classify_camera_frame

    assert classify_camera_frame(None, None, 0, -1, 1.0) == ("none", 0.0)
    tr = TurretTracker()
    tr.arm()

    frame = object()
    frame_time = 1.0
    seq = 1
    last_seq = -1
    off_centre = [Detection(cx=0.70, cy=0.50, w=0.2, h=0.2, score=0.9)]

    # First tick at t=1.0 processes the fresh frame once: one small pan step (~4.2 deg)
    fstate, _ = classify_camera_frame(frame, frame_time, seq, last_seq, now=1.0)
    assert fstate == "new"
    last_seq = seq
    cmd = tr.step(off_centre, dt=0.1, now=1.0)
    pan_after_one_frame = cmd.pan_deg
    assert 0.0 < pan_after_one_frame < 10.0

    # Camera freezes (seq stays 1, frame_time stays 1.0) across 10 seconds at 10 Hz:
    for k in range(1, 100):
        now = 1.0 + k * 0.1
        fstate, age = classify_camera_frame(frame, frame_time, seq, last_seq, now=now)
        if fstate == "repeat":
            # Same fresh frame: skipped (never double-integrated)
            assert age <= DEFAULT_MAX_FRAME_AGE_SEC
            continue
        assert fstate == "stalled"
        cmd = tr.step([], dt=0.1, now=now)
        assert cmd.mode != "tracking"
        assert cmd.pan_deg <= pan_after_one_frame + 1e-6

    # After lost_center_sec, the turret returns cleanly to home (pan=0, tilt=40) instead of +90!
    assert cmd.mode == "idle"
    assert cmd.pan_deg == pytest.approx(0.0)
    assert cmd.tilt_deg == pytest.approx(40.0)

