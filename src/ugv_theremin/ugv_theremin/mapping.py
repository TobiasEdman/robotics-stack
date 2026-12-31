"""Turn a 2D LiDAR scan into theremin controls (pitch and volume).

Pure Python with no ROS dependency, so it runs and is tested on any machine.

Frames: the LiDAR reports angles in its own frame. The rover frame has 0 degrees
pointing forward and angles growing counter-clockwise (left is +90), as in ROS
REP-103. ``forward_offset_deg`` is the LiDAR angle that points forward; measured as -90
by the authors of these demos on their Waveshare UGV Rover PT (not yet confirmed
by this repository's maintainers). In this repository's Gazebo simulation, the URDF mounts the
LiDAR at yaw 0, so pass ``forward_offset_deg:=0.0``.

Playing: the right side of the rover is the pitch antenna (closer hand, higher
note); the left side is the volume loop (closer hand, quieter, as on a real
theremin). With no hand on the right there is silence.
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field
from typing import List, Optional, Sequence, Tuple

NOTE_NAMES = ["C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"]

# Scale degrees in semitones within an octave.
SCALES = {
    "chromatic": list(range(12)),
    "major": [0, 2, 4, 5, 7, 9, 11],
    "minor_pentatonic": [0, 3, 5, 7, 10],
    "major_pentatonic": [0, 2, 4, 7, 9],
}


@dataclass
class Scan:
    """One LiDAR scan in the LiDAR's own frame (like sensor_msgs/LaserScan)."""

    angle_min: float  # radians
    angle_increment: float  # radians
    ranges: Sequence[float]  # metres; 0, inf and nan mean "no return"


@dataclass
class Hand:
    """The nearest object found in a zone, in the rover frame."""

    distance: float  # metres from the LiDAR
    angle_deg: float  # rover frame, 0 = forward, +90 = left

    @property
    def xy(self) -> Tuple[float, float]:
        a = math.radians(self.angle_deg)
        return (self.distance * math.cos(a), self.distance * math.sin(a))


@dataclass
class ThereminConfig:
    forward_offset_deg: float = -90.0  # LiDAR angle pointing forward (authors' rover measurement; 0.0 in Gazebo)
    angle_sign: float = 1.0  # -1 if the LiDAR turns clockwise
    pitch_sector_deg: Tuple[float, float] = (-150.0, -30.0)  # right side
    volume_sector_deg: Tuple[float, float] = (30.0, 150.0)  # left side
    near_m: float = 0.10  # ignore closer returns (rear mast measured 2.7-6.5 cm in authors' test)
    far_m: float = 0.60  # edge of the playing zone
    min_points: int = 2  # returns needed to count as a hand (rejects single spikes)
    base_hz: float = 220.0  # note at the far edge (A3)
    octaves: float = 2.0  # range from far edge to near edge
    scale: str = "minor_pentatonic"  # a key of SCALES, or "none" for a smooth glide
    scale_root_hz: float = 220.0  # root of the scale (A)

    def __post_init__(self) -> None:
        if self.scale != "none" and self.scale not in SCALES:
            raise ValueError(f"unknown scale {self.scale!r}; use one of {sorted(SCALES)} or 'none'")
        if not 0 < self.near_m < self.far_m:
            raise ValueError("need 0 < near_m < far_m")
        if self.min_points < 1:
            raise ValueError("min_points must be at least 1")


@dataclass
class Voice:
    """What the synthesiser should play now."""

    freq_hz: float
    amp: float  # 0..1
    note: str  # e.g. "A3", or "" when silent
    pitch_hand: Optional[Hand] = None
    volume_hand: Optional[Hand] = None
    points: List[Tuple[float, float]] = field(default_factory=list)  # rover frame, for drawing

    def to_dict(self) -> dict:
        d = asdict(self)
        d["pitch_hand"] = _hand_dict(self.pitch_hand)
        d["volume_hand"] = _hand_dict(self.volume_hand)
        d["points"] = [[round(x, 3), round(y, 3)] for x, y in self.points]
        return d


def _hand_dict(h: Optional[Hand]) -> Optional[dict]:
    if h is None:
        return None
    x, y = h.xy
    return {"distance": round(h.distance, 3), "angle_deg": round(h.angle_deg, 1), "x": round(x, 3), "y": round(y, 3)}


def wrap_deg(a: float) -> float:
    """Wrap an angle to (-180, 180]."""
    a = math.fmod(a, 360.0)
    if a <= -180.0:
        a += 360.0
    elif a > 180.0:
        a -= 360.0
    return a


def lidar_to_rover_deg(lidar_rad: float, cfg: ThereminConfig) -> float:
    return wrap_deg(cfg.angle_sign * (math.degrees(lidar_rad) - cfg.forward_offset_deg))


def _valid(r: float) -> bool:
    return r is not None and math.isfinite(r) and r > 0.0


def nearest_in_sector(scan: Scan, sector_deg: Tuple[float, float], cfg: ThereminConfig) -> Optional[Hand]:
    """Nearest object in a sector and inside the playing zone, or None.

    Takes the ``min_points``-th nearest return, so one stray reading is not a hand.
    """
    lo, hi = sector_deg
    hits = []
    for i, r in enumerate(scan.ranges):
        if not _valid(r) or r < cfg.near_m or r > cfg.far_m:
            continue
        a = lidar_to_rover_deg(scan.angle_min + i * scan.angle_increment, cfg)
        if lo <= a <= hi:
            hits.append((r, a))
    if len(hits) < cfg.min_points:
        return None
    hits.sort()
    r, a = hits[cfg.min_points - 1]
    return Hand(distance=r, angle_deg=a)


def closeness(distance: float, cfg: ThereminConfig) -> float:
    """0 at the far edge of the zone, 1 at the near edge."""
    t = (cfg.far_m - distance) / (cfg.far_m - cfg.near_m)
    return min(1.0, max(0.0, t))


def snap_to_scale(freq_hz: float, cfg: ThereminConfig) -> float:
    if cfg.scale == "none":
        return freq_hz
    degrees = SCALES[cfg.scale]
    semis = 12.0 * math.log2(freq_hz / cfg.scale_root_hz)
    octave = math.floor(semis / 12.0)
    within = semis - 12.0 * octave
    # Candidates include the next octave's root, so values near 12 snap upwards.
    candidates = degrees + [12]
    best = min(candidates, key=lambda d: abs(d - within))
    return cfg.scale_root_hz * 2.0 ** ((12.0 * octave + best) / 12.0)


def note_name(freq_hz: float) -> str:
    midi = round(69 + 12.0 * math.log2(freq_hz / 440.0))
    return f"{NOTE_NAMES[midi % 12]}{midi // 12 - 1}"


def scan_points(scan: Scan, cfg: ThereminConfig, max_range_m: float = 1.5, step: int = 1) -> List[Tuple[float, float]]:
    """Valid returns within ``max_range_m`` as rover-frame x, y (forward, left), for drawing."""
    pts = []
    for i in range(0, len(scan.ranges), max(1, step)):
        r = scan.ranges[i]
        if not _valid(r) or r > max_range_m:
            continue
        a = math.radians(lidar_to_rover_deg(scan.angle_min + i * scan.angle_increment, cfg))
        pts.append((r * math.cos(a), r * math.sin(a)))
    return pts


def play(scan: Scan, cfg: ThereminConfig, with_points: bool = True) -> Voice:
    """Map one scan to the voice to play."""
    pitch_hand = nearest_in_sector(scan, cfg.pitch_sector_deg, cfg)
    volume_hand = nearest_in_sector(scan, cfg.volume_sector_deg, cfg)
    points = scan_points(scan, cfg) if with_points else []
    if pitch_hand is None:
        return Voice(freq_hz=0.0, amp=0.0, note="", pitch_hand=None, volume_hand=volume_hand, points=points)
    freq = cfg.base_hz * 2.0 ** (cfg.octaves * closeness(pitch_hand.distance, cfg))
    freq = snap_to_scale(freq, cfg)
    # Volume loop: no hand means full volume; a hand at the near edge mutes.
    amp = 1.0 if volume_hand is None else 1.0 - closeness(volume_hand.distance, cfg)
    return Voice(freq_hz=freq, amp=amp, note=note_name(freq), pitch_hand=pitch_hand, volume_hand=volume_hand, points=points)
