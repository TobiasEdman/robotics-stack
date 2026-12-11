"""Wheel odometry from the ESP32's encoder counts.

The T=1001 feedback carries cumulative counts ``odl`` and ``odr``. With
the metres per count of each side and the effective track width that
``ugv_calibrate`` measures, each message's count deltas give the wheels'
travel, and differential-drive kinematics integrate it into a pose in the
odom frame: forward travel is the mean of both sides, the change of yaw
their difference over the track width (counter-clockwise positive, REP
103). The track width is the effective one from a measured turn in
place: on a skid-steer rover it is wider than the wheels' spacing.

The times are when the messages were read, and the UART delivers lines
in bursts: two messages can arrive a millisecond apart, or with the same
stamp, after a longer gap. So no count is ever dropped for its timing,
the speeds are taken over the last ``speed_window_s`` rather than one
message, and a step counts as faster than the rover can drive only when
it exceeds twice ``max_speed`` over at least ``MIN_INTERVAL_S``, plus a
count. Such a step is a counter reset or a corrupt message, not motion:
it is skipped and becomes the new baseline. So is the first step after
more than ``MAX_GAP_S`` of silence, as when the ESP32 restarts and its
counters begin again from 0, which a limit grown with the gap would let
through. The times must not jump: the node passes a monotonic clock, not
the system time that NTP may set. Pure Python, no ROS; the node
publishes what this computes.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Optional

# The ESP32 sends about every 0.05 s; a burst may compress two messages,
# and a longer silence is a lost link or a restart.
MIN_INTERVAL_S = 0.1
MAX_GAP_S = 0.5


@dataclass(frozen=True)
class Step:
    """What one message did: its speeds, or why it was skipped."""

    v: float = 0.0
    omega: float = 0.0
    skipped: bool = False
    reason: str = ""  # "gap" or "jump" when skipped


def yaw_quaternion(yaw: float) -> tuple[float, float, float, float]:
    """The (x, y, z, w) quaternion of a rotation by ``yaw`` about z."""
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


def _usable(value: float) -> bool:
    return math.isfinite(value) and value != 0


class WheelOdometry:
    """Integrates encoder counts into a planar pose."""

    def __init__(self, m_per_count_left: float, m_per_count_right: float,
                 track_width: float, max_speed: float, speed_window_s: float = 0.25) -> None:
        if not (_usable(m_per_count_left) and _usable(m_per_count_right)):
            raise ValueError("the metres per count must be non-zero and finite")
        if not (math.isfinite(track_width) and track_width > 0):
            raise ValueError("the track width must be positive")
        if not (math.isfinite(max_speed) and max_speed > 0):
            raise ValueError("the maximum speed must be positive")
        self._k = (m_per_count_left, m_per_count_right)
        self._track = track_width
        self._max_speed = max_speed
        self._window = speed_window_s
        self._last: Optional[tuple[float, float, float]] = None
        # (time, distance travelled, unwrapped yaw) for the speed window.
        self._history: deque[tuple[float, float, float]] = deque()
        self._distance = self._turned = 0.0
        self.x = self.y = self.yaw = 0.0
        self.skipped = 0

    def update(self, t: float, odl: float, odr: float) -> Optional[Step]:
        """Integrate one message's counts at time ``t`` (seconds).

        Returns None for the first message, which only sets the baseline.
        """
        last, self._last = self._last, (t, odl, odr)
        if last is None:
            self._history.append((t, 0.0, 0.0))
            return None
        if t - last[0] > MAX_GAP_S:
            # The speed window keeps its older entries: a skipped step
            # changes neither distance nor yaw, and the lines buffered
            # during a read stall then arrive a millisecond apart.
            self.skipped += 1
            self._remember(t)
            return Step(skipped=True, reason="gap")
        left = (odl - last[1]) * self._k[0]
        right = (odr - last[2]) * self._k[1]
        interval = max(t - last[0], MIN_INTERVAL_S)
        limit = 2 * self._max_speed * interval + max(abs(k) for k in self._k)
        if max(abs(left), abs(right)) > limit:
            self.skipped += 1
            return Step(skipped=True, reason="jump")
        forward = (left + right) / 2
        turn = (right - left) / self._track
        heading = self.yaw + turn / 2
        self.x += forward * math.cos(heading)
        self.y += forward * math.sin(heading)
        self.yaw = math.remainder(self.yaw + turn, 2 * math.pi)
        self._distance += forward
        self._turned += turn
        return self._speeds(t)

    def _remember(self, t: float) -> None:
        """Add ``t`` to the speed window, dropping what the window no longer needs."""
        self._history.append((t, self._distance, self._turned))
        while len(self._history) > 2 and t - self._history[1][0] >= self._window:
            self._history.popleft()

    def _speeds(self, t: float) -> Step:
        """The speeds since the oldest kept time at least the window ago."""
        self._remember(t)
        t0, distance0, turned0 = self._history[0]
        if t <= t0:
            return Step()
        return Step(v=(self._distance - distance0) / (t - t0),
                    omega=(self._turned - turned0) / (t - t0))
