"""The mock ESP32's T=1001 feedback, made from the simulated rover.

The rover's ESP32 streams T=1001 at about 20 Hz: wheel speeds ``L`` and
``R``, the IMU in counts (``ax``..``az``, ``gx``..``gz``, ``mx``..``mz``),
cumulative encoder counts ``odl`` and ``odr``, and the pack voltage ``v``
in hundredths of a volt (``ugv_driver.protocol.parse_feedback``). The
mock sends the same message, without the magnetometer, from the driven
wheel joints and the simulated IMU, through scales that are set rather
than measured, so a calibration done in sim can be checked against them.

As the rover sends them, the counts are whole numbers, the IMU's are
16-bit and carry a constant gyro bias and noise. ``Pacer`` adds the
timing of a UART read by a busy host: jitter, and bursts, in which the
lines sent during a read stall all arrive together, never scheduled so
far apart that the driver's odometry skips a step (``MAX_GAP_S``). The
noise and the timing each have a random stream seeded from ``seed``, so
runs repeat. Pure Python, no ROS: the node feeds it and writes what it
returns.
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass
from typing import Optional, Sequence

from ugv_driver import protocol
from ugv_driver.odometry import MAX_GAP_S

G = 9.80665  # standard gravity, m/s^2

# The driven wheels and their radius, as ugv_sim's diff_drive_controller
# has them (a test keeps them equal); the middle pair are idlers.
LEFT_WHEELS = ("front_left_wheel_joint", "rear_left_wheel_joint")
RIGHT_WHEELS = ("front_right_wheel_joint", "rear_right_wheel_joint")
WHEEL_RADIUS = 0.040
INT16 = (-32768, 32767)  # the IMU's counts

Vector = Sequence[float]


@dataclass(frozen=True)
class Config:
    """The feedback's scales, noise and timing; the mock's parameters.

    The scales use the driver's parameter names, and ugv_bringup's
    sim_calibration.yaml holds the same values (a test keeps them equal).
    Where the rover's are known, the defaults are its: 8440 counts at
    1 g on az and the gyro bias, both at rest on 2026-11-05. The encoder
    scales are near the centimetre the counts seemed to be on the rover,
    and differ per side so a swapped side shows. The gyro scale assumes
    +-2000 deg/s on 16 bits; the rover's is not measured.
    """

    encoder_m_per_count_left: float = 0.0101
    encoder_m_per_count_right: float = 0.0099
    accel_m_s2_per_count: float = G / 8440
    gyro_rad_s_per_count: float = math.radians(1 / 16.4)
    gyro_bias_x: float = -26.0
    gyro_bias_y: float = 12.0
    gyro_bias_z: float = 3.0
    accel_noise_counts: float = 3.0  # standard deviations
    gyro_noise_counts: float = 1.0
    voltage: float = 11.1
    voltage_noise: float = 0.01
    rate_hz: float = 20.0
    jitter_s: float = 0.003
    bursts: bool = True
    burst_probability: float = 0.01  # per sample, so about one every 5 s
    burst_hold_min_s: float = 0.1
    burst_hold_max_s: float = 0.3
    seed: int = 0

    def __post_init__(self) -> None:
        def finite(value: float) -> bool:
            return (isinstance(value, (int, float)) and not isinstance(value, bool)
                    and math.isfinite(value))

        for name in ("encoder_m_per_count_left", "encoder_m_per_count_right"):
            if not finite(getattr(self, name)) or getattr(self, name) == 0:
                raise ValueError(f"{name} must be non-zero and finite")
        for name in ("accel_m_s2_per_count", "gyro_rad_s_per_count", "rate_hz"):
            if not finite(getattr(self, name)) or getattr(self, name) <= 0:
                raise ValueError(f"{name} must be positive")
        for name in ("gyro_bias_x", "gyro_bias_y", "gyro_bias_z", "voltage"):
            if not finite(getattr(self, name)):
                raise ValueError(f"{name} must be finite")
        for name in ("accel_noise_counts", "gyro_noise_counts", "voltage_noise",
                     "jitter_s", "burst_hold_min_s"):
            if not finite(getattr(self, name)) or getattr(self, name) < 0:
                raise ValueError(f"{name} must be zero or more")
        if not (finite(self.burst_probability) and 0 <= self.burst_probability <= 1):
            raise ValueError("burst_probability must be between 0 and 1")
        if not (finite(self.burst_hold_max_s) and self.burst_hold_max_s >= self.burst_hold_min_s):
            raise ValueError("burst_hold_max_s must be at least burst_hold_min_s")
        if not isinstance(self.bursts, bool):
            raise ValueError("bursts must be true or false")
        if not (isinstance(self.seed, int) and not isinstance(self.seed, bool)):
            raise ValueError("seed must be a whole number")
        if self.max_send_gap_s >= MAX_GAP_S:
            raise ValueError(
                f"sends could be {self.max_send_gap_s:.3f} s apart, not under the driver's "
                f"{MAX_GAP_S} s gap limit: raise rate_hz or shorten burst_hold_max_s")

    @property
    def period_s(self) -> float:
        return 1.0 / self.rate_hz

    @property
    def jitter_limit_s(self) -> float:
        """How far a sample may move: 4 standard deviations, at most 0.4 of a period."""
        return min(0.4 * self.period_s, 4 * self.jitter_s)

    @property
    def max_send_gap_s(self) -> float:
        """The longest time between two sends that ``Pacer`` can produce.

        Steady: a period, with each end moved by the jitter limit. A burst
        is sent with the first sample after its hold, which ends at most a
        jittered period after the hold, which starts a jittered period
        after the last send.
        """
        steady = self.period_s + 2 * self.jitter_limit_s
        if not self.bursts:
            return steady
        return self.burst_hold_max_s + 2 * steady


def counts(travel_m: float, m_per_count: float) -> int:
    """Whole encoder counts for ``travel_m``: the steps the wheel has passed."""
    return math.floor(travel_m / m_per_count)


def side_travel(names: Sequence[str], positions: Sequence[float],
                velocities: Sequence[float], joints: Sequence[str],
                radius: float) -> Optional[tuple[float, float]]:
    """A side's travel (m) and speed (m/s): the mean over its driven joints.

    From a JointState's names, positions and velocities; the speed is 0
    when it has no velocities. None when a joint is missing.
    """
    index = {name: i for i, name in enumerate(names)}
    if not all(j in index and index[j] < len(positions) for j in joints):
        return None
    travel = sum(positions[index[j]] for j in joints) / len(joints) * radius
    if all(index[j] < len(velocities) for j in joints):
        speed = sum(velocities[index[j]] for j in joints) / len(joints) * radius
    else:
        speed = 0.0
    return travel, speed


def _int16(value: float) -> int:
    return max(INT16[0], min(INT16[1], round(value)))


class Feedback:
    """Builds T=1001 messages with ``config``'s scales and noise."""

    def __init__(self, config: Config) -> None:
        self._c = config
        self._rng = random.Random(f"noise {config.seed}")

    def message(self, left_m: float, right_m: float, left_m_s: float, right_m_s: float,
                accel: Vector, gyro: Vector) -> dict:
        """One message from each side's travel and speed, and the IMU in SI units.

        ``accel`` is in m/s^2, reading +1 g up at rest, as Gazebo's IMU and
        the rover's both do; ``gyro`` in rad/s. Both are in the sensor's axes.
        """
        c, gauss = self._c, self._rng.gauss
        bias = (c.gyro_bias_x, c.gyro_bias_y, c.gyro_bias_z)
        msg = {"T": protocol.T_FEEDBACK, "L": round(float(left_m_s), 3),
               "R": round(float(right_m_s), 3)}
        for key, value in zip(("ax", "ay", "az"), accel):
            msg[key] = _int16(value / c.accel_m_s2_per_count + gauss(0.0, c.accel_noise_counts))
        for key, value, b in zip(("gx", "gy", "gz"), gyro, bias):
            msg[key] = _int16(value / c.gyro_rad_s_per_count + b + gauss(0.0, c.gyro_noise_counts))
        msg["odl"] = counts(left_m, c.encoder_m_per_count_left)
        msg["odr"] = counts(right_m, c.encoder_m_per_count_right)
        msg["v"] = round((c.voltage + gauss(0.0, c.voltage_noise)) * 100)
        return msg


class Pacer:
    """When to sample, and when to send what has been sampled.

    Samples fall on a grid of ``rate_hz``, each moved by Gaussian jitter
    cut at ``jitter_limit_s``, so they keep their order and the rate
    does not drift. With ``bursts``, each sample starts a hold with
    ``burst_probability``: it and the samples within the next
    ``burst_hold_min_s``..``burst_hold_max_s`` are kept, and sent with
    the first sample after it, as the lines a stalled reader finds waiting.
    No two sends are further apart than ``Config.max_send_gap_s``.
    """

    def __init__(self, config: Config) -> None:
        self._c = config
        self._rng = random.Random(f"pacer {config.seed}")
        self._n = 0
        self._hold_until: Optional[float] = None

    def next(self) -> tuple[float, bool]:
        """The next sample's time from the start (s), and whether to send then."""
        c, rng = self._c, self._rng
        self._n += 1
        limit = c.jitter_limit_s
        t = self._n * c.period_s + max(-limit, min(limit, rng.gauss(0.0, c.jitter_s)))
        if self._hold_until is not None:
            if t < self._hold_until:
                return t, False
            self._hold_until = None
            return t, True
        if c.bursts and rng.random() < c.burst_probability:
            self._hold_until = t + rng.uniform(c.burst_hold_min_s, c.burst_hold_max_s)
            return t, False
        return t, True
