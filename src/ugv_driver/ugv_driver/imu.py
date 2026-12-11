"""The IMU's scaling and startup gyro bias.

The T=1001 feedback carries the accelerometer (``ax``..``az``) and gyro
(``gx``..``gz``) in counts. ``ugv_calibrate`` measures one scale for each,
the same on all three axes, as for one MEMS part. The gyro's zero drifts
with temperature and differs from one power-up to the next, so the node
estimates it afresh: ``GyroBias`` averages the gyro while the encoders
show the rover standing (within a count of jitter), and falls back to the
calibrated bias when the rover moves before the window is full, or when
there are no encoders to tell. The axes are the sensor's own; the URDF's
base_imu_link says how they sit on the rover. Pure Python, no ROS.
"""
from __future__ import annotations

from typing import Optional, Sequence

Vector = tuple[float, float, float]


def scale_imu(accel: Sequence[float], gyro: Sequence[float], bias: Sequence[float],
              accel_scale: float, gyro_scale: float) -> tuple[Vector, Vector]:
    """Accelerometer counts to m/s^2, gyro counts less the bias to rad/s."""
    return (tuple(a * accel_scale for a in accel),
            tuple((g - b) * gyro_scale for g, b in zip(gyro, bias)))


class GyroBias:
    """The gyro bias, estimated over ``window_s`` while the rover stands.

    ``update`` returns None until the bias is decided, then once
    "estimated", "moved" or "no encoders"; ``source`` says whether the
    bias is the estimate or the calibrated ``fallback``.
    """

    def __init__(self, window_s: float, fallback: Sequence[float]) -> None:
        self._window = window_s
        self._fallback: Vector = tuple(float(b) for b in fallback)
        self._start: Optional[tuple[float, tuple]] = None
        self._sum = [0.0, 0.0, 0.0]
        self._count = 0
        self.bias: Optional[Vector] = None
        self.source: Optional[str] = None

    @property
    def ready(self) -> bool:
        return self.bias is not None

    def update(self, t: float, gyro: Sequence[float],
               encoders: Optional[Sequence[float]]) -> Optional[str]:
        if self.ready:
            return None
        if encoders is None:
            return self._decide(self._fallback, "calibrated", "no encoders")
        if self._start is None:
            self._start = (t, tuple(encoders))
        elif any(abs(e - e0) > 1 for e, e0 in zip(encoders, self._start[1])):
            return self._decide(self._fallback, "calibrated", "moved")
        for i, g in enumerate(gyro):
            self._sum[i] += g
        self._count += 1
        if self._count >= 2 and t - self._start[0] >= self._window:
            mean = tuple(s / self._count for s in self._sum)
            return self._decide(mean, "estimated", "estimated")
        return None

    def _decide(self, bias: Vector, source: str, outcome: str) -> str:
        self.bias, self.source = bias, source
        return outcome
