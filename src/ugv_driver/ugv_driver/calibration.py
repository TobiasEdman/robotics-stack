"""Derive the scales of the raw T=1001 feedback from calibration runs.

The driver publishes every T=1001 message unchanged on ~/feedback/raw:
wheel speeds ``L``, ``R``, IMU ``ax``..``mz`` and encoders ``odl``, ``odr``,
in units nobody has measured. ``ugv_calibrate record`` writes those
messages as JSON lines, one ``{"t": seconds, "fields": {...}}`` per
message. The solvers turn the recording of one manoeuvre, plus what was
measured with a tape or against a floor mark, into scales:

* ``solve_straight``: a drive over a measured distance gives metres per
  encoder count for ``odl`` and ``odr``, the unit of ``L`` and ``R``, the
  speed against the commanded T=1 value, and, from the still segment
  before the rover moved, accelerometer counts per g and the gyro bias.
* ``solve_turn``: a turn in place by a measured angle gives the gyro
  scale and, with the encoder scales, the effective skid-steer track width.
* ``solve_mag``: a slow full turn gives the magnetometer hard-iron offset
  of the two horizontal axes.

The motion is found from the encoders: it starts when they have moved
more than ``MOTION_TOLERANCE`` of the run's travel from their start
values, and ends when they stay that close to their final values, so a
count of jitter at rest does not move it. The recording must end with
the rover still, and hold one manoeuvre: a second motion after a pause
(a nudge while measuring) is refused rather than counted.

Pure functions, no ROS. Each returns a JSON-ready dict with ``notes`` for
what the operator should know; a recording a solver cannot use raises
``CalibrationError`` with the reason.
"""
from __future__ import annotations

import json
import math
from collections import Counter
from dataclasses import dataclass
from statistics import fmean, pstdev, quantiles
from typing import Any, Iterable, Optional, Sequence

from ugv_driver.protocol import _finite_number

G = 9.80665  # standard gravity, m/s^2
ENCODERS = ("odl", "odr")
SPEEDS = ("L", "R")
ACCEL = ("ax", "ay", "az")
GYRO = ("gx", "gy", "gz")
MAG = ("mx", "my", "mz")
MOTION_TOLERANCE = 0.02  # of the run's encoder travel, and at least 2 counts


class CalibrationError(ValueError):
    """A recording or a measurement that a solver cannot use."""


@dataclass(frozen=True)
class Sample:
    """One T=1001 message: its stamp in seconds, its fields, its line."""

    t: float
    fields: dict[str, float]
    line: int


# --- recording ---------------------------------------------------------------

def parse_value(text: str) -> Optional[float]:
    """The number in a ~/feedback/raw value: int if it is one, else float.

    None for text that is not a finite number.
    """
    try:
        return int(text)
    except ValueError:
        pass
    try:
        value = float(text)
    except ValueError:
        return None
    return value if math.isfinite(value) else None


def record_line(stamp: float, values: Iterable[tuple[str, str]]) -> str:
    """One recording line for a ~/feedback/raw status: stamp and numbers."""
    fields = {}
    for key, text in values:
        value = parse_value(text)
        if value is not None:
            fields[key] = value
    return json.dumps({"t": stamp, "fields": fields}, separators=(",", ":"))


def load_recording(lines: Iterable[str], *, max_gap_s: float = 0.5) -> list[Sample]:
    """Parse a recording, refusing one whose stamps cannot be trusted.

    Blank lines are skipped. Every field must be a finite number. Each
    stamp must be later than the one before, by at most ``max_gap_s``
    (the ESP32 sends at about 20 Hz): anything else means lost messages,
    a clock that was set during the run, as the rover's starts at 1970,
    or stamps from a sim clock that was not running.
    """
    if not _finite_positive(max_gap_s):
        raise CalibrationError(f"the gap limit must be positive, not {max_gap_s}")
    samples: list[Sample] = []
    for number, line in enumerate(lines, 1):
        if not line.strip():
            continue
        try:
            record = json.loads(line)
        except json.JSONDecodeError as exc:
            raise CalibrationError(f"line {number}: not JSON ({exc.msg})") from None
        if (not isinstance(record, dict) or not _finite_number(record.get("t"))
                or not isinstance(record.get("fields"), dict)):
            raise CalibrationError(
                f'line {number}: expected {{"t": seconds, "fields": {{...}}}}')
        for key, value in record["fields"].items():
            if not _finite_number(value):
                raise CalibrationError(f"line {number}: {key} is not a finite number")
        t = float(record["t"])
        if samples:
            step = t - samples[-1].t
            if step <= 0:
                raise CalibrationError(
                    f"line {number}: the stamp does not advance ({step:+.3f} s); the "
                    "clock was set, or the stamps come from a stopped sim clock")
            if step > max_gap_s:
                raise CalibrationError(
                    f"line {number}: {step:.3f} s since the previous message (more than "
                    f"{max_gap_s} s); messages were lost or the clock was set")
        samples.append(Sample(t, record["fields"], number))
    if len(samples) < 2:
        raise CalibrationError("the recording holds fewer than two messages")
    return samples


# --- helpers -----------------------------------------------------------------

def _finite_nonzero(value: Optional[float]) -> bool:
    return value is not None and math.isfinite(value) and value != 0


def _finite_positive(value: Optional[float]) -> bool:
    return _finite_nonzero(value) and value > 0


def _series(samples: Sequence[Sample], key: str) -> list[float]:
    for s in samples:
        if key not in s.fields:
            raise CalibrationError(f"{key} is missing on line {s.line}")
    return [s.fields[key] for s in samples]


def _counts(samples: Sequence[Sample], key: str) -> list[float]:
    values = _series(samples, key)
    for s, value in zip(samples, values):
        if value != int(value):
            raise CalibrationError(
                f"{key} is not a whole count ({value} on line {s.line}); the solvers "
                "expect encoder counts")
    return values


def _summary(samples: Sequence[Sample]) -> dict[str, Any]:
    duration = samples[-1].t - samples[0].t
    return {"samples": len(samples), "duration_s": duration,
            "rate_hz": (len(samples) - 1) / duration}


@dataclass(frozen=True)
class _Motion:
    """Where the encoders show the rover moving.

    ``start`` is the last message before the encoders left their start
    values, ``end`` the first from which they stay at their final values,
    both within the tolerance. ``rest`` is the last message up to
    ``start`` at the latest pair of encoder values held for ``rest_hold_s``
    in all before it, or else the pair held longest: there a slow start has
    not yet shown its first count, even if counts settled while the rover
    stood. ``settle`` is the first from
    ``end`` after which each stays within a count of its value there for
    the hold time, where a slow stop has ended and before any later bump.
    ``progress`` is the counts travelled from the start, summed over both
    sides, at each message.
    """

    start: int
    end: int
    rest: int
    settle: int
    progress: list[float]

    def at_fraction(self, fraction: float) -> int:
        """The first message by which ``fraction`` of the travel was done."""
        target = fraction * self.progress[-1]
        return next(i for i, done in enumerate(self.progress) if done >= target)


def _holds(samples: Sequence[Sample], series: Sequence[list[float]], i: int,
           hold_s: float) -> bool:
    """Whether each encoder stays within a count of its value at ``i`` for ``hold_s``."""
    for j in range(i, len(samples)):
        if any(abs(v[j] - v[i]) > 1 for v in series):
            return False
        if samples[j].t - samples[i].t >= hold_s:
            return True
    return False


def _motion(samples: Sequence[Sample], hold_s: float = 1.0,
            max_pause_s: float = 1.0, rest_hold_s: float = 0.6) -> _Motion:
    """Find the motion, refusing a recording cut short or holding two.

    The rover must stand still for ``hold_s`` after the motion, and must
    not stand still for more than ``max_pause_s`` within it.
    ``rest_hold_s`` is the slow-start limit of section 8: a pair held that
    long in all is rest, not a count passed while starting.
    """
    series = [_counts(samples, key) for key in ENCODERS]
    n = len(samples)
    from_start = [sum(abs(v[i] - v[0]) for v in series) for i in range(n)]
    from_end = [sum(abs(v[i] - v[-1]) for v in series) for i in range(n)]
    tolerance = max(2.0, MOTION_TOLERANCE * from_start[-1])
    if from_start[-1] <= tolerance:
        raise CalibrationError("odl and odr hardly changed: the rover did not move")
    start = next(i for i, d in enumerate(from_start) if d > tolerance) - 1
    end = max(i for i, d in enumerate(from_end) if d > tolerance) + 1
    pairs = list(zip(*series))
    held: Counter = Counter()
    for i in range(1, start + 1):
        held[pairs[i - 1]] += samples[i].t - samples[i - 1].t
    rest = max((i for i in range(start + 1) if held[pairs[i]] >= rest_hold_s), default=None)
    if rest is None:
        longest = Counter(pairs[:start + 1]).most_common(1)[0][0]
        rest = max(i for i in range(start + 1) if pairs[i] == longest)
    settle = next((i for i in range(end, n) if _holds(samples, series, i, hold_s)), None)
    if settle is None:
        raise CalibrationError(
            f"the recording stops before the rover stood still for {hold_s} s after it "
            "moved; stop the recorder only after the rover stands still")
    last_change = start
    for i in range(start + 1, end + 1):
        if any(v[i] != v[i - 1] for v in series):
            pause = samples[i].t - samples[last_change].t
            if pause > max_pause_s:
                raise CalibrationError(
                    f"the encoders stood still for {pause:.1f} s up to line "
                    f"{samples[i].line} and then moved again, or turned too slowly to "
                    "count: record one manoeuvre per run, at the speeds of section 8, "
                    "and don't touch the rover until the recorder is stopped")
            last_change = i
    return _Motion(start, end, rest, settle, from_start)


def _travel(samples: Sequence[Sample], key: str, min_counts: int) -> float:
    """An encoder's net count over the run, refusing a reset or a short run.

    A counter reset or wrap shows as one step between messages larger than
    a quarter of the whole run, which no steady drive produces.
    """
    values = _counts(samples, key)
    net = values[-1] - values[0]
    if abs(net) < min_counts:
        raise CalibrationError(
            f"{key} moved only {net} counts; drive further (at least {min_counts})")
    for i in range(1, len(values)):
        step = values[i] - values[i - 1]
        if abs(step) > abs(net) / 4:
            raise CalibrationError(
                f"{key} jumped by {step} counts on line {samples[i].line} (more than a "
                f"quarter of the run's {net}); the counter was reset or wrapped")
    return net


def _still(samples: Sequence[Sample], motion: _Motion, margin_s: float,
           min_samples: int) -> list[Sample]:
    """The messages before the rover moved, less ``margin_s`` before it did.

    The segment ends at the last message at which the encoders read their
    start values, less the margin: an encoder shows a wheel's motion only
    once it has turned by a count, while the IMU feels it at once.
    """
    cutoff = samples[motion.rest].t - margin_s
    still = [s for s in samples[:motion.rest + 1] if s.t < cutoff]
    if len(still) < min_samples:
        raise CalibrationError(
            f"only {len(still)} still messages before the rover moved (at least "
            f"{min_samples}); keep the rover still for 3 s before it moves")
    return still


def _stats(samples: Sequence[Sample], keys: Sequence[str]) -> tuple[dict, dict]:
    series = {key: _series(samples, key) for key in keys}
    return ({key: fmean(v) for key, v in series.items()},
            {key: pstdev(v) for key, v in series.items()})


def _still_imu(still: Sequence[Sample]) -> dict[str, Any]:
    """Accelerometer counts per g and the gyro bias from a still segment.

    At rest the accelerometer measures the reaction to gravity, 1 g
    pointing up, whatever the tilt.
    """
    accel, accel_std = _stats(still, ACCEL)
    norm = math.sqrt(sum(v * v for v in accel.values()))
    if norm == 0:
        raise CalibrationError("the accelerometer read 0 on every axis")
    up = max(ACCEL, key=lambda key: abs(accel[key]))
    gyro, gyro_std = _stats(still, GYRO)
    return {
        **_summary(still),
        "accel": {"mean": accel, "std": accel_std, "counts_per_g": norm,
                  "m_s2_per_count": G / norm,
                  "up_axis": ("+" if accel[up] > 0 else "-") + up},
        "gyro": {"bias": gyro, "std": gyro_std},
    }


def _integral(samples: Sequence[Sample], key: str, offset: float = 0.0) -> float:
    """Trapezoidal integral of ``key - offset`` over time."""
    values = _series(samples, key)
    return sum((values[i] + values[i - 1] - 2 * offset) / 2 * (samples[i].t - samples[i - 1].t)
               for i in range(1, len(samples)))


def _fit_circle(xs: Sequence[float], ys: Sequence[float]) -> tuple[float, float, float]:
    """Least-squares circle through the points (Kasa fit): centre x, y and radius.

    Minimises the sum of (x^2 + y^2 + D x + E y + F)^2 over the points,
    taken about their mean so that the normal equations stay well
    conditioned. Unlike the midpoint of each axis's range, one outlier
    moves it only by its share of the points.
    """
    mx, my = fmean(xs), fmean(ys)
    u = [x - mx for x in xs]
    v = [y - my for y in ys]
    z = [a * a + b * b for a, b in zip(u, v)]
    suu = sum(a * a for a in u)
    svv = sum(b * b for b in v)
    suv = sum(a * b for a, b in zip(u, v))
    suz = sum(a * c for a, c in zip(u, z))
    svz = sum(b * c for b, c in zip(v, z))
    det = suu * svv - suv * suv
    if not det:
        raise CalibrationError("the horizontal magnetometer readings lie on a line")
    d = (-suz * svv + svz * suv) / det
    e = (-svz * suu + suz * suv) / det
    f = -fmean(z)
    return mx - d / 2, my - e / 2, math.sqrt(max(d * d / 4 + e * e / 4 - f, 0.0))


# --- solvers -----------------------------------------------------------------

def solve_straight(samples: Sequence[Sample], distance_m: float, *,
                   commanded: Optional[float] = None, min_counts: int = 20,
                   still_margin_s: float = 0.5, min_still_samples: int = 20,
                   max_speed_change: float = 0.2) -> dict[str, Any]:
    """Scales from a straight drive over ``distance_m`` (negative: backwards).

    The run starts and ends still. ``commanded`` is the T=1 L/R value the
    driver sent, which for /cmd_vel ``linear.x`` alone equals that speed.
    The steady speed is taken between a quarter and three quarters of the
    encoder travel, away from the start and stop ramps. The speeds over
    the second and the third quarter may differ by at most
    ``max_speed_change`` of it, which a pause, such as a deadman stop when
    the publisher stalls, exceeds.
    """
    if not _finite_nonzero(distance_m):
        raise CalibrationError(
            f"the distance must be a non-zero finite number of metres, not {distance_m}")
    if commanded is not None and not _finite_nonzero(commanded):
        raise CalibrationError(
            f"the commanded speed must be non-zero and finite, not {commanded}")
    notes: list[str] = []
    motion = _motion(samples)

    encoders: dict[str, Any] = {}
    for key in ENCODERS:
        delta = _travel(samples, key, min_counts)
        scale = distance_m / delta
        encoders[key] = {"delta_counts": delta, "m_per_count": scale,
                         "counts_per_m": delta / distance_m, "resolution": 1 / abs(delta)}
        if scale < 0:
            notes.append(f"{key} falls as its wheel moves forward (m_per_count < 0)")
    left, right = (abs(encoders[key]["delta_counts"]) for key in ENCODERS)
    # Positive: odl counted more than odr.
    encoders["left_right_difference"] = (left - right) / ((left + right) / 2)

    speeds: dict[str, Any] = {}
    for key in SPEEDS:
        integral = _integral(samples, key)
        speeds[key] = {"integral": integral,
                       "m_s_per_unit": distance_m / integral if integral else None}
        if not integral:
            notes.append(f"{key} stayed 0 during the run; its unit cannot be derived")
        elif integral * distance_m < 0:
            notes.append(f"{key} reads negative while its wheel moves forward")

    def speed(i: int, j: int) -> float:
        if j <= i:
            raise CalibrationError("the run is too short to find its steady speed")
        return fmean((samples[j].fields[key] - samples[i].fields[key])
                     * encoders[key]["m_per_count"] for key in ENCODERS) / (
                         samples[j].t - samples[i].t)

    quarter, half, three_quarters = (motion.at_fraction(f) for f in (0.25, 0.5, 0.75))
    steady = speed(quarter, three_quarters)
    change = (speed(half, three_quarters) - speed(quarter, half)) / steady
    if abs(change) > max_speed_change:
        raise CalibrationError(
            f"the speed changed by {change:+.0%} between the second and the third "
            f"quarter of the run (at most {max_speed_change:.0%}): the rover did not "
            "drive steadily; did it pause?")
    start, end = samples[motion.start].t, samples[motion.settle].t
    motion_result = {
        "start_s": start - samples[0].t, "end_s": end - samples[0].t,
        "duration_s": end - start, "mean_speed_m_s": distance_m / (end - start),
        "steady_speed_m_s": steady, "speed_change": change, "commanded": commanded,
        "m_s_per_command_unit": steady / commanded if commanded is not None else None}

    try:
        still = _still_imu(_still(samples, motion, still_margin_s, min_still_samples))
    except CalibrationError as exc:
        still = None
        notes.append(f"still segment not used: {exc}")

    return {"manoeuvre": "straight", "recording": _summary(samples),
            "distance_m": distance_m, "encoders": encoders, "speed_feedback": speeds,
            "motion": motion_result, "still": still, "notes": notes}


def solve_turn(samples: Sequence[Sample], angle_deg: float, *,
               m_per_count: Optional[tuple[float, float]] = None, min_counts: int = 20,
               still_margin_s: float = 0.5, min_still_samples: int = 20,
               max_tilt_deg: float = 10.0) -> dict[str, Any]:
    """Gyro scale from a turn in place by ``angle_deg``, still before and after.

    The angle is counter-clockwise seen from above (REP 103), so a
    clockwise turn is negative. The gyro bias comes from the still
    segment, and the gyro is integrated from the end of that segment to
    ``still_margin_s`` after the motion has settled, so a nudge later in
    the tail does not count. The turn axis is the one with the largest integral; the
    scale uses the length of the whole rotation vector, so a slight tilt
    does not shorten it, and a tilt above ``max_tilt_deg`` is refused.
    With ``m_per_count`` (left, right) from the straight run, the wheel
    travel gives the effective track width, which for a skid-steer rover
    is wider than the wheels' spacing.
    """
    if not _finite_nonzero(angle_deg):
        raise CalibrationError(
            f"the angle must be a non-zero finite number of degrees, not {angle_deg}")
    if m_per_count is not None and not all(_finite_nonzero(k) for k in m_per_count):
        raise CalibrationError(
            f"the encoder scales must be non-zero and finite, not {list(m_per_count)}")
    angle = math.radians(angle_deg)
    notes: list[str] = []
    motion = _motion(samples)
    still_samples = _still(samples, motion, still_margin_s, min_still_samples)
    still = _still_imu(still_samples)

    result: dict[str, Any] = {"manoeuvre": "turn", "recording": _summary(samples),
                              "angle_deg": angle_deg}
    if m_per_count is not None:
        left, right = (_travel(samples, key, min_counts) * scale
                       for key, scale in zip(ENCODERS, m_per_count))
        if left * right >= 0:
            raise CalibrationError(
                f"both sides moved the same way ({left:.3f} m, {right:.3f} m): "
                "not a turn in place")
        track = (right - left) / angle
        if track < 0:
            raise CalibrationError(
                f"the wheels turned the rover the other way ({left:.3f} m left, "
                f"{right:.3f} m right): counter-clockwise is a positive angle")
        result["wheel_travel_m"] = {"left": left, "right": right}
        result["track_width_m"] = track
        result["m_per_count"] = list(m_per_count)
    else:
        notes.append("pass --m-per-count from the straight run for the track width")

    stop = samples[motion.settle].t + still_margin_s
    window = [s for s in samples[len(still_samples) - 1:] if s.t <= stop]
    bias = still["gyro"]["bias"]
    integrals = {key: _integral(window, key, bias[key]) for key in GYRO}
    axis = max(GYRO, key=lambda key: abs(integrals[key]))
    if not integrals[axis]:
        raise CalibrationError("the gyro shows no rotation")
    others = math.hypot(*(integrals[key] for key in GYRO if key != axis))
    tilt = math.degrees(math.atan2(others, abs(integrals[axis])))
    if tilt > max_tilt_deg:
        raise CalibrationError(
            f"the turn shows on the other gyro axes too: the IMU or the floor is tilted "
            f"by {tilt:.0f} degrees (at most {max_tilt_deg:.0f}); turn on a level floor")
    scale = angle / math.copysign(math.hypot(*integrals.values()), integrals[axis])
    if scale < 0:
        notes.append(f"{axis} falls in a counter-clockwise turn: the sensor's {axis} "
                     "points down")
    result["gyro"] = {"axis": axis, "bias": bias, "integral_counts_s": integrals,
                      "tilt_deg": tilt, "rad_s_per_count": scale,
                      "deg_s_per_count": math.degrees(scale)}
    result["motion"] = {"start_s": samples[motion.start].t - samples[0].t,
                        "end_s": samples[motion.settle].t - samples[0].t}
    result["still"] = still
    result["notes"] = notes
    return result


def solve_mag(samples: Sequence[Sample], *, min_sweep_deg: float = 330.0,
              max_radius_spread: float = 0.25) -> dict[str, Any]:
    """Hard-iron offset from a slow full turn on a level floor.

    The axis that varies least is vertical; on the other two the readings
    trace a circle about the offset, found by a least-squares circle fit.
    How much an axis varies is its 2nd to 98th percentile range, which
    neither a spike nor a still segment at one heading moves.
    The heading must sweep ``min_sweep_deg`` and the readings must lie on
    that circle (radius spread at most ``max_radius_spread``): a still
    rover's noise covers every heading but on no circle. The vertical
    offset would need the rover tilted, so it is not derived.
    """
    series = {key: _series(samples, key) for key in MAG}
    spread = {}
    for key, values in series.items():
        cuts = quantiles(values, n=50, method="inclusive")
        spread[key] = cuts[-1] - cuts[0]
    vertical = min(MAG, key=lambda key: spread[key])
    a, b = (key for key in MAG if key != vertical)
    if not spread[a] or not spread[b]:
        raise CalibrationError("two magnetometer axes never changed: the rover did not turn")
    cx, cy, radius = _fit_circle(series[a], series[b])
    xs = [x - cx for x in series[a]]
    ys = [y - cy for y in series[b]]

    headings = [math.degrees(math.atan2(y, x)) for x, y in zip(xs, ys)]
    sweep = abs(sum((h1 - h0 + 180) % 360 - 180 for h0, h1 in zip(headings, headings[1:])))
    if sweep < min_sweep_deg:
        raise CalibrationError(
            f"the heading turned only {sweep:.0f} degrees (at least {min_sweep_deg:.0f}); "
            "turn a full circle slowly")
    radii = [math.hypot(x, y) for x, y in zip(xs, ys)]
    radius_spread = pstdev(radii) / fmean(radii)
    if radius_spread > max_radius_spread:
        raise CalibrationError(
            f"{a} and {b} are not on a circle (radius spread {radius_spread:.0%}, at most "
            f"{max_radius_spread:.0%}); turn slowly on a level floor, away from steel")

    ratio = spread[a] / spread[b]
    notes = [f"{vertical}'s offset needs the rover tilted; not derived here"]
    if not 0.9 <= ratio <= 1.1:
        notes.append(f"{a} and {b} spread {ratio:.2f} apart: soft-iron distortion, "
                     "which this offset does not correct")
    return {"manoeuvre": "mag", "recording": _summary(samples),
            "horizontal_axes": [a, b], "offset": {a: cx, b: cy}, "radius": radius,
            "axis_ratio": ratio, "radius_spread": radius_spread,
            "heading_sweep_deg": sweep, "vertical_axis": vertical,
            "vertical_mean": fmean(series[vertical]), "notes": notes}


# --- driver parameters -------------------------------------------------------

DRIVER_PARAMETERS = (
    "encoder_m_per_count_left", "encoder_m_per_count_right", "odom_track_width",
    "accel_m_s2_per_count", "gyro_rad_s_per_count",
    "gyro_bias_x", "gyro_bias_y", "gyro_bias_z",
)


def _agreeing(name: str, values: Sequence[float], notes: list[str]) -> float:
    """The mean of ``values``, refusing a change of sign, noting a spread over 2 %."""
    mean = fmean(values)
    if any(v * mean <= 0 for v in values):
        raise CalibrationError(f"{name} changes sign between runs: {list(values)}")
    spread = (max(values) - min(values)) / abs(mean)
    if spread > 0.02:
        notes.append(f"{name} varies by {spread:.1%} between runs; measure again")
    return mean


def driver_parameters(results: Sequence[dict]) -> tuple[dict[str, float], list[str]]:
    """ugv_driver's calibration parameters from straight and turn results.

    The encoder scales are the mean over the straight runs; the gyro scale
    (its magnitude: base_imu_link says which way the axis points) and the
    effective track width the mean over the turns, which must have been
    solved with ``--m-per-count``: each turn's track width is recomputed
    from its counts with the straight runs' mean scales, since it follows
    them; the accelerometer scale and the gyro
    bias, the driver's fallback when it cannot estimate one at startup,
    the mean over every still segment. Returns the parameters, in
    ``DRIVER_PARAMETERS`` order, and notes for the operator.
    """
    kinds = {r.get("manoeuvre") for r in results} - {"straight", "turn"}
    if kinds:
        raise CalibrationError(f"not a straight or turn result: {sorted(map(str, kinds))}")
    straights = [r for r in results if r["manoeuvre"] == "straight"]
    turns = [r for r in results if r["manoeuvre"] == "turn"]
    if not straights:
        raise CalibrationError("give at least one straight run's result")
    if not turns:
        raise CalibrationError("give at least one turn's result")
    if any("track_width_m" not in t for t in turns):
        raise CalibrationError(
            "a turn was solved without --m-per-count, so it has no track width")
    stills = [r["still"] for r in results if r.get("still")]
    if not stills:
        raise CalibrationError(
            "no result has a still segment; keep the rover still for 3 s before it moves")
    notes: list[str] = []
    params = {
        "encoder_m_per_count_left": _agreeing(
            "odl's m_per_count", [r["encoders"]["odl"]["m_per_count"] for r in straights], notes),
        "encoder_m_per_count_right": _agreeing(
            "odr's m_per_count", [r["encoders"]["odr"]["m_per_count"] for r in straights], notes),
    }
    scales = (params["encoder_m_per_count_left"], params["encoder_m_per_count_right"])
    tracks = []
    for t in turns:
        used = t.get("m_per_count")
        if used is None:
            raise CalibrationError(
                "a turn result does not say which --m-per-count it was solved with; "
                "solve it again")
        travel = t["wheel_travel_m"]
        left, right = (travel[side] / u * s
                       for side, u, s in zip(("left", "right"), used, scales))
        tracks.append((right - left) / math.radians(t["angle_deg"]))
        if any(abs(u - s) > 0.005 * abs(s) for u, s in zip(used, scales)):
            notes.append(f"a turn solved with --m-per-count {used} has its track width "
                         f"rescaled to the straight runs' {list(scales)}")
    params.update({
        "odom_track_width": _agreeing("the track width", tracks, notes),
        "accel_m_s2_per_count": fmean(s["accel"]["m_s2_per_count"] for s in stills),
    })
    gyro = _agreeing("the gyro scale", [t["gyro"]["rad_s_per_count"] for t in turns], notes)
    params["gyro_rad_s_per_count"] = abs(gyro)
    for key in GYRO:
        params[f"gyro_bias_{key[1]}"] = fmean(s["gyro"]["bias"][key] for s in stills)
    axes = sorted({t["gyro"]["axis"] for t in turns})
    if axes != ["gz"]:
        notes.append(f"the turns show on {', '.join(axes)}, not gz alone: base_imu_link in "
                     "ugv_description must turn the sensor's axes to match")
    if gyro < 0:
        notes.append(f"{axes[0]} falls in a counter-clockwise turn, so the sensor's "
                     f"{axes[0]} points down: base_imu_link in ugv_description must be flipped")
    ups = sorted({s["accel"]["up_axis"] for s in stills})
    if ups != ["+az"]:
        notes.append(f"the accelerometer's up axis is {', '.join(ups)}, not +az")
    return params, notes
