"""ugv_calibrate: record the raw ESP32 feedback and derive its scales.

    ros2 run ugv_driver ugv_calibrate record straight.jsonl [--duration 30]
    ros2 run ugv_driver ugv_calibrate straight straight.jsonl --distance-m 2.00 \\
        [--commanded 0.2]
    ros2 run ugv_driver ugv_calibrate turn turn.jsonl --angle-deg 360 \\
        [--m-per-count LEFT RIGHT]
    ros2 run ugv_driver ugv_calibrate mag mag.jsonl
    ros2 run ugv_driver ugv_calibrate params straight.json turn.json \\
        [-o calibration.yaml]

``record`` subscribes to the driver's ~/feedback/raw and writes one JSON
line per message until Ctrl-C or ``--duration``; it never overwrites a
file. It is the only subcommand that needs ROS: the solvers are plain
Python and also run off the rover, as ``python3 -m ugv_driver.calibrate``.
A solver prints its result as JSON on stdout; save it to a file for
``params``, which turns straight and turn results into the driver's
calibration parameters, a file for hardware.launch.py's calibration_file.
A recording, measurement or result it cannot use exits 1 with the reason
on stderr; a usage error exits 2.

The procedure: with the driver running, record a straight drive over a
distance measured with a tape, then a turn in place by a measured angle
(and, for the magnetometer, a slow full turn on a level floor away from
steel), each in its own recording that starts and ends with the rover
still. Solve each, then pass the straight and turn results to ``params``.
"""
from __future__ import annotations

import argparse
import json
import os
import sys
from datetime import datetime, timezone
from typing import Optional, Sequence

from ugv_driver import calibration
from ugv_driver.calibration import CalibrationError

DEFAULT_TOPIC = "/ugv_driver/feedback/raw"


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="ugv_calibrate", description="Calibrate the rover's raw T=1001 feedback.")
    sub = parser.add_subparsers(dest="command", required=True)

    record = sub.add_parser("record", help="record ~/feedback/raw as JSON lines")
    record.add_argument("output", help="new file to write")
    record.add_argument("--topic", default=DEFAULT_TOPIC)
    record.add_argument("--duration", type=float, help="seconds (default: until Ctrl-C)")

    straight = sub.add_parser("straight", help="drive over a measured distance")
    straight.add_argument("--distance-m", type=float, required=True,
                          help="measured distance, negative when driven backwards")
    straight.add_argument("--commanded", type=float,
                          help="the T=1 L/R value sent (the /cmd_vel linear.x)")

    turn = sub.add_parser("turn", help="turn in place by a measured angle")
    turn.add_argument("--angle-deg", type=float, required=True,
                      help="measured angle, counter-clockwise seen from above")
    turn.add_argument("--m-per-count", type=float, nargs=2, metavar=("LEFT", "RIGHT"),
                      help="odl and odr scales from the straight run")

    sub.add_parser("mag", help="turn slowly through a full circle")

    for solver in (straight, turn, sub.choices["mag"]):
        solver.add_argument("recording", help="file written by record")
        solver.add_argument("--max-gap", type=float, default=0.5,
                            help="longest gap between messages, s (default 0.5)")

    params = sub.add_parser("params", help="driver parameters from straight and turn results")
    params.add_argument("results", nargs="+", help="JSON results of straight and turn")
    params.add_argument("-o", "--output", help="new parameter file (default: stdout)")
    return parser


def _parameter_file(params: dict[str, float], notes: list[str], sources: list[str]) -> str:
    """The parameters as a ROS 2 parameter file for the ugv_driver node."""
    stamp = datetime.now(timezone.utc).isoformat(timespec="seconds")
    lines = [f"# ugv_driver calibration, written by ugv_calibrate params at {stamp}",
             f"# (the rover's clock may read 1970) from: {', '.join(sources)}"]
    lines += [f"# NOTE: {note}" for note in notes]
    lines += ["ugv_driver:", "  ros__parameters:"]
    lines += [f"    {name}: {float(value)!r}" for name, value in params.items()]
    return "\n".join(lines) + "\n"


def _params(paths: list[str], output: Optional[str]) -> int:
    results = []
    for path in paths:
        try:
            with open(path, encoding="utf-8") as f:
                results.append(json.load(f))
        except OSError as exc:
            raise CalibrationError(f"cannot read {path}: {exc.strerror}") from None
        except json.JSONDecodeError as exc:
            raise CalibrationError(f"{path} is not a solver result ({exc.msg})") from None
        if not isinstance(results[-1], dict):
            raise CalibrationError(f"{path} is not a solver result")
    params, notes = calibration.driver_parameters(results)
    text = _parameter_file(params, notes, [os.path.basename(p) for p in paths])
    for note in notes:
        print(f"ugv_calibrate: note: {note}", file=sys.stderr)
    if output is None:
        sys.stdout.write(text)
        return 0
    try:
        with open(output, "x", encoding="utf-8") as f:
            f.write(text)
    except FileExistsError:
        raise CalibrationError(f"{output} exists; write to a new file") from None
    except OSError as exc:
        raise CalibrationError(f"cannot create {output}: {exc.strerror}") from None
    print(f"ugv_calibrate: parameters written to {output}", file=sys.stderr)
    return 0


def _load(path: str, max_gap_s: float) -> list[calibration.Sample]:
    try:
        with open(path, encoding="utf-8") as recording:
            return calibration.load_recording(recording, max_gap_s=max_gap_s)
    except OSError as exc:
        raise CalibrationError(f"cannot read {path}: {exc.strerror}") from None


def _record(path: str, topic: str, duration: Optional[float], ros_args: list[str]) -> int:
    if duration is not None and not duration > 0:
        raise CalibrationError(f"--duration must be positive, not {duration}")
    # Create the file before ROS starts, so an existing one is refused at once.
    try:
        out = open(path, "x", encoding="utf-8", buffering=1)
    except FileExistsError:
        raise CalibrationError(f"{path} exists; record to a new file") from None
    except OSError as exc:
        raise CalibrationError(f"cannot create {path}: {exc.strerror}") from None
    count = 0
    try:
        with out:
            try:
                from ugv_driver.recorder import record
            except ImportError as exc:
                raise CalibrationError(
                    f"record needs ROS ({exc.name} is missing): source the ROS "
                    "environment first") from None
            count = record(out, topic, duration, ros_args)
    finally:
        # An empty file would only block the next attempt. Whatever was
        # written is kept, even when recording ended in an error.
        if os.path.exists(path) and not os.path.getsize(path):
            os.unlink(path)
    if not count:
        raise CalibrationError(f"no message arrived on {topic}; is the driver running?")
    print(f"ugv_calibrate: {count} messages written to {path}", file=sys.stderr)
    return 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    ros_args: list[str] = []
    if "--ros-args" in argv:
        split = argv.index("--ros-args")
        argv, ros_args = argv[:split], argv[split:]
    args = _parser().parse_args(argv)
    try:
        if args.command == "record":
            return _record(args.output, args.topic, args.duration, ros_args)
        if args.command == "params":
            return _params(args.results, args.output)
        samples = _load(args.recording, args.max_gap)
        if args.command == "straight":
            result = calibration.solve_straight(samples, args.distance_m,
                                                commanded=args.commanded)
        elif args.command == "turn":
            result = calibration.solve_turn(
                samples, args.angle_deg,
                m_per_count=tuple(args.m_per_count) if args.m_per_count else None)
        else:
            result = calibration.solve_mag(samples)
    except CalibrationError as exc:
        print(f"ugv_calibrate: {exc}", file=sys.stderr)
        return 1
    json.dump(result, sys.stdout, indent=2, allow_nan=False)
    print()
    return 0


if __name__ == "__main__":
    sys.exit(main())
