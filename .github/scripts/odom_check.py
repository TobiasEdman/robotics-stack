"""Strict check that the simulated rover's odometry moved.

The ros2-sim smoke drives /cmd_vel and, while the rover drives, reads

    ros2 topic echo --once --no-lost-messages \
        --field pose.pose.position.x /diff_drive_controller/odom

An earlier check fed the first output line to awk, which compared the
text "A message was lost!!!" as a string and passed it.
This check accepts only one finite decimal number, optionally followed by
ros2's "---" separator, and requires it to be above --min. The reader
passes --no-lost-messages because, while the rover drives, echo prints
that report next to the value; a reading that still has it is rejected.

Usage, as the workflow runs it (the reader command follows "--"):

    odom_check.py --min 0.01 --reads 3 --wait 30 --annotate -- timeout 5s ros2 topic echo ...

or with one reading on stdin:

    printf '0.17\\n---\\n' | odom_check.py --min 0.01

A reading with no valid number (empty, text, NaN, inf, several values) is
read again, at most --reads times. A valid number at or below --min is read
again while the drive goes on, until --wait seconds have passed since the
first reading; without --wait it fails at once. A busy world can run far
below real time, so the check waits for the rover to move rather than for
a fixed time. Nothing passes without a number. When the readings without a
number run out after a valid low number was read, the result is "did not
move".

Exit codes: 0 moved; 1 a number at or below --min; 2 usage error;
3 no valid number in any reading.
"""
from __future__ import annotations

import argparse
import math
import re
import subprocess
import sys
import time

MOVED = 0
NOT_MOVED = 1
NO_NUMBER = 3

# ASCII digits only: Python's float() also accepts "nan", "inf", "1_0" and
# non-ASCII digits, none of which ros2 prints for a float field.
DECIMAL = re.compile(r"[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)(?:[eE][+-]?[0-9]+)?")
SEPARATOR = "---"


class NoNumber(ValueError):
    """The reading holds no single finite decimal number."""


def parse_odom_x(text: str) -> float:
    """Return the one value in ``text``, or raise ``NoNumber`` saying why."""
    values = [s for s in (line.strip() for line in text.splitlines()) if s and s != SEPARATOR]
    if not values:
        raise NoNumber("empty output")
    if len(values) > 1:
        raise NoNumber(f"expected one value, got {len(values)} lines: {values!r}")
    value = values[0]
    if not DECIMAL.fullmatch(value):
        raise NoNumber(f"not a finite decimal number: {value!r}")
    x = float(value)
    if not math.isfinite(x):  # e.g. 1e999 overflows to inf
        raise NoNumber(f"not finite: {value!r}")
    return x


def check(text: str, minimum: float) -> tuple[int, str]:
    """Classify one reading as (exit code, message)."""
    try:
        x = parse_odom_x(text)
    except NoNumber as exc:
        return NO_NUMBER, f"no valid odometry reading ({exc})"
    if x > minimum:
        return MOVED, f"rover moved: odom x = {x!r} m > {minimum:g} m"
    return NOT_MOVED, f"rover did not move: odom x = {x!r} m, need > {minimum:g} m"


def read_once(command: list[str], timeout: float) -> str:
    try:
        done = subprocess.run(
            command, stdout=subprocess.PIPE, text=True, errors="replace",
            timeout=timeout, check=False,
        )
    except subprocess.TimeoutExpired:
        print(f"reader timed out after {timeout:g} s", flush=True)
        return ""
    except OSError as exc:
        print(f"reader failed to start: {exc}", flush=True)
        return ""
    if done.returncode != 0:
        print(f"reader exited {done.returncode}", flush=True)
    return done.stdout


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--min", type=float, default=0.01, dest="minimum",
                        help="required odometry x in m, exclusive (default 0.01)")
    parser.add_argument("--reads", type=int, default=3,
                        help="readings to try when one has no valid number (default 3)")
    parser.add_argument("--pause", type=float, default=1.0,
                        help="seconds between readings (default 1)")
    parser.add_argument("--read-timeout", type=float, default=15.0,
                        help="guard per reading, in seconds (default 15)")
    parser.add_argument("--wait", type=float, default=0.0,
                        help="seconds to keep reading a number at or below --min "
                             "while the drive goes on (default 0: fail at once)")
    parser.add_argument("--annotate", action="store_true",
                        help="print a GitHub ::error:: line on failure")
    parser.add_argument("command", nargs=argparse.REMAINDER,
                        help="-- reader command; without one, read stdin once")
    args = parser.parse_args(argv)
    command = args.command[1:] if args.command[:1] == ["--"] else args.command
    if not math.isfinite(args.minimum):
        parser.error("--min must be finite")
    if args.reads < 1:
        parser.error("--reads must be >= 1")
    if not (math.isfinite(args.wait) and args.wait >= 0):
        parser.error("--wait must be finite and >= 0")
    if args.wait and not command:
        parser.error("--wait needs a reader command")

    reads = args.reads if command else 1
    deadline = time.monotonic() + args.wait
    code, message = NO_NUMBER, "no reading taken"
    low = None  # the last reading with a valid number at or below --min
    n = no_number = 0
    while True:
        n += 1
        raw = read_once(command, args.read_timeout) if command else sys.stdin.read()
        code, message = check(raw, args.minimum)
        print(f"odom x while driving (read {n}): {raw.strip()!r} -> {message}", flush=True)
        if code == MOVED:
            break
        if code == NO_NUMBER:
            no_number += 1
            if no_number >= reads:
                # A valid low number was read earlier: the rover did not move
                # as far as any valid reading shows. Say that the cap ended
                # the run too: a rejected reading may hold a larger value.
                if low is not None:
                    code, message = low[0], (f"{low[1]}; then {reads} readings without "
                                             f"a valid number (last: {message})")
                break
        else:
            low = code, message
            if time.monotonic() >= deadline:
                break
        time.sleep(args.pause)
    if code != MOVED and args.annotate:
        print(f"::error::drive odometry check failed: {message}", flush=True)
    return code


if __name__ == "__main__":
    sys.exit(main())
