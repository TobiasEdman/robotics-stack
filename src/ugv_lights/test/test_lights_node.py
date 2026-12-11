"""Node tests for lights_node and the client.

Need rclpy, so they run in the ros:jazzy CI job and are skipped where ROS
is not installed. Each node lives in a namespace of its own, with its
absolute topics remapped under it, so a running rover or sim is untouched.
The node's steady clock is the test's: the test sets the time and calls
``tick`` itself (the node's own timer also ticks, on the same clock).
"""
from __future__ import annotations

import os
import sys
import time
from pathlib import Path

import pytest

rclpy = pytest.importorskip("rclpy")

import yaml  # noqa: E402  (a test_depend; a missing one must fail, not skip)
from geometry_msgs.msg import Twist, Vector3  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from sensor_msgs.msg import BatteryState  # noqa: E402
from std_msgs.msg import String  # noqa: E402

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE))

from ugv_lights.client import LightsClient  # noqa: E402
from ugv_lights.lights_node import LATCHED, LightsNode  # noqa: E402
from ugv_lights.patterns import from_spec  # noqa: E402

TABLE = PACKAGE / "config" / "signals.yaml"
COUNT = [0]


@pytest.fixture(scope="module", autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


class Rig:
    """A lights node, a world node talking to it, and what it sends."""

    def __init__(self, table=TABLE, **parameters):
        COUNT[0] += 1
        self.ns = f"/lights_test_{os.getpid()}_{COUNT[0]}"
        remaps = []
        for topic in ("/cmd_vel", "/ugv_driver/lights", "/ugv_driver/battery"):
            remaps += ["-r", f"{topic}:={self.ns}{topic}"]
        overrides = [Parameter("signals_file", value=str(table))]
        overrides += [Parameter(k, value=v) for k, v in parameters.items()]
        self.node = LightsNode(namespace=self.ns, parameter_overrides=overrides,
                               cli_args=["--ros-args", *remaps])
        self.t = 1000.0
        self.node.steady_s = lambda: self.t
        self.world = rclpy.create_node(f"world_{COUNT[0]}", namespace=self.ns)
        self.lights, self.active = [], []
        self.world.create_subscription(Vector3, f"{self.ns}/ugv_driver/lights",
                                       lambda m: self.lights.append((m.x, m.y)), 100)
        self.world.create_subscription(String, f"{self.ns}/ugv_lights/active",
                                       lambda m: self.active.append(m.data), LATCHED)
        self.client = LightsClient(self.world, lights_node=f"{self.ns}/ugv_lights")
        self.cmd_vel = self.world.create_publisher(Twist, f"{self.ns}/cmd_vel", 10)
        self.battery = self.world.create_publisher(
            BatteryState, f"{self.ns}/ugv_driver/battery", 10)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.executor.add_node(self.world)
        self.spin_until(lambda: self.node.count_subscribers(f"{self.ns}/ugv_driver/lights") > 0
                        and self.world.count_subscribers(f"{self.ns}/ugv_lights/signal") > 0)

    def close(self):
        self.executor.shutdown()
        self.node.destroy_node()
        self.world.destroy_node()

    def spin_until(self, done, timeout=3.0):
        end = time.monotonic() + timeout
        while not done():
            assert time.monotonic() < end, "timed out"
            self.executor.spin_once(timeout_sec=0.01)

    def spin(self, seconds=0.2):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.01)

    def shows(self, channel="base"):
        return self.node.arbiter.lamps(self.t)[channel][1]

    def sent_at(self, t):
        """Tick at time ``t``; the (base, head) levels the driver then has."""
        self.t = t
        self.node.tick()
        base, head = self.node._sent
        self.spin_until(lambda: self.lights and self.lights[-1] == (float(base), float(head)))
        return self.lights[-1]

    def receive(self, publish, shown, channel="base"):
        publish()
        self.spin_until(lambda: self.shows(channel) == shown)


@pytest.fixture
def rig():
    rigs = []

    def make(**kwargs):
        rigs.append(Rig(**kwargs))
        return rigs[-1]
    yield make
    for r in rigs:
        r.close()


def twist(v=0.0, w=0.0):
    msg = Twist()
    msg.linear.x, msg.angular.z = v, w
    return msg


def battery(volts):
    return BatteryState(voltage=volts)


def test_dark_until_asked(rig):
    r = rig()
    r.spin_until(lambda: r.sent_at(r.t) is not None)
    assert r.lights[-1] == (0.0, 0.0)
    r.spin_until(lambda: r.active)
    assert r.active[-1] == "base=- head=-"


def test_a_signal_by_name_and_its_clear(rig):
    r = rig()
    r.receive(lambda: r.client.signal("lamps_on"), "lamps_on")
    r.spin_until(lambda: r.sent_at(r.t) == (255.0, 255.0))
    r.spin_until(lambda: r.active and r.active[-1] == "base=lamps_on head=lamps_on")
    r.receive(lambda: r.client.clear("lamps_on"), None)
    r.spin_until(lambda: r.sent_at(r.t) == (0.0, 0.0))


def test_moving_follows_cmd_vel_and_ends_after_its_hold(rig):
    r = rig()
    r.receive(lambda: r.cmd_vel.publish(twist(0.1)), "moving")
    start = r.t
    assert r.sent_at(start + 0.1) == (255.0, 0.0)   # a 1 Hz blink, on first
    assert r.sent_at(start + 0.55) == (0.0, 0.0)    # its dark half, still held
    assert r.shows() == "moving"
    r.t = start + 0.65
    assert r.shows() is None                        # 0.6 s after the last command


@pytest.mark.parametrize("cmd", [twist(), twist(0.005, -0.005), twist(0.0, 0.0)])
def test_still_commands_are_not_moving(rig, cmd):
    r = rig()
    r.cmd_vel.publish(cmd)
    r.spin()
    assert r.shows() is None


def test_turning_in_place_is_moving(rig):
    r = rig()
    r.receive(lambda: r.cmd_vel.publish(twist(0.0, -0.5)), "moving")


def test_auto_moving_off(rig):
    r = rig(auto_moving=False)
    r.cmd_vel.publish(twist(0.2))
    r.spin()
    assert r.shows() is None


def test_low_battery_with_hysteresis(rig):
    r = rig()
    r.battery.publish(battery(10.6))
    r.spin()
    assert r.shows() is None                        # not low yet
    r.receive(lambda: r.battery.publish(battery(10.4)), "low_battery")
    r.t += 4.0
    r.battery.publish(battery(10.7))                # sagging back: still low
    r.spin_until(lambda: r.node.arbiter._active["low_battery"].until_s == r.t + 5.0)
    r.t += 4.0
    assert r.shows() == "low_battery"               # extended by the 10.7 reading
    r.battery.publish(battery(10.9))                # back: no more requests
    r.spin()
    r.t += 1.5  # the 10.7 reading's hold has ended; a request at 10.9 would still show
    assert r.shows() is None


def test_low_battery_ignores_a_reading_without_voltage(rig):
    r = rig()
    r.battery.publish(battery(float("nan")))
    r.spin()
    assert r.shows() is None
    r.receive(lambda: r.battery.publish(battery(10.0)), "low_battery")
    until = r.node.arbiter._active["low_battery"].until_s
    r.t += 2.0
    r.battery.publish(battery(float("nan")))        # while low: not a low reading either
    r.spin()
    assert r.node.arbiter._active["low_battery"].until_s == until


def test_moving_outranks_the_lamps_but_not_low_battery(rig):
    r = rig()
    r.receive(lambda: r.client.signal("lamps_on"), "lamps_on")
    r.receive(lambda: r.cmd_vel.publish(twist(0.1)), "moving")
    assert r.shows("head") == "lamps_on"
    r.receive(lambda: r.battery.publish(battery(10.0)), "low_battery")


def frame(pattern, start):
    """Times every 0.25 s through one whole frame, and the base level due at each."""
    times = [start + 0.25 * i + 0.1 for i in range(round(pattern.period / 0.25))]
    return times, [float(round(255 * pattern.level(t - start))) for t in times]


def test_code_flashes_the_number_or_the_rover_id(rig):
    r = rig(rover_id=7)
    spec = yaml.safe_load(TABLE.read_text())["signals"]["code"]["pattern"]
    r.receive(lambda: r.client.signal("code"), "code")
    assert r.node.arbiter._active["code"].number == 7
    times, own = frame(from_spec(spec, payload=7), r.t)
    assert [r.sent_at(t)[0] for t in times] == own
    r.client.signal("code", 42)
    r.spin_until(lambda: r.node.arbiter._active["code"].number == 42)
    times, other = frame(from_spec(spec, payload=42), r.t)
    assert [r.sent_at(t)[0] for t in times] == other
    assert other != frame(from_spec(spec, payload=7), r.t)[1]


@pytest.mark.parametrize("text", ["nope", "moving:3", "code:256", "code:x"])
def test_refused_requests_change_nothing(rig, text):
    r = rig()
    r.world.create_publisher(String, f"{r.ns}/ugv_lights/signal", 10).publish(String(data=text))
    r.spin()
    assert r.shows() is None and r.shows("head") is None


def test_unchanged_levels_are_sent_again_every_resend_s(rig):
    r = rig(resend_s=1.0)
    r.sent_at(r.t)
    r.spin_until(lambda: r.lights)
    count = len(r.lights)
    r.sent_at(r.t + 0.5)
    r.spin()
    assert len(r.lights) == count                   # nothing changed, not yet due
    r.sent_at(r.t + 0.6)
    r.spin_until(lambda: len(r.lights) == count + 1)


def test_turn_off_darkens_both_lamps(rig):
    r = rig()
    r.receive(lambda: r.client.signal("lamps_on"), "lamps_on")
    r.spin_until(lambda: r.sent_at(r.t) == (255.0, 255.0))
    r.node.turn_off()
    r.spin_until(lambda: r.lights[-1] == (0.0, 0.0))


@pytest.mark.parametrize("parameters", [
    {"rover_id": 256},          # the table's code has 8 bits
    {"rover_id": -1},
    {"battery_low_v": 11.0, "battery_ok_v": 10.8},
    {"resend_s": 0.0},
    {"tick_hz": 0.0},
    {"tick_hz": 150.0},         # above MAX_TICK_HZ
    {"tick_hz": 15.0},          # error's 0.1 s blink steps are under two ticks
    {"moving_min": float("nan")},
])
def test_unusable_parameters_stop_start_up(rig, parameters):
    with pytest.raises(ValueError):
        rig(**parameters)


def test_a_step_under_two_ticks_stops_start_up(rig, tmp_path):
    table = yaml.safe_load(TABLE.read_text())
    table["signals"]["error"]["pattern"] = {"kind": "blink", "hz": 20.0}  # steps of 0.025 s
    path = tmp_path / "signals.yaml"
    path.write_text(yaml.safe_dump(table))
    with pytest.raises(ValueError, match="error has a 0.025 s step"):
        rig(table=path)              # two ticks at 50 Hz are 0.04 s
    rig(table=path, tick_hz=100.0)   # and at 100 Hz 0.02 s


def test_a_table_without_moving_needs_auto_moving_off(rig, tmp_path):
    table = yaml.safe_load(TABLE.read_text())
    del table["signals"]["moving"]
    path = tmp_path / "signals.yaml"
    path.write_text(yaml.safe_dump(table))
    with pytest.raises(ValueError, match="auto_moving"):
        rig(table=path)
    rig(table=path, auto_moving=False)


def test_a_broken_table_stops_start_up(rig, tmp_path):
    path = tmp_path / "signals.yaml"
    path.write_text("signals:\n  x: {channels: [tail]}\n")
    with pytest.raises(ValueError):
        rig(table=path)


ABSENT = object()  # a table path that names no file


def interrupted(*args, **kwargs):
    raise KeyboardInterrupt  # what Ctrl-C raises mid-start-up


# Each start-up fails at its own step: the message says which.
@pytest.mark.parametrize("parameters, table, interrupt, raised, message", [
    ({"rover_id": -1}, None, False, ValueError,     # refused before the table is read
     r"^rover_id must be 0 or more$"),
    ({"tick_hz": 15.0}, None, False, ValueError,    # refused with the table
     r"signals\.yaml: \w+ has a [\d.]+ s step, under two ticks"),
    ({}, "signals:\n  x: {channels: [tail]}\n", False, ValueError,  # a broken table
     r"^x: needs exactly "),
    ({}, ABSENT, False, FileNotFoundError, r"signals\.yaml"),  # no table at all
    ({}, None, True, KeyboardInterrupt, None),      # Ctrl-C once its topics exist
], ids=["parameter", "with-table", "broken-table", "missing-table", "interrupted-late"])
def test_a_refused_start_up_leaves_no_node_behind(rig, monkeypatch, tmp_path, parameters,
                                                  table, interrupt, raised, message):
    """The node is destroyed, not left in the graph: a
    supervisor that retries in-process would otherwise pile them up. That
    holds for a Ctrl-C too, which is not an Exception."""
    destroyed, destroy_node = [], LightsNode.destroy_node

    def spy(node):
        key = (node.get_name(), node.get_namespace())
        destroyed.append((key, key in node.get_node_names_and_namespaces()))
        return destroy_node(node)
    monkeypatch.setattr(LightsNode, "destroy_node", spy)
    if interrupt:
        monkeypatch.setattr(LightsNode, "create_timer", interrupted)
    if table is not None:
        path = tmp_path / "signals.yaml"
        if table is not ABSENT:
            path.write_text(table)
        parameters = {**parameters, "table": path}
    probe = rclpy.create_node(f"probe_{os.getpid()}_{COUNT[0]}")
    try:
        with pytest.raises(raised, match=message):
            rig(**parameters)
        assert len(destroyed) == 1                  # once, by the constructor itself
        key, listed_before = destroyed[0]
        assert listed_before and key not in probe.get_node_names_and_namespaces()
    finally:
        probe.destroy_node()


def test_parameters_set_later_are_checked(rig):
    r = rig()
    result = r.node.set_parameters([Parameter("rover_id", value=300)])[0]
    assert not result.successful and "rover_id" in result.reason
    assert r.node.set_parameters([Parameter("rover_id", value=9)])[0].successful
    assert r.node.arbiter.rover_id == 9
    bad = r.node.set_parameters([Parameter("battery_ok_v", value=10.0)])[0]
    assert not bad.successful


def test_an_automatic_signal_switched_on_later_needs_its_signal(rig, tmp_path):
    table = yaml.safe_load(TABLE.read_text())
    del table["signals"]["moving"]
    path = tmp_path / "signals.yaml"
    path.write_text(yaml.safe_dump(table))
    r = rig(table=path, auto_moving=False)
    result = r.node.set_parameters([Parameter("auto_moving", value=True)])[0]
    assert not result.successful and "auto_moving" in result.reason
    assert r.node.get_parameter("auto_moving").value is False


def test_the_shipped_table_is_valid_and_has_the_automatic_signals():
    from ugv_lights.signals import parse_table
    signals = parse_table(yaml.safe_load(TABLE.read_text()))
    assert {"moving", "low_battery", "code", "lamps_on"} <= set(signals)
    assert signals["low_battery"].priority > signals["moving"].priority
    # Signals for people stay on the base lamps; the head lamp is for light.
    assert all(s.channels == ("base",) for n, s in signals.items()
               if n not in ("headlight", "lamps_on"))
