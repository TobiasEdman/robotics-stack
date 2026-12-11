"""ugv_lights: the node that owns the rover's lamps.

Subscribes:
    ~/signal             std_msgs/String       a request: "name" or "name:number"
    ~/clear              std_msgs/String       end a signal now: "name"
    /cmd_vel             geometry_msgs/Twist   "moving" while commands move (auto_moving)
    /ugv_driver/battery  sensor_msgs/BatteryState
                                               "low_battery" while low (auto_low_battery)

Publishes:
    /ugv_driver/lights   geometry_msgs/Vector3 x = base PWM, y = head PWM (0-255),
                                               on each change and every resend_s
    ~/active             std_msgs/String       latched: what each lamp shows,
                                               such as "base=moving head=-"

What a request means, and which signal each lamp shows, is
``signals.py``'s; the signals themselves are the table in
``signals_file`` (``config/signals.yaml``), checked at start-up. An
unknown or unusable request is refused with a warning.

The node owns the lamps: it sends the driver their levels on every
change and again every ``resend_s``, so a driver restarted after it
still gets them, and a raw command on /ugv_driver/lights from elsewhere
lasts only until the next send. To light the lamps by hand, ask for a
signal, such as ``lamps_on``. On shutdown (SIGINT or SIGTERM) the node
turns both lamps off; that reaches the lamps only while the driver runs,
so the driver, too, turns them off when it stops (ugv_driver 0.5.1).

Parameters are checked at start-up and on every set: an unusable value,
a table without a signal an automatic one needs, a ``rover_id`` too
large for a code signal, or a pattern step under two ticks (``tick_hz``,
at most 100) stops start-up or is refused.

Two automatic signals, each off with its parameter:

* ``moving`` (auto_moving): asked for on each /cmd_vel whose linear x
  or angular z is above ``moving_min``; it ends ``hold_s`` after the
  last such command.
* ``low_battery`` (auto_low_battery): asked for on each battery reading
  once the voltage falls below ``battery_low_v``, until it is back at
  ``battery_ok_v`` or above (the pack sags under load), and ends
  ``hold_s`` after the driver stops reporting.

All timing runs on a steady clock, never sim time: the lamps are for
people and cameras in the real world.
"""
from __future__ import annotations

import math
import signal
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist, Vector3
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String

from ugv_lights.patterns import from_spec
from ugv_lights.signals import Arbiter, parse_table

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
MOVING, LOW_BATTERY = "moving", "low_battery"

PARAMETERS = {
    "rover_id": 0,
    "resend_s": 2.0,
    "auto_moving": True,
    "moving_min": 0.01,
    "auto_low_battery": True,
    "battery_low_v": 10.5,
    "battery_ok_v": 10.8,
}
READ_ONLY = {"signals_file": "", "tick_hz": 50.0}
MAX_TICK_HZ = 100.0


def check(values: dict) -> str | None:
    """Why ``values`` (all parameters) cannot be used, the table aside, or None."""
    if not values["rover_id"] >= 0:
        return "rover_id must be 0 or more"
    if not 0 < values["tick_hz"] <= MAX_TICK_HZ:
        return f"tick_hz must be above 0 and at most {MAX_TICK_HZ:g}"
    if not values["resend_s"] > 0:
        return "resend_s must be positive"
    if not values["moving_min"] >= 0:
        return "moving_min must be 0 or more"
    if not 0 < values["battery_low_v"] <= values["battery_ok_v"]:
        return "battery_low_v must be positive and at most battery_ok_v"
    if not all(math.isfinite(v) for v in values.values() if isinstance(v, float)):
        return "every number must be finite"
    return None


class LightsNode(Node):
    def __init__(self, **kwargs):
        super().__init__("ugv_lights", **kwargs)
        try:
            self._set_up()
        except BaseException:
            # No caller gets this node to destroy, so it is done here,
            # not left in the graph (in-process retries would pile them up).
            self.destroy_node()
            raise

    def _set_up(self) -> None:
        """The rest of start-up: parameters, the table, topics and timer."""
        for name, default in READ_ONLY.items():
            self.declare_parameter(name, default, ParameterDescriptor(read_only=True))
        for name, default in PARAMETERS.items():
            self.declare_parameter(name, default)
        values = self._values()
        problem = check(values)
        if problem:
            raise ValueError(problem)
        path = values["signals_file"] or str(
            Path(get_package_share_directory("ugv_lights")) / "config" / "signals.yaml")
        self.signals = parse_table(yaml.safe_load(Path(path).read_text()))
        problem = self._problem(values)  # now only the table can be at fault
        if problem:
            raise ValueError(f"{path}: {problem}")
        self.arbiter = Arbiter(self.signals, rover_id=values["rover_id"])
        self._battery_low = False
        self._sent: tuple[int, int] | None = None
        self._sent_at = 0.0
        self._active_text: str | None = None
        self.add_on_set_parameters_callback(self._on_set_parameters)

        self._lights_pub = self.create_publisher(Vector3, "/ugv_driver/lights", 1)  # the latest
        self._active_pub = self.create_publisher(String, "~/active", LATCHED)
        self.create_subscription(String, "~/signal", self._on_signal, 10)
        self.create_subscription(String, "~/clear", self._on_clear, 10)
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, 10)
        self.create_subscription(BatteryState, "/ugv_driver/battery", self._on_battery, 10)
        self._steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1.0 / values["tick_hz"], self.tick, clock=self._steady)
        self.get_logger().info(
            f"{len(self.signals)} signals from {path}; rover_id {values['rover_id']}")

    def _values(self) -> dict:
        return {name: self.get_parameter(name).value for name in (*READ_ONLY, *PARAMETERS)}

    def _problem(self, values: dict) -> str | None:
        """Why ``values`` cannot be used with this node's table, or None.

        One check for start-up and for every later set: the parameters
        themselves, the signals the automatic ones need, ``rover_id`` in
        each code signal's bits, and no step shorter than two ticks, which
        the tick would alias.
        """
        problem = check(values)
        if problem:
            return problem
        for name, switch in ((MOVING, "auto_moving"), (LOW_BATTERY, "auto_low_battery")):
            if values[switch] and name not in self.signals:
                return f"the table has no {name} signal, which {switch} needs"
        shortest = 2.0 / values["tick_hz"]
        for entry in self.signals.values():
            pattern = entry.compiled
            if pattern is None:  # a code: its pattern depends on the number
                try:
                    pattern = from_spec(entry.pattern, payload=values["rover_id"])
                except ValueError as exc:
                    return f"rover_id {values['rover_id']} for {entry.name}: {exc}"
            step = min(seconds for _, seconds in pattern.steps)
            if step < shortest:
                return (f"{entry.name} has a {step:g} s step, under two ticks "
                        f"({shortest:g} s at tick_hz {values['tick_hz']:g})")
        return None

    def _on_set_parameters(self, parameters) -> SetParametersResult:
        values = self._values()
        values.update({p.name: p.value for p in parameters})
        problem = self._problem(values)
        if problem is None and any(p.name == "rover_id" for p in parameters):
            self.arbiter.rover_id = values["rover_id"]
        return SetParametersResult(successful=problem is None, reason=problem or "")

    def steady_s(self) -> float:
        """Seconds on the steady clock; the tests set their own."""
        return self._steady.now().nanoseconds / 1e9

    def _param(self, name):
        return self.get_parameter(name).value

    def _request(self, text: str) -> None:
        try:
            self.arbiter.request(text, self.steady_s())
        except ValueError as exc:
            self.get_logger().warning(f"refused {text!r}: {exc}")

    def _on_signal(self, msg: String) -> None:
        self._request(msg.data)

    def _on_clear(self, msg: String) -> None:
        try:
            self.arbiter.clear(msg.data.strip())
        except ValueError as exc:
            self.get_logger().warning(f"refused clear {msg.data!r}: {exc}")

    def _on_cmd_vel(self, msg: Twist) -> None:
        minimum = self._param("moving_min")
        if self._param("auto_moving") and (
                abs(msg.linear.x) > minimum or abs(msg.angular.z) > minimum):
            self._request(MOVING)

    def _on_battery(self, msg: BatteryState) -> None:
        if not self._param("auto_low_battery") or not math.isfinite(msg.voltage):
            return
        if msg.voltage < self._param("battery_low_v"):
            self._battery_low = True
        elif msg.voltage >= self._param("battery_ok_v"):
            self._battery_low = False
        if self._battery_low:
            self._request(LOW_BATTERY)

    def tick(self) -> None:
        now = self.steady_s()
        lamps = self.arbiter.lamps(now)
        levels = (lamps["base"][0], lamps["head"][0])
        if levels != self._sent or now - self._sent_at >= self._param("resend_s"):
            self._send(*levels)
            self._sent, self._sent_at = levels, now
        text = f"base={lamps['base'][1] or '-'} head={lamps['head'][1] or '-'}"
        if text != self._active_text:
            self._active_pub.publish(String(data=text))
            self._active_text = text

    def _send(self, base: int, head: int) -> None:
        self._lights_pub.publish(Vector3(x=float(base), y=float(head), z=0.0))

    def turn_off(self) -> None:
        """Both lamps off, waiting up to 0.5 s for the driver to have it."""
        self._send(0, 0)
        self._lights_pub.wait_for_all_acked(Duration(seconds=0.5))


def _stop(signum, frame):
    """The first SIGINT or SIGTERM: ignore the rest, and unwind to the cleanup."""
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    raise KeyboardInterrupt


def main(args=None):
    # rclpy's own SIGINT handler would shut the context down before the
    # lamps could be turned off. With it off, the first SIGINT or SIGTERM
    # (Ctrl-C, launch's SIGINT and later SIGTERM, systemd) unwinds to the
    # cleanup below, and the ones after it are ignored, so the second
    # SIGINT that a terminal and launch both send cannot cut the cleanup.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)
    node = None
    try:
        node = LightsNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.turn_off()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
