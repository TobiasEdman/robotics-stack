"""Ask ugv_lights for signals from another node.

    from ugv_lights.client import LightsClient

    lights = LightsClient(self)          # in a Node's __init__
    ...
    if lights.ready():                   # later, e.g. in a timer
        lights.signal("about_to_move")   # holds for the signal's hold_s
        lights.signal("code", 42)        # flash 42 for other rovers
        lights.clear("code")

Requests are plain messages, not latched: one sent before lights_node
has matched the publisher, as in the first moments after either node
starts, is lost, and one sent while lights_node restarts is forgotten.
So ask from a timer or a loop, not once: a signal with a hold time ends
that long after the latest request, so a state that lasts, such as
waiting at a wall, is asked for more often than its ``hold_s``; and a
signal with ``hold_s`` 0 (until cleared) is asked for again now and
then, which is cheap, since the same request extends it without
restarting its pattern. ``ready`` says whether lights_node is listening.

The names and their patterns are ugv_lights' ``config/signals.yaml``; a
name the node does not know is refused there, with a warning in its log.
"""
from __future__ import annotations

from rclpy.node import Node
from std_msgs.msg import String


class LightsClient:
    def __init__(self, node: Node, lights_node: str = "/ugv_lights"):
        self._signal = node.create_publisher(String, f"{lights_node}/signal", 10)
        self._clear = node.create_publisher(String, f"{lights_node}/clear", 10)

    def ready(self) -> bool:
        """Whether lights_node listens, so that a request now arrives."""
        return self._signal.get_subscription_count() > 0

    def signal(self, name: str, number: int | None = None) -> None:
        """Start or extend ``name``; a ``code`` signal flashes ``number``."""
        self._signal.publish(String(data=name if number is None else f"{name}:{number}"))

    def clear(self, name: str) -> None:
        """End ``name`` now."""
        self._clear.publish(String(data=name))
