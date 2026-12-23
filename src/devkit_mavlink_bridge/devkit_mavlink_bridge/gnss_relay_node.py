"""Relay the best flight-controller fix onto /gnss/fix for the UI and map anchoring.

Priority: fc/ekf_fix, fc/gps1/fix, fc/gps2/fix. The first one with a usable position that
arrived within max_age_s is republished unchanged. Nothing is published when none qualifies,
so consumers see no fix instead of a stale or NaN one.

Run only with the MAVLink bridge. FusionCore and ublox_dgnss publish /gnss/fix themselves.
"""

import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix

from devkit_mavlink_bridge.modules.gnss_relay import select_fix

SOURCES = ('fc/ekf_fix', 'fc/gps1/fix', 'fc/gps2/fix')


class GnssRelayNode(Node):
    """Republish the highest-priority usable fix on /gnss/fix at publish_rate_hz."""

    def __init__(self) -> None:
        super().__init__('gnss_relay')
        self.declare_parameter('max_age_s', 2.0)
        self.declare_parameter('publish_rate_hz', 5.0)
        self.declare_parameter('output_topic', 'gnss/fix')
        self._max_age_s = float(self.get_parameter('max_age_s').value)
        self._latest = {topic: (None, 0.0) for topic in SOURCES}
        self._selected = None
        self._pub = self.create_publisher(
            NavSatFix, self.get_parameter('output_topic').value, 10)
        for topic in SOURCES:
            self.create_subscription(
                NavSatFix, topic, lambda msg, t=topic: self._on_fix(t, msg), 10)
        self.create_timer(1.0 / float(self.get_parameter('publish_rate_hz').value), self._tick)

    def _on_fix(self, topic: str, msg: NavSatFix) -> None:
        """Keep the latest message and its wall-clock arrival time for a source."""
        self._latest[topic] = (msg, time.monotonic())

    def _tick(self) -> None:
        """Publish the best fresh usable fix and log source changes."""
        now = time.monotonic()
        chosen = None
        for topic in SOURCES:
            if select_fix([self._latest[topic]], now, self._max_age_s) is not None:
                chosen = topic
                break
        if chosen != self._selected:
            self._selected = chosen
            self.get_logger().info(f'gnss_relay source: {chosen or "none (no usable fix)"}')
        if chosen is not None:
            self._pub.publish(self._latest[chosen][0])


def main() -> None:
    """Spin the relay node."""
    rclpy.init()
    node = GnssRelayNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        # Ctrl+C is the normal way to stop this; exit quietly.
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
