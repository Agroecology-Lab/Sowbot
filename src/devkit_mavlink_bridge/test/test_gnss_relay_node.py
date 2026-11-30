"""Exercise the relay through its subscription, timer and publisher doubles."""

import sys
import unittest
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock, patch

from test_bridge_node import FakeNode

with patch.dict(sys.modules, {
        'rclpy': ModuleType('rclpy'),
        'rclpy.node': SimpleNamespace(Node=FakeNode),
        'sensor_msgs': ModuleType('sensor_msgs'),
        'sensor_msgs.msg': SimpleNamespace(NavSatFix=object),
}):
    from devkit_mavlink_bridge import gnss_relay_node


class GnssRelayNodeTest(unittest.TestCase):
    """Verify relay wiring, source transitions and shutdown."""

    def setUp(self):
        """Replace the arrival clock and isolate node parameter overrides."""
        self.clock = self.enterContext(patch.object(gnss_relay_node, 'time'))
        self.enterContext(patch.object(FakeNode, 'overrides', {}))

    def test_relay_prefers_priority_falls_back_and_recovers(self):
        """A cached lower-priority fix takes over only while it is still usable."""
        node = gnss_relay_node.GnssRelayNode()
        (period, tick), = node.timers
        self.assertAlmostEqual(period, 0.2)
        publish = node.publishers['gnss/fix'].publish
        receive = node.subscriptions
        self.clock.monotonic.return_value = 100.0
        tick()
        publish.assert_not_called()

        ekf, gps1, gps2, recovered = (_fix(lat) for lat in (51.1, 51.2, 51.3, 51.4))
        receive['fc/ekf_fix'](ekf)
        self.clock.monotonic.return_value = 101.0
        receive['fc/gps1/fix'](gps1)
        receive['fc/gps2/fix'](gps2)
        self.clock.monotonic.return_value = 102.0
        tick()
        publish.assert_called_once_with(ekf)
        self.assertIs(publish.call_args.args[0], ekf)

        self.clock.monotonic.return_value = 102.25
        tick()
        publish.assert_called_with(gps1)

        receive['fc/gps1/fix'](_fix(51.2, status=-1))
        tick()
        publish.assert_called_with(gps2)

        self.clock.monotonic.return_value = 103.25
        publish.reset_mock()
        tick()
        publish.assert_not_called()

        receive['fc/ekf_fix'](recovered)
        tick()
        publish.assert_called_once_with(recovered)

    def test_relay_honors_output_rate_topic_and_age_overrides(self):
        """Custom parameters change the timer, output and expiry behavior."""
        FakeNode.overrides.update(output_topic='test/fix', publish_rate_hz=4, max_age_s=0.5)
        node = gnss_relay_node.GnssRelayNode()
        (period, tick), = node.timers
        self.assertAlmostEqual(period, 0.25)
        self.assertEqual(set(node.publishers), {'test/fix'})
        publish = node.publishers['test/fix'].publish
        fix = _fix(51.5)
        self.clock.monotonic.return_value = 100.0
        node.subscriptions['fc/gps2/fix'](fix)
        self.clock.monotonic.return_value = 100.5
        tick()
        publish.assert_called_once_with(fix)
        self.clock.monotonic.return_value = 100.75
        tick()
        publish.assert_called_once_with(fix)

    def test_main_cleans_up_after_interruption(self):
        """Always destroy the relay; only shut down a context that is still active."""
        for active in (True, False):
            with self.subTest(active=active):
                rclpy = Mock()
                rclpy.spin.side_effect = KeyboardInterrupt
                rclpy.ok.return_value = active
                node = Mock()
                with (patch.object(gnss_relay_node, 'rclpy', rclpy),
                      patch.object(gnss_relay_node, 'GnssRelayNode', return_value=node)):
                    gnss_relay_node.main()

                rclpy.init.assert_called_once_with()
                rclpy.spin.assert_called_once_with(node)
                node.destroy_node.assert_called_once_with()
                if active:
                    rclpy.shutdown.assert_called_once_with()
                else:
                    rclpy.shutdown.assert_not_called()


def _fix(latitude, *, status=0):
    """Make a fix with an intentionally old header and a known receipt time."""
    return SimpleNamespace(
        latitude=latitude, longitude=-2.4, status=SimpleNamespace(status=status),
        header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=0)),
    )
