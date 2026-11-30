"""Regression cases for telemetry freshness, source selection and clock boundaries."""
import math
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import test_telemetry_services as fixtures


class TestTelemetryBoundaries(unittest.TestCase):
    def setUp(self):
        """Use independent wall and node clocks and the registered sensor callbacks."""
        self.ros = fixtures.FakeRos()
        self.service = fixtures.TelemetryDomainService(
            self.ros, is_sim=True, fake_gps_datum=fixtures.DATUM)
        self.sub = self.ros.subscriptions

    def test_current_fix_expires_after_silence_and_recovers(self):
        """Both real and fallback readings expire even when the simulator clock is paused."""
        app = fixtures.TelemetryApplicationService(self.service)
        vm = fixtures.TelemetryViewModel(app)
        self.ros.node_time = 0.0
        clock = self.enterContext(patch.object(fixtures.telemetry_module, 'monotonic'))
        self.assertIsNone(vm.fresh_gps)

        for topic in ('/gnss/fix_sim_shim', '/gnss/fix'):
            with self.subTest(topic=topic):
                message = fixtures.fix()
                clock.return_value = 100.0
                self.sub[topic](message)
                clock.return_value = 105.0
                self.assertIs(vm.fresh_gps, message)
                clock.return_value = 105.001
                self.assertIsNone(vm.fresh_gps)
                self.assertIs(vm.gps, message)

    def test_suppressed_shim_does_not_renew_expiring_reading(self):
        """An ignored shim message cannot refresh the real fix shown by the UI."""
        clock = self.enterContext(patch.object(fixtures.telemetry_module, 'monotonic'))
        app = fixtures.TelemetryApplicationService(self.service)
        real = fixtures.fix()
        clock.return_value = 100.0
        self.sub['/gnss/fix'](real)

        self.ros.wall = clock.return_value = 104.0
        self.sub['/gnss/fix_sim_shim'](fixtures.fix(lat=49.0))
        self.assertIs(app.fresh_gps, real)

        self.ros.wall = clock.return_value = 105.001
        self.assertIsNone(app.fresh_gps)
        self.assertIs(app.latest_gps, real)

        new_real = fixtures.fix(lat=50.0)
        self.sub['/gnss/fix'](new_real)
        self.ros.wall = clock.return_value = 109.0
        self.assertIs(app.fresh_gps, new_real)

    def test_clearing_the_cache_removes_both_gps_readings(self):
        """Clearing a current reading clears both the cached and fresh views."""
        clock = self.enterContext(patch.object(fixtures.telemetry_module, 'monotonic', return_value=100.0))
        vm = fixtures.TelemetryViewModel(fixtures.TelemetryApplicationService(self.service))
        real = fixtures.fix()
        self.sub['/gnss/fix'](real)
        self.assertIs(vm.fresh_gps, real)

        self.service.latest_gps = None
        clock.return_value = 101.0
        self.assertIsNone(vm.gps)
        self.assertIsNone(vm.fresh_gps)

    def test_shim_resumes_at_twenty_seconds_and_yields_to_a_new_real_fix(self):
        """A paused simulation must not freeze the fallback's yield window."""
        self.ros.node_time = 0.0
        real, shim = fixtures.fix(lat=51.0), fixtures.fix()
        self.sub['/gnss/fix'](real)
        for now, expected in ((119.999, real), (120.0, shim)):
            with self.subTest(now=now):
                self.ros.wall = now
                self.sub['/gnss/fix_sim_shim'](shim)
                self.assertIs(self.service.latest_gps, expected)

        recovered = fixtures.fix(lat=52.0)
        self.sub['/gnss/fix'](recovered)
        self.sub['/gnss/fix_sim_shim'](shim)
        self.assertIs(self.service.latest_gps, recovered)

    def test_invalid_fixes_do_not_extend_the_last_valid_fix_lifetime(self):
        """Invalid readings cannot postpone fallback or authorize fusion after GNSS expires."""
        invalid_fixes = (
            fixtures.fix(status=fixtures.STATUS_NO_FIX), fixtures.fix(lat=0.0, lon=0.0),
            fixtures.fix(lat=math.nan), fixtures.fix(lon=math.nan),
            fixtures.fix(lat=math.inf), fixtures.fix(lon=-math.inf),
        )
        for invalid in invalid_fixes:
            with self.subTest(invalid=invalid):
                ros = fixtures.FakeRos()
                service = fixtures.TelemetryDomainService(
                    ros, is_sim=True, fake_gps_datum=fixtures.DATUM)
                callbacks = ros.subscriptions
                callbacks['/gnss/fix'](fixtures.fix())
                ros.wall = 119.0
                callbacks['/gnss/fix'](invalid)
                callbacks['/fusion/odom'](fixtures.odom())
                self.assertIsNone(service.latest_odom)
                ros.wall = 120.0
                shim = fixtures.fix()
                callbacks['/gnss/fix_sim_shim'](shim)
                self.assertIs(service.latest_gps, shim)

    def test_equator_and_prime_meridian_fixes_can_authorize_fusion(self):
        """A zero coordinate alone is valid; only the pair (0, 0) is rejected."""
        for lat, lon in ((0.0, 3.6), (48.0, 0.0)):
            with self.subTest(lat=lat, lon=lon):
                self.ros.wall += 10.0
                self.sub['/gnss/fix'](fixtures.fix(lat=lat, lon=lon, status=2))
                fused = fixtures.odom()
                self.sub['/fusion/odom'](fused)
                self.assertIs(self.service.latest_odom, fused)

    def test_fusion_accepts_covariance_and_gnss_age_at_their_limits(self):
        """Both inclusive boundaries admit fusion even when simulated time is frozen."""
        self.ros.node_time = 0.0
        self.sub['/gnss/fix'](fixtures.fix())
        self.ros.wall = 105.0
        fused = fixtures.odom(cov_xx=1.0)
        self.sub['/fusion/odom'](fused)
        self.assertIs(self.service.latest_odom, fused)

    def test_shim_never_authorizes_fusion(self):
        """Repeated synthetic fixes leave both fallback odometry sources usable."""
        for now, topic in ((100.0, '/odom'), (130.0, '/odometry/global')):
            with self.subTest(topic=topic):
                self.ros.wall = now
                self.sub['/gnss/fix_sim_shim'](fixtures.fix())
                wheel = fixtures.odom()
                self.sub[topic](wheel)
                self.sub['/fusion/odom'](fixtures.odom())
                self.assertIs(self.service.latest_odom, wheel)

    def test_rejected_fusion_does_not_latch_out_fallback(self):
        """Covariance rejection must leave subsequent wheel messages free to update state."""
        self.sub['/gnss/fix'](fixtures.fix())
        for covariance in (0.0, -0.1, 1.001, math.inf):
            with self.subTest(covariance=covariance):
                self.sub['/fusion/odom'](fixtures.odom(cov_xx=covariance))
                wheel = fixtures.odom()
                self.sub['/odom'](wheel)
                self.assertIs(self.service.latest_odom, wheel)

    def test_trusted_fusion_retains_last_reading_until_gnss_recovers(self):
        """The existing fusion latch survives rejected updates and permits recovery."""
        self.sub['/gnss/fix'](fixtures.fix())
        accepted = fixtures.odom()
        self.sub['/fusion/odom'](accepted)
        self.sub['/fusion/odom'](fixtures.odom(cov_xx=2.0))
        self.assertIs(self.service.latest_odom, accepted)
        self.ros.wall = 105.001
        self.sub['/fusion/odom'](fixtures.odom())
        for topic in ('/odom', '/odometry/global'):
            self.sub[topic](fixtures.odom())
            self.assertIs(self.service.latest_odom, accepted)

        self.sub['/gnss/fix'](fixtures.fix())
        recovered = fixtures.odom(linear=-0.8)
        self.sub['/fusion/odom'](recovered)
        self.assertIs(self.service.latest_odom, recovered)

    def test_sim_timer_uses_custom_datum_altitude_and_a_fresh_stamp_each_tick(self):
        """Publication creates independent messages and uses the live system clock."""
        ros = fixtures.FakeRos()
        ros.node_time = 0.0
        ros.clock.now = Mock()
        ros.clock.now.return_value.to_msg.side_effect = ['first-stamp', 'second-stamp']
        fixtures.TelemetryDomainService(
            ros, is_sim=True, fake_gps_datum=(-12.0, 0.0), fake_gps_alt=0.0)
        _, tick, _ = ros.timers[0]
        tick()
        tick()
        published = ros.publishers['/gnss/fix_sim_shim'].publish.call_args_list
        first, second = (call.args[0] for call in published)
        self.assertIsNot(first, second)
        self.assertEqual(first.header.stamp, 'first-stamp')
        self.assertEqual(second.header.stamp, 'second-stamp')
        self.assertEqual((second.latitude, second.longitude, second.altitude), (-12.0, 0.0, 0.0))

    def test_tf_age_uses_node_clock_and_includes_nanoseconds(self):
        """Freshness includes exactly two seconds and ignores unrelated wall-clock time."""
        self.ros.wall = 10_000.0
        self.ros.node_time = 10.5
        self.ros.transform = fixtures.transform(8.5)
        self.ros.lookup_transform = Mock(return_value=self.ros.transform)
        self.assertEqual(self.service.robot_pose(), (1.0, 2.0, 0.0))
        self.ros.lookup_transform.assert_called_once_with('map', 'base_link')
        self.ros.logger.warn.assert_not_called()
        self.ros.node_time = 10.501
        self.assertIsNone(self.service.robot_pose())

    def test_pose_uses_full_quaternion_and_does_not_require_odometry(self):
        """Roll and pitch terms contribute to yaw even before any odometry arrives."""
        self.ros.transform = fixtures.transform(100.0)
        rotation = self.ros.transform.transform.rotation
        rotation.x, rotation.y, rotation.z, rotation.w = (0.5, 0.5, 0.0, math.sqrt(0.5))
        self.assertIsNone(self.service.latest_odom)
        self.assertAlmostEqual(self.service.robot_pose()[2], math.pi / 4)

    def test_lookup_and_staleness_failures_share_the_warning_throttle(self):
        """Switching failure causes does not flood warnings, including at the one-second edge."""
        self.ros.transform_error = fixtures.TransformUnavailable('disconnected')
        self.assertIsNone(self.service.robot_pose())
        self.ros.transform_error = None
        self.ros.transform = fixtures.transform(90.0)
        self.ros.node_time = 101.0
        self.assertIsNone(self.service.robot_pose())
        self.assertEqual(self.ros.logger.warn.call_count, 1)
        self.ros.node_time = 101.001
        self.assertIsNone(self.service.robot_pose())
        self.assertEqual(self.ros.logger.warn.call_count, 2)

    def test_unexpected_lookup_failure_is_not_hidden(self):
        """Programming errors must propagate instead of appearing as unavailable telemetry."""
        failure = ValueError('invalid transform payload')
        self.ros.transform_error = failure
        with self.assertRaises(ValueError) as raised:
            self.service.robot_pose()
        self.assertIs(raised.exception, failure)
        self.ros.logger.warn.assert_not_called()

    def test_gps_freshness_uses_arrival_time_instead_of_message_stamp(self):
        """Delayed or future sensor stamps do not change the wall-clock trust window."""
        for stamp in (0, 10_000):
            with self.subTest(stamp=stamp):
                ros = fixtures.FakeRos()
                service = fixtures.TelemetryDomainService(
                    ros, is_sim=False, fake_gps_datum=fixtures.DATUM)
                real = fixtures.fix()
                real.header = SimpleNamespace(stamp=SimpleNamespace(sec=stamp, nanosec=0))
                ros.subscriptions['/gnss/fix'](real)
                ros.wall = 105.0
                accepted = fixtures.odom()
                ros.subscriptions['/fusion/odom'](accepted)
                self.assertIs(service.latest_odom, accepted)
                ros.wall = 105.001
                ros.subscriptions['/fusion/odom'](fixtures.odom())
                self.assertIs(service.latest_odom, accepted)

    def test_new_valid_fix_restarts_both_freshness_windows(self):
        """Each valid arrival renews fusion eligibility and delays shim takeover."""
        self.sub['/gnss/fix'](fixtures.fix())
        self.ros.wall = 104.0
        real = fixtures.fix(lat=49.0)
        self.sub['/gnss/fix'](real)
        self.ros.wall = 109.0
        fused = fixtures.odom()
        self.sub['/fusion/odom'](fused)
        self.assertIs(self.service.latest_odom, fused)
        self.ros.wall = 109.001
        self.sub['/fusion/odom'](fixtures.odom())
        self.assertIs(self.service.latest_odom, fused)
        shim = fixtures.fix()
        for now, expected in ((123.999, real), (124.0, shim)):
            with self.subTest(now=now):
                self.ros.wall = now
                self.sub['/gnss/fix_sim_shim'](shim)
                self.assertIs(self.service.latest_gps, expected)

    def test_invalid_fix_preserves_the_remaining_valid_fix_window(self):
        """A no-fix message is displayed without prematurely revoking recent GNSS trust."""
        self.sub['/gnss/fix'](fixtures.fix())
        self.ros.wall = 104.0
        invalid = fixtures.fix(status=fixtures.STATUS_NO_FIX)
        self.sub['/gnss/fix'](invalid)
        self.sub['/gnss/fix_sim_shim'](fixtures.fix())
        self.assertIs(self.service.latest_gps, invalid)
        fused = fixtures.odom()
        self.sub['/fusion/odom'](fused)
        self.assertIs(self.service.latest_odom, fused)
        self.ros.wall = 105.001
        self.sub['/fusion/odom'](fixtures.odom())
        self.assertIs(self.service.latest_odom, fused)

    def test_fresh_odometry_does_not_hide_stale_tf_and_tf_can_recover(self):
        """The map marker follows TF freshness independently of incoming wheel messages."""
        self.ros.transform = fixtures.transform(100.0)
        self.assertEqual(self.service.robot_pose(), (1.0, 2.0, 0.0))
        self.ros.node_time = 103.0
        self.sub['/odom'](fixtures.odom())
        self.assertIsNone(self.service.robot_pose())
        self.ros.transform = fixtures.transform(103.0, x=-4.0, y=0.0)
        self.assertEqual(self.service.robot_pose(), (-4.0, 0.0, 0.0))
        self.assertEqual(self.ros.logger.warn.call_count, 1)

    def test_nan_covariance_still_requires_fresh_gnss_before_latching_fusion(self):
        """Preserve the documented NaN behavior without bypassing the GNSS age gate."""
        wheel = fixtures.odom()
        self.sub['/odom'](wheel)
        self.sub['/fusion/odom'](fixtures.odom(cov_xx=math.nan))
        self.assertIs(self.service.latest_odom, wheel)

        self.sub['/gnss/fix'](fixtures.fix())
        fused = fixtures.odom(cov_xx=math.nan)
        self.sub['/fusion/odom'](fused)
        self.assertIs(self.service.latest_odom, fused)
        self.ros.wall = 106.0
        self.sub['/fusion/odom'](fixtures.odom(cov_xx=math.nan))
        self.assertIs(self.service.latest_odom, fused)
        for topic in ('/odom', '/odometry/global'):
            self.sub[topic](fixtures.odom())
            self.assertIs(self.service.latest_odom, fused)

    def test_invalid_shim_is_cached_after_yield_window_without_authorizing_fusion(self):
        """Shim contents are unvalidated, but never refresh the real-fix timestamp."""
        real = fixtures.fix()
        self.sub['/gnss/fix'](real)
        invalid = fixtures.fix(lat=math.nan, lon=math.inf, status=fixtures.STATUS_NO_FIX)
        self.ros.wall = 119.0
        self.sub['/gnss/fix_sim_shim'](invalid)
        self.assertIs(self.service.latest_gps, real)
        self.ros.wall = 120.0
        self.sub['/gnss/fix_sim_shim'](invalid)
        self.assertIs(self.service.latest_gps, invalid)
        self.sub['/fusion/odom'](fixtures.odom())
        self.assertIsNone(self.service.latest_odom)

    def test_negative_yaw_is_unchanged_by_quaternion_sign(self):
        """Equivalent quaternion signs give the same signed heading in all quadrants."""
        for expected in (-3 * math.pi / 4, -math.pi / 2, 3 * math.pi / 4):
            for sign in (-1, 1):
                with self.subTest(yaw=expected, sign=sign):
                    self.ros.transform = fixtures.transform(
                        100.0, qz=sign * math.sin(expected / 2),
                        qw=sign * math.cos(expected / 2))
                    self.assertAlmostEqual(self.service.robot_pose()[2], expected)


if __name__ == '__main__':
    unittest.main()
