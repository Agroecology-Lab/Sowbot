"""Test 4reel depth acquisition and publication without camera or ROS processes."""

import http.client
import io
import json
import struct
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
from support import install_stubs

install_stubs()

from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import PointCloud2  # noqa: E402

from devkit_driver.fourreel_bridge import FourReelBridge  # noqa: E402
from devkit_driver.fourreel_depth import FourReelClient, parse_depth_pgm, project  # noqa: E402


def _pgm(millimetres=1000):
    return b'P5\n160 100\n65535\n' + np.full(16000, millimetres, dtype='>u2').tobytes()


class Camera:
    def __init__(self):
        self.status = {'capture': True, 'mode': 'depth', 'frame': 1}
        self.depth_payload = _pgm()
        self.requests = []

    def open(self, request, timeout):
        path = request.full_url.removeprefix('http://cam')
        self.requests.append((path, request.data, dict(request.header_items())))
        if path == '/api/status':
            return io.BytesIO(json.dumps(self.status).encode())
        return io.BytesIO(self.depth_payload)


class TestParseDepthPgm(unittest.TestCase):
    def test_big_endian_millimetres_become_metres(self):
        depth = parse_depth_pgm(_pgm(1500))
        self.assertEqual(depth.shape, (100, 160))
        self.assertAlmostEqual(float(depth[0, 0]), 1.5)

    def test_truncated_image_is_refused(self):
        with self.assertRaises(ValueError):
            parse_depth_pgm(_pgm()[:-2])

    def test_trailing_data_is_refused(self):
        """Reject a complete image followed by an unexpected extra sample."""
        with self.assertRaises(ValueError):
            parse_depth_pgm(_pgm() + b'\x00\x01')

    def test_rejects_wrong_format_even_at_the_expected_byte_count(self):
        """Distinguish an unsupported header from a corrupt payload length."""
        for header in (b'P2\n160 100\n65535\n', b'P5\n100 160\n65535\n', b'P5\n160 100\n32767\n'):
            with self.subTest(header=header), self.assertRaises(ValueError):
                parse_depth_pgm(header + _pgm().split(b'\n', 3)[-1])

    def test_decodes_depth_at_pixel_locations_across_row_boundary(self):
        """Keep invalid pixels at zero and preserve row order and 16-bit range."""
        samples = bytearray(100 * 160 * 2)
        struct.pack_into('>HH', samples, 159 * 2, 125, 65535)
        depth = parse_depth_pgm(b'P5\n160 100\n65535\n' + samples)

        self.assertEqual(depth.dtype, np.float32)
        self.assertEqual(np.count_nonzero(depth), 2)
        self.assertAlmostEqual(float(depth[0, 159]), 0.125)
        self.assertAlmostEqual(float(depth[1, 0]), 65.535, places=5)


class TestProject(unittest.TestCase):
    def setUp(self):
        self.depth = np.zeros((100, 160), dtype=np.float32)

    def test_axes_and_mount_offset(self):
        self.depth[40, 100] = 2.0
        (point,) = project(self.depth, (100.0, 100.0, 80.0, 50.0), (0.3, 0.1, 0.5, 0.0))
        np.testing.assert_allclose(point, (2.3, -0.3, 0.7), rtol=1e-6)

    def test_positive_pitch_looks_down(self):
        self.depth[50, 80] = 2.0
        (point,) = project(self.depth, (100.0, 100.0, 80.0, 50.0), (0.0, 0.0, 1.0, 30.0))
        np.testing.assert_allclose(point, (1.7320508, 0.0, 0.0), rtol=1e-6, atol=1e-6)

    def test_invalid_pixels_are_dropped(self):
        self.assertEqual(project(self.depth, (1.0, 1.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0)).shape, (0, 3))

    def test_pitch_rotates_off_axis_point_before_mount_translation(self):
        """At 90 degrees down, camera up becomes robot forward."""
        self.depth[49, 82] = 4.0
        points = project(self.depth, (8.0, 4.0, 80.0, 50.0), (0.25, -0.5, 5.0, 90.0))

        np.testing.assert_allclose(points, [[1.25, -1.5, 1.0]], rtol=1e-6)


class TestFourReelClient(unittest.TestCase):
    def setUp(self):
        self.camera = Camera()
        self.client = FourReelClient('http://cam/', opener=self.camera.open)

    def test_only_an_advancing_frame_is_returned(self):
        self.assertIsNone(self.client.read())
        self.assertIsNone(self.client.read())
        self.camera.status['frame'] = 2
        self.assertIsNotNone(self.client.read())
        self.assertIsNone(self.client.read())

    def test_stopped_capture_is_started(self):
        self.camera.status['capture'] = False
        self.assertIsNone(self.client.read())
        path, body, headers = self.camera.requests[-1]
        self.assertEqual((path, body), ('/api/capture', b'enabled=1&mode=depth'))
        self.assertEqual(headers['X-4reel-control'], '1')

    def test_focus_mode_is_left_alone(self):
        self.camera.status.update(capture=False, mode='focus')
        self.client.read()
        self.assertEqual([request[0] for request in self.camera.requests], ['/api/status'])

    def test_capture_stays_disabled_when_auto_start_is_off(self):
        """A read must not issue camera commands when capture is opted out."""
        self.camera.status['capture'] = False
        client = FourReelClient('http://cam', auto_start=False, opener=self.camera.open)

        self.assertIsNone(client.read())
        self.assertEqual([request[0] for request in self.camera.requests], ['/api/status'])

    def test_restart_waits_for_a_new_frame_before_requesting_depth(self):
        """A reset frame counter after capture stops must prime a fresh baseline."""
        self.camera.status['frame'] = 9
        self.assertIsNone(self.client.read())
        self.camera.status.update(capture=False, frame=0)
        self.assertIsNone(self.client.read())
        self.camera.status['capture'] = True
        self.assertIsNone(self.client.read())
        self.assertIsNone(self.client.read())
        self.assertNotIn('/api/depth.pgm', [path for path, _, _ in self.camera.requests])

        self.camera.status['frame'] = 1
        np.testing.assert_array_equal(self.client.read(), np.ones((100, 160), dtype=np.float32))
        self.assertIsNone(self.client.read())
        self.assertEqual([path for path, _, _ in self.camera.requests].count('/api/depth.pgm'), 1)

    def test_applies_configured_timeout_to_status_capture_and_depth(self):
        """Every camera endpoint must use the caller's timeout."""
        opener = Mock(wraps=self.camera.open)
        client = FourReelClient('http://cam/', timeout_s=0.125, opener=opener)
        self.camera.status['capture'] = False
        client.read()
        self.camera.status['capture'] = True
        client.read()
        self.camera.status['frame'] = 2
        client.read()

        self.assertEqual(
            [(call.args[0].get_method(), call.args[0].full_url, call.kwargs['timeout'])
             for call in opener.call_args_list],
            [('GET', 'http://cam/api/status', 0.125), ('POST', 'http://cam/api/capture', 0.125),
             ('GET', 'http://cam/api/status', 0.125), ('GET', 'http://cam/api/status', 0.125),
             ('GET', 'http://cam/api/depth.pgm', 0.125)],
        )


class FakeTime:
    def __init__(self, nanoseconds):
        self.nanoseconds = nanoseconds

    def __sub__(self, other):
        return SimpleNamespace(nanoseconds=self.nanoseconds - other.nanoseconds)

    def to_msg(self):
        sec, nanosec = divmod(self.nanoseconds, 1_000_000_000)
        return SimpleNamespace(sec=sec, nanosec=nanosec)


class TestFourReelBridgeConfiguration(unittest.TestCase):
    def test_calibrated_bridge_registers_camera_poll_and_cloud_publisher(self):
        """Honor the configured camera and poll rate when wiring ROS interfaces."""
        parameters = {
            'url': 'http://cam',
            'auto_start': False,
            'poll_rate_hz': 4.0,
            'fx': 100.0,
            'fy': 100.0,
            'cx': 80.0,
            'cy': 50.0,
        }

        def declare(name, default):
            return SimpleNamespace(value=parameters.get(name, default))

        with (
            patch.object(FourReelBridge, 'declare_parameter', side_effect=declare, create=True),
            patch.object(FourReelBridge, 'create_publisher', create=True) as publisher,
            patch.object(FourReelBridge, 'create_timer', create=True) as timer,
            patch('devkit_driver.fourreel_bridge.Node.__init__', return_value=None),
            patch('devkit_driver.fourreel_bridge.FourReelClient') as client,
        ):
            bridge = FourReelBridge()

        client.assert_called_once_with('http://cam', auto_start=False)
        publisher.assert_called_once_with(PointCloud2, 'obstacle_points', qos_profile_sensor_data)
        timer.assert_called_once_with(0.25, bridge._poll)

    def test_uncalibrated_camera_is_refused_before_opening_client(self):
        """Any unset calibration value prevents startup."""
        calibration = {'fx': 100.0, 'fy': 100.0, 'cx': 80.0, 'cy': 50.0}
        for missing in calibration:
            with self.subTest(missing=missing):
                def declare(name, default, unset=missing):
                    return SimpleNamespace(value=default if name == unset else calibration.get(name, default))

                with (patch('devkit_driver.fourreel_bridge.Node.__init__', return_value=None),
                      patch.object(FourReelBridge, 'declare_parameter', side_effect=declare, create=True),
                      patch('devkit_driver.fourreel_bridge.FourReelClient') as client):
                    with self.assertRaisesRegex(ValueError, 'set fx, fy, cx, cy'):
                        FourReelBridge()
                client.assert_not_called()


class TestFourReelBridge(unittest.TestCase):
    def setUp(self):
        self.bridge = FourReelBridge.__new__(FourReelBridge)
        self.bridge._client = Mock(spec=FourReelClient)
        self.bridge._publisher = Mock()
        self.bridge._source_timeout_ns = 250_000_000
        self.bridge._frame_id = 'camera_mount'
        self.bridge._intrinsics = (2.0, 2.0, 1.0, 1.0)
        self.bridge._mount = (0.0, 0.0, 0.0, 0.0)
        self.bridge._min_valid_fraction = 0.5
        self.bridge.get_logger = Mock()
        self.started_ns = 42_125_000_000
        self.now_ns = self.started_ns
        self.bridge.get_clock = lambda: SimpleNamespace(now=lambda: FakeTime(self.now_ns))
        self.depth = np.array([[0.0, 2.0], [4.0, 0.0]], dtype=np.float32)

    def test_read_failure_does_not_publish(self):
        self.bridge._client.read.side_effect = OSError('camera unavailable')
        self.bridge._poll()
        self.bridge._publisher.publish.assert_not_called()

    def test_unchanged_frames_do_not_publish(self):
        camera = Camera()
        self.bridge._client = FourReelClient('http://cam', opener=camera.open)
        self.bridge._poll()
        self.bridge._poll()
        self.bridge._publisher.publish.assert_not_called()

    def test_insufficient_depth_does_not_publish(self):
        self.bridge._client.read.return_value = np.array([[0.0, 2.0], [0.0, 0.0]])
        self.bridge._poll()
        self.bridge._publisher.publish.assert_not_called()

    def test_expired_depth_does_not_publish(self):
        self._read_after(250_000_001)
        self.bridge._poll()
        self.bridge._publisher.publish.assert_not_called()

    def test_publishes_at_exact_timeout_and_valid_depth_thresholds(self):
        """Both cutoffs accept equality: exactly 250 ms and half the pixels valid."""
        self._read_after(250_000_000)
        self.bridge._poll()
        self.bridge._publisher.publish.assert_called_once()

    def test_zero_timeout_allows_a_slow_frame(self):
        """Zero disables expiry rather than making every acquisition expire."""
        self.bridge._source_timeout_ns = 0
        self._read_after(2_000_000_000)
        self.bridge._poll()
        self.bridge._publisher.publish.assert_called_once()

    def test_backwards_clock_drops_frame_even_when_expiry_is_disabled(self):
        """Avoid publishing a cloud stamped in the future after a clock jump."""
        self.bridge._source_timeout_ns = 0
        self._read_after(-1)
        self.bridge._poll()
        self.bridge._publisher.publish.assert_not_called()

    def test_expiry_includes_projection_and_serialization_time(self):
        """A read within budget can expire while the cloud is being prepared."""
        self._read_after(240_000_000)
        make_cloud = self.bridge._cloud

        def slow_cloud(points, stamp):
            self.now_ns += 20_000_000
            return make_cloud(points, stamp)

        with patch.object(self.bridge, '_cloud', side_effect=slow_cloud):
            self.bridge._poll()
        self.bridge._publisher.publish.assert_not_called()

    def test_bad_camera_responses_do_not_publish_and_valid_depth_recovers(self):
        """Malformed depth, incomplete status and broken HTTP leave polling usable."""
        self.bridge._client.read.side_effect = [
            ValueError('bad depth'), KeyError('frame'), http.client.IncompleteRead(b''), self.depth,
        ]
        for _ in range(3):
            self.bridge._poll()
            self.bridge._publisher.publish.assert_not_called()

        self.bridge._poll()
        self.bridge._publisher.publish.assert_called_once()

    def test_corrupt_depth_is_dropped_until_a_new_frame_arrives(self):
        """A failed decode must not make a stalled camera appear fresh."""
        camera = Camera()
        self.bridge._client = FourReelClient('http://cam', opener=camera.open)
        self.bridge._poll()

        camera.status['frame'] = 2
        camera.depth_payload = _pgm()[:-2]
        self.bridge._poll()
        self.bridge._publisher.publish.assert_not_called()

        camera.depth_payload = _pgm(1500)
        self.bridge._poll()
        self.bridge._publisher.publish.assert_not_called()
        camera.status['frame'] = 3
        self.bridge._poll()

        self.bridge._publisher.publish.assert_called_once()
        (cloud,) = self.bridge._publisher.publish.call_args.args
        self.assertEqual(cloud.width, 160 * 100)
        self.assertEqual(struct.unpack_from('<f', bytes(cloud.data)), (1.5,))

    def test_fast_depth_publishes_cloud_with_acquisition_start_stamp(self):
        self._read_after(100_000_000)
        self.bridge._poll()

        self.bridge._publisher.publish.assert_called_once()
        (cloud,) = self.bridge._publisher.publish.call_args.args
        self.assertEqual(cloud.header.frame_id, 'camera_mount')
        self.assertEqual((cloud.header.stamp.sec, cloud.header.stamp.nanosec), (42, 125_000_000))
        self.assertEqual((cloud.height, cloud.width), (1, 2))
        self.assertEqual(
            [(f.name, f.offset, f.datatype, f.count) for f in cloud.fields],
            [('x', 0, 7, 1), ('y', 4, 7, 1), ('z', 8, 7, 1)],
        )
        self.assertEqual((cloud.point_step, cloud.row_step), (12, 24))
        self.assertFalse(cloud.is_bigendian)
        self.assertTrue(cloud.is_dense)
        self.assertEqual(bytes(cloud.data), struct.pack('<6f', 2.0, 0.0, 1.0, 4.0, 2.0, 0.0))

    def _read_after(self, elapsed_ns):
        def read():
            self.now_ns += elapsed_ns
            return self.depth

        self.bridge._client.read.side_effect = read


if __name__ == '__main__':
    unittest.main()
