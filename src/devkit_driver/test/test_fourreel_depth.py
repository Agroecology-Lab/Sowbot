import io
import json
import struct
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
from support import install_stubs

install_stubs()

from devkit_driver.fourreel_bridge import FourReelBridge  # noqa: E402
from devkit_driver.fourreel_depth import FourReelClient, parse_depth_pgm, project  # noqa: E402


def _pgm(millimetres=1000):
    return b'P5\n160 100\n65535\n' + np.full(16000, millimetres, dtype='>u2').tobytes()


class Camera:
    def __init__(self):
        self.status = {'capture': True, 'mode': 'depth', 'frame': 1}
        self.requests = []

    def open(self, request, timeout):
        path = request.full_url.removeprefix('http://cam')
        self.requests.append((path, request.data, dict(request.header_items())))
        if path == '/api/status':
            return io.BytesIO(json.dumps(self.status).encode())
        return io.BytesIO(_pgm())


class TestParseDepthPgm(unittest.TestCase):
    def test_big_endian_millimetres_become_metres(self):
        depth = parse_depth_pgm(_pgm(1500))
        self.assertEqual(depth.shape, (100, 160))
        self.assertAlmostEqual(float(depth[0, 0]), 1.5)

    def test_truncated_image_is_refused(self):
        with self.assertRaises(ValueError):
            parse_depth_pgm(_pgm()[:-2])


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


class FakeTime:
    def __init__(self, nanoseconds):
        self.nanoseconds = nanoseconds

    def __sub__(self, other):
        return SimpleNamespace(nanoseconds=self.nanoseconds - other.nanoseconds)

    def to_msg(self):
        sec, nanosec = divmod(self.nanoseconds, 1_000_000_000)
        return SimpleNamespace(sec=sec, nanosec=nanosec)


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
