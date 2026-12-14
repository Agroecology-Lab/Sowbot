import io
import json
import unittest

import numpy as np
from support import install_stubs

install_stubs()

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


if __name__ == '__main__':
    unittest.main()
