"""Read depth from a 4reel stereo camera over HTTP and project it to robot-frame points."""
import json
import math
import urllib.request

import numpy as np

WIDTH = 160
HEIGHT = 100
_PGM_HEADER = f'P5\n{WIDTH} {HEIGHT}\n65535\n'.encode()
_CONTROL_HEADERS = {'X-4reel-control': '1', 'Content-Type': 'application/x-www-form-urlencoded'}


def parse_depth_pgm(data: bytes) -> np.ndarray:
    """Return depth in metres, shape (HEIGHT, WIDTH), 0 where invalid."""
    if not data.startswith(_PGM_HEADER) or len(data) != len(_PGM_HEADER) + 2 * WIDTH * HEIGHT:
        raise ValueError('not a 160x100 16-bit depth PGM')
    millimetres = np.frombuffer(data, dtype='>u2', offset=len(_PGM_HEADER))
    return millimetres.reshape(HEIGHT, WIDTH).astype(np.float32) / 1000.0


def project(depth: np.ndarray, intrinsics: tuple, mount: tuple) -> np.ndarray:
    """Return an (N, 3) float32 array of valid points in the robot frame (x forward, y left, z up).

    intrinsics is (fx, fy, cx, cy) in pixels of the 160x100 left image.
    mount is (x, y, z, pitch_deg) of the left camera in the robot frame, positive pitch looking down.
    """
    fx, fy, cx, cy = intrinsics
    x, y, z, pitch_deg = mount
    v, u = np.nonzero(depth)
    forward = depth[v, u]
    left = -(u - cx) * forward / fx
    up = -(v - cy) * forward / fy
    pitch = math.radians(pitch_deg)
    points = np.stack((
        forward * math.cos(pitch) + up * math.sin(pitch) + x,
        left + y,
        -forward * math.sin(pitch) + up * math.cos(pitch) + z,
    ), axis=1)
    return points.astype(np.float32)


class FourReelClient:
    """Return each new depth frame once."""

    def __init__(self, url: str, timeout_s: float = 0.3, auto_start: bool = True, opener=urllib.request.urlopen):
        self._url = url.rstrip('/')
        self._timeout_s = timeout_s
        self._auto_start = auto_start
        self._open = opener
        self._frame = None

    def read(self):
        """Return depth in metres for a new frame, or None when there is none."""
        status = json.loads(self._get('/api/status'))
        if not status['capture']:
            if self._auto_start and status['mode'] == 'depth':
                self._request('/api/capture', b'enabled=1&mode=depth', _CONTROL_HEADERS)
            self._frame = None
            return None
        # NOTE: depth.pgm carries no frame number and the camera keeps serving the last image when stalled.
        previous, self._frame = self._frame, status['frame']
        if previous is None or status['frame'] == previous:
            return None
        return parse_depth_pgm(self._get('/api/depth.pgm'))

    def _get(self, path: str) -> bytes:
        return self._request(path, None, {})

    def _request(self, path: str, body, headers: dict) -> bytes:
        request = urllib.request.Request(self._url + path, data=body, headers=headers)
        with self._open(request, timeout=self._timeout_s) as response:
            return response.read()
