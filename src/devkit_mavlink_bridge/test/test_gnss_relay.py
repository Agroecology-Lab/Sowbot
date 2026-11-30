"""Source selection for the /gnss/fix relay."""

import unittest
from types import SimpleNamespace

from devkit_mavlink_bridge.modules.gnss_relay import select_fix, usable


def _fix(status=0, lat=51.5, lon=-2.4):
    """Build a NavSatFix double."""
    return SimpleNamespace(status=SimpleNamespace(status=status), latitude=lat, longitude=lon)


NAN = float('nan')


class UsableTest(unittest.TestCase):
    def test_accepts_a_fix(self):
        self.assertTrue(usable(_fix()))

    def test_rejects_none(self):
        self.assertFalse(usable(None))

    def test_rejects_no_fix_status(self):
        self.assertFalse(usable(_fix(status=-1)))

    def test_rejects_nan_position(self):
        self.assertFalse(usable(_fix(lat=NAN, lon=NAN)))

    def test_rejects_null_island(self):
        self.assertFalse(usable(_fix(lat=0.0, lon=0.0)))


class SelectFixTest(unittest.TestCase):
    def test_prefers_first_usable_source(self):
        ekf, gps1 = _fix(lat=1.0), _fix(lat=2.0)
        self.assertIs(select_fix([(ekf, 10.0), (gps1, 10.0)], 10.5, 2.0), ekf)

    def test_falls_through_an_unusable_ekf(self):
        ekf, gps1 = _fix(status=-1, lat=NAN, lon=NAN), _fix(lat=2.0)
        self.assertIs(select_fix([(ekf, 10.0), (gps1, 10.0)], 10.5, 2.0), gps1)

    def test_falls_through_a_stale_source(self):
        ekf, gps1 = _fix(lat=1.0), _fix(lat=2.0)
        self.assertIs(select_fix([(ekf, 5.0), (gps1, 10.0)], 10.5, 2.0), gps1)

    def test_skips_sources_that_never_published(self):
        gps2 = _fix(lat=3.0)
        self.assertIs(select_fix([(None, 0.0), (None, 0.0), (gps2, 10.0)], 10.5, 2.0), gps2)

    def test_returns_none_when_nothing_qualifies(self):
        self.assertIsNone(select_fix([(None, 0.0), (_fix(status=-1, lat=NAN), 10.0)], 10.5, 2.0))


if __name__ == '__main__':
    unittest.main()
