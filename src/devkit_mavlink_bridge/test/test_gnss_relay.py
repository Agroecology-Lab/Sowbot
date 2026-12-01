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

    def test_one_zero_coordinate_does_not_disqualify_a_fix(self):
        for lat, lon in ((0.0, -2.4), (51.5, 0.0)):
            with self.subTest(lat=lat, lon=lon):
                self.assertTrue(usable(_fix(status=2, lat=lat, lon=lon)))

    def test_rejects_either_nonfinite_coordinate(self):
        for value in (NAN, float('inf'), float('-inf')):
            with self.subTest(value=value):
                self.assertFalse(usable(_fix(lat=value)))
                self.assertFalse(usable(_fix(lon=value)))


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

    def test_accepts_the_age_limit_but_never_returns_a_stale_fix(self):
        fix = _fix()
        self.assertIs(select_fix([(fix, 10.0)], 12.0, 2.0), fix)
        self.assertIsNone(select_fix([(fix, 10.0)], 12.001, 2.0))


if __name__ == '__main__':
    unittest.main()
