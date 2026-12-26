"""Offline timing regressions. No ROS daemon or robot required."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "host"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from map_tf import OdomStream
from check_mapping_link import Stats


ZERO = (0., 0., 0.)


class OdomStreamTests(unittest.TestCase):
    def setUp(self):
        self.s = OdomStream((1., 1., 1.))
        self.assertEqual(self.feed(0), ZERO)

    def feed(self, t, raw=ZERO, age=0., arrival=None):
        return self.s.push(raw, 100+t, 100+t+age, t if arrival is None else arrival)

    def test_late_burst_and_bad_clock_leave_origin_alone(self):
        for age in (.546, .694, 1.418, -.101, math.nan):
            self.assertIsNone(self.feed(.05, (5., 0., 0.), age))
        self.assertEqual(self.s.dropped, 5)
        self.assertEqual(self.s.ts, 100)
        self.assertEqual(self.feed(.1, (.02, 0., 0.)), (.02, 0., 0.))
        self.assertIsNone(self.feed(.1))
        self.assertIsNone(self.feed(.09))
        self.assertEqual(self.feed(.2, (.04, 0., 0.)), (.04, 0., 0.))

    def test_silence_holds_scan_and_pose(self):
        self.assertTrue(self.s.ready(100.05, .05))
        self.assertFalse(self.s.ready(100.55, .55))
        self.assertFalse(self.s.ready(100.05, .55))
        self.assertFalse(self.s.scan_ok(100.51, 100.55, .55))
        self.assertFalse(self.s.scan_ok(100.25, 100.1, .1))

    def test_stationary_short_break_preserves_integrated_pose(self):
        p = (.02, 0., 0.)
        self.assertEqual(self.feed(.1, p), p)
        self.assertIsNone(self.feed(.8, p))
        self.assertIsNone(self.feed(.85, p))
        self.assertEqual(self.feed(.9, p), p)
        self.assertFalse(self.s.scan_ok(100.8, 101., 1.))
        self.assertTrue(self.s.scan_ok(100.95, 101., 1.))
        self.assertEqual(self.feed(1., (.04, 0., 0.)), (.04, 0., 0.))

    def test_long_silence_requires_confirmation_then_another_frame(self):
        for t in (8.954, 9., 9.05, 9.1):
            self.assertIsNone(self.feed(t))
        self.assertFalse(self.s.ready(109.1, 9.1))
        self.assertFalse(self.s.resume(109.4, 9.4)[0])
        self.assertIsNone(self.feed(9.15))
        self.assertTrue(self.s.resume(109.16, 9.16)[0])
        self.assertFalse(self.s.ready(109.16, 9.16))
        self.assertEqual(self.feed(9.2), ZERO)
        self.assertFalse(self.s.resume(109.2, 9.2)[0])

    def test_receipt_gap_independent_of_source_clock(self):
        self.assertIsNone(self.feed(.05, arrival=8.954))
        self.assertTrue(self.s.manual)
        self.assertFalse(self.s.resume(100.05, 8.954)[0])

    def test_displacement_during_outage_never_reanchors(self):
        for raw in ((.03, 0., 0.), (0., 0., .02)):
            s = OdomStream((1., 1., 1.))
            s.push(ZERO, 100., 100., 0.)
            self.assertIsNone(s.push(raw, 101., 101., 1.))
            self.assertTrue(s.fault)
            self.assertIsNone(s.push(ZERO, 101.1, 101.1, 1.1))
            self.assertFalse(s.resume(101.1, 1.1)[0])

    def test_jump_after_valid_frame_is_latched(self):
        self.assertIsNone(self.feed(.05, (.25, 0., 0.)))
        self.assertTrue(self.s.fault)
        self.assertFalse(self.s.ready(100.05, .05))
        self.assertIsNone(self.feed(.1))

    def test_bad_sample_breaks_recovery_streak(self):
        self.assertIsNone(self.feed(.7))
        self.assertIsNone(self.feed(.8))
        self.assertIsNone(self.feed(.8))
        self.assertIsNone(self.feed(.85))
        self.assertIsNone(self.feed(.9))
        self.assertEqual(self.feed(.95), ZERO)

    def test_stream_statistics(self):
        s = Stats(1., .5)
        s.record(1.1, 10., 10.01)
        s.record(2.1, 10.1, 10.8)
        s.record(2.2, 10.1, 9.9)
        self.assertEqual((s.count, s.late, s.early, s.backwards), (3, 1, 1, 1))
        self.assertAlmostEqual(s.max_gap, 1.)
        self.assertAlmostEqual(s.max_step, .1)
        self.assertIn("2.000s", s.summary(4.2, 3.2))

    def test_stale_scan_with_fresh_odom(self):
        self.assertIsNone(self.feed(4.))
        self.assertIsNone(self.feed(4.05))
        self.assertIsNone(self.feed(4.1))
        self.assertTrue(self.s.resume(104.1, 4.1)[0])
        for i in range(1, 81):
            self.feed(4.1+i*.05)
        self.assertTrue(self.s.ready(108.1, 8.1))
        self.assertFalse(self.s.scan_ok(108.1-3.382, 108.1, 8.1))


if __name__ == "__main__":
    unittest.main()
