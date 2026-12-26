"""Offline timing regressions. No ROS daemon or robot required."""
import math
import struct
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "host"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from map_tf import CheckedScan, OdomStream
from check_mapping_link import Detail, Stats, mapping_status, scan_layout
from survey import SurveyBus
from control import RosBus
from unittest.mock import Mock, patch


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


class MappingPoseTests(unittest.TestCase):
    def test_web_rejects_absent_duplicate_silent_and_stale_sources(self):
        bus = object.__new__(SurveyBus)
        bus.node = Mock()
        bus.state = lambda: {"four": True}
        bus.node.get_clock.return_value.now.return_value.nanoseconds = 10**10
        bus.sources = [("/mapping_pose", None, .35)]
        bus.latest = {}
        msg = Mock()
        msg.header.stamp.sec, msg.header.stamp.nanosec = 10, 0
        with patch.object(RosBus, "send") as send, patch("survey.time.monotonic", return_value=5.):
            for count, sample, why in ((0, True, "无发布者"), (2, True, "2 个发布者"),
                                       (1, False, "首帧"), (1, True, "距接收 0.400s")):
                bus.node.count_publishers.return_value = count
                bus.latest = {"/mapping_pose": (4.6, msg)} if sample else {}
                with self.assertRaisesRegex(ValueError, why):
                    bus.send((.05, 0., 0.))
            send.assert_not_called()
            bus.send(ZERO)
            send.assert_called_once_with(ZERO)

    def test_diagnostic_end_state_checks_both_clocks(self):
        s = Stats(0., .35)
        self.assertIn("无发布者", mapping_status(s, 0, 1., 10.))
        self.assertIn("多源", mapping_status(s, 2, 1., 10.))
        self.assertIn("未收到", mapping_status(s, 1, 1., 10.))
        s.record(.9, 9.9, 9.95)
        self.assertIn("新鲜", mapping_status(s, 1, 1., 10.))
        for end, now in ((1.4, 10.), (1., 10.4), (1., 9.7)):
            self.assertIn("过期", mapping_status(s, 1, end, now))


class LinkDetailTests(unittest.TestCase):
    @staticmethod
    def packet(order="<", frame=b"laser_frame\0"):
        prefix = b"\0\1\0\0" if order == "<" else bytes(4)
        header = struct.pack(order+"iII", 5, 7, len(frame)) + frame
        return (prefix + header + bytes(-len(frame) % 4) + bytes(28)
                + struct.pack(order+"I", 361) + bytes(361*4) + bytes(4))

    def test_wire_format(self):
        for order in "<>":
            packet = self.packet(order)
            self.assertEqual(len(packet), 1508)
            self.assertEqual(scan_layout(packet), ("expected", 5000000007))
            self.assertEqual(scan_layout(packet[:1400])[0], "short_ranges")
            self.assertEqual(scan_layout(packet[:-4])[0], "missing_intensities_length")
            self.assertEqual(scan_layout(packet[:-4]+b"\xff"*4)[0], "short_intensities")
        self.assertEqual(scan_layout(self.packet(frame=b"other\0"))[0], "other_layout")

    def test_reported_distance_like_tail_stays_rejected(self):
        for order in "<>":
            detail = Detail()
            decode, forward = Mock(), Mock()
            checked = CheckedScan(decode, object, forward, Mock())
            good = self.packet(order)
            for word in (1068977095, 1068968707, 1068918375, 1068968707, 1068951929):
                bad = good[:-4] + struct.pack(order+"I", word)
                detail.raw(bad, .3)
                checked(bad)
            self.assertEqual(checked.dropped, 5)
            self.assertIn("float32 解读=1.432", detail.examples[0])
            decode.assert_not_called()
            forward.assert_not_called()
            checked(good)
            forward.assert_called_once_with(decode.return_value)

    def test_bad_intensity_length_does_not_reach_decoder(self):
        decode, forward, warn = Mock(), Mock(), Mock()
        checked = CheckedScan(decode, object, forward, warn)
        good = self.packet()
        bad = good[:-4] + struct.pack("<I", 361)
        self.assertEqual(len(bad), 1508)
        checked(bad)
        decode.assert_not_called()
        forward.assert_not_called()
        self.assertEqual(checked.dropped, 1)
        self.assertIn("intensities", warn.call_args.args[1])
        checked(good)
        decode.assert_called_once_with(good, object)
        forward.assert_called_once_with(decode.return_value)

    def test_bad_ranges_and_decoder_failure_leave_next_scan_usable(self):
        decode = Mock(side_effect=[RuntimeError("CDR"), "good"])
        forward = Mock()
        checked = CheckedScan(decode, object, forward, Mock())
        good = self.packet(">")
        checked(good[:1400])
        checked(good)
        checked(good)
        self.assertEqual(checked.dropped, 2)
        forward.assert_called_once_with("good")

    def test_malformed_stamp_correlated_with_typed_subscription(self):
        for order in "<>":
            d = Detail()
            bad = self.packet(order)[:-4] + struct.pack(order+"I", 123)
            d.raw(bad, .3)
            self.assertIn("ranges=361 @byte56", d.examples[0])
            self.assertIn("intensities=123 @byte1504 remaining=0B", d.examples[0])
            self.assertEqual(d.bad_stamps - d.stamps["/scan"], {5000000007})
            d.stamps["/scan"].add(5000000007)
            self.assertFalse(d.bad_stamps - d.stamps["/scan"])

    def test_unknown_or_incomplete(self):
        packet = self.packet()
        for n in range(len(packet)):
            self.assertNotEqual(scan_layout(packet[:n])[0], "expected")
        self.assertEqual(scan_layout(b"\x00\x07\x00\x00")[0], "unsupported_cdr")
        self.assertEqual(scan_layout(packet[:12]+b"\xff"*4)[0], "invalid_header")

    def test_distinct_timestamp_counts(self):
        d = Detail()
        d.stamps["/odom"].update([1, 2, 2, 3])
        d.stamps["/imu"].update([1, 3, 4, 5])
        self.assertEqual(d.pairs("/odom", "/imu"), (2, 1, 2))
        d.raw(self.packet(), .1)
        d.raw(self.packet(), .2)
        self.assertEqual(d.pairs("raw_scan", "/scan"), (0, 1, 0))
        self.assertEqual(d.layouts["expected"], 2)
        self.assertEqual(d.sizes[1508], 2)


if __name__ == "__main__":
    unittest.main()
