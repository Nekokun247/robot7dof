"""ROS/OpenCV-independent tests for v0.4.3 admission, pairing and merging."""
from collections import Counter
import unittest

import numpy as np

from robot7dof_vision.capture_guard import CaptureGuard
from robot7dof_vision.depth_merge import merge_registered_bands
from robot7dof_vision.frame_schedule import FramePairer
from robot7dof_vision.vision_benchmark import Stream


class Clock:
    t = 100.0

    def __call__(self):
        return self.t


class GuardTests(unittest.TestCase):
    def test_live_deadlines(self):
        g = CaptureGuard(.1, .15)
        self.assertTrue(g.accepts(99.92, 100))
        self.assertFalse(g.accepts(99.88, 100))
        self.assertTrue(g.accepts(99.88, 100, output=True))
        self.assertFalse(g.accepts(99.84, 100, output=True))
        self.assertFalse(g.accepts(99.86, 100, output=True, reserve_s=.02))

    def test_invalid_and_offline(self):
        g = CaptureGuard(.1, .15)
        for stamp in (0, None, float("nan"), 101):
            self.assertFalse(g.accepts(stamp, 100))
        self.assertTrue(CaptureGuard().accepts(0, 100))
        for a, b in ((-1, .15), (.2, .1), (float("nan"), .2)):
            with self.assertRaises(ValueError):
                CaptureGuard(a, b)


class FreshPairTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.count = Counter()
        self.p = FramePairer(clock=self.clock, preferred_dt_s=.020,
                             grace_s=.035, count=lambda k: self.count.update([k]))

    def next(self):
        return self.p.next(.12, 0)

    def test_close_earlier_color_no_grace(self):
        self.p.add_color(1.0, "c")
        self.p.add_depth(1.012, "d")
        self.assertEqual(self.next(), ("c", "d"))

    def test_wait_for_better_color(self):
        self.p.add_color(1.0, "c0")
        self.p.add_depth(1.033, "d")
        self.assertIsNone(self.next())
        self.clock.t += .015
        self.p.add_color(1.034, "c1")
        self.assertEqual(self.next(), ("c1", "d"))

    def test_relaxed_match_after_grace(self):
        self.p.add_color(1.0, "c")
        self.p.add_depth(1.05, "d")
        self.assertIsNone(self.next())
        self.clock.t += .036
        self.assertEqual(self.next(), ("c", "d"))
        self.assertEqual(self.count["pair_relaxed_skew"], 1)

    def test_newer_invalid_does_not_destroy_older_match(self):
        self.p.add_color(1.0, "c")
        self.p.add_depth(1.0, "d0")
        self.p.add_depth(1.3, "d1")
        self.clock.t += .04
        self.assertEqual(self.next(), ("c", "d0"))
        self.assertEqual(self.count["pair_no_match"], 1)
        self.assertIsNone(self.next())

    def test_pending_newer_depth_retained(self):
        self.p.add_color(1.0, "c")
        self.p.add_depth(1.0, "d0")
        self.p.add_depth(1.06, "d1")
        self.assertEqual(self.next(), ("c", "d0"))
        self.p.add_color(1.061, "c1")
        self.assertEqual(self.next(), ("c1", "d1"))

    def test_never_reuses_color_or_depth(self):
        for i in range(10):
            self.p.add_color(1+i*.05, f"c{i}")
            self.p.add_depth(1+i*.05, f"d{i}")
        self.assertEqual(self.next(), ("c9", "d9"))
        self.assertIsNone(self.next())
        self.p.add_depth(1.46, "other")
        self.clock.t += .04
        self.assertIsNone(self.next())

    def test_epoch_reset(self):
        self.p.add_color(5, "first")
        self.p.add_depth(5, "first depth")
        self.assertEqual(self.next(), ("first", "first depth"))
        self.p.add_color(2, "next")
        self.p.add_depth(2, "next depth")
        self.assertEqual(self.next(), ("next", "next depth"))
        self.assertEqual(self.count["pair_clock_reset"], 1)

    def test_stale_depth_and_color_fallback(self):
        self.p.add_color(1, "old")
        self.p.add_depth(1, "old depth")
        self.clock.t += .3
        self.assertIsNone(self.next())
        self.clock.t += .5
        self.p.add_color(2, "fresh")
        self.assertEqual(self.next(), ("fresh", None))
        self.assertIsNone(self.next())


class MergeTests(unittest.TestCase):
    def test_exact_legacy_reduction_and_owned_output(self):
        rng = np.random.default_rng(42)
        for bands in (1, 2, 4, 6):
            scratch = np.empty(1024, np.uint16)
            for _ in range(20):
                parts = [rng.integers(0, 65536, size=1025, dtype=np.uint16) for _ in range(bands)]
                for a in parts:
                    a[::3] = 0
                    a[1::7] = 65535
                copies = [a.copy() for a in parts]
                if bands > 1:
                    ref = parts[0][:1024] - np.uint16(1)
                    for part in parts[1:]:
                        ref = np.minimum(ref, part[:1024] - np.uint16(1))
                    ref += np.uint16(1)
                else:
                    ref = parts[0][:1024].copy()
                ref[ref == 65535] = 0
                got = merge_registered_bands(parts, 1024, scratch)
                np.testing.assert_array_equal(got, ref)
                for a, orig in zip(parts, copies):
                    np.testing.assert_array_equal(a, orig)
                scratch.fill(10)
                parts[0].fill(0)
                np.testing.assert_array_equal(got, ref)

    def test_empty_pixels_and_nearest(self):
        a = np.array([0, 300, 0, 65535], np.uint16)
        b = np.array([0, 400, 500, 0], np.uint16)
        np.testing.assert_array_equal(merge_registered_bands([a, b], 4), [0, 300, 500, 0])


class GapTests(unittest.TestCase):
    def test_gap_counts_even_when_returned_frames_fresh(self):
        s = Stream()
        for t in (1, 1.1, 1.4, 2.1, 8.7):
            stamp = round(t*1e9)
            s.frame(t, stamp, stamp + 20_000_000, {})
        counts = s.summary(8)["counts"]
        self.assertEqual(counts["gap_over_250ms"], 3)
        self.assertEqual(counts["gap_over_500ms"], 2)
        self.assertEqual(counts["gap_over_1000ms"], 1)
        self.assertNotIn("age_over_500ms", counts)


if __name__ == "__main__":
    unittest.main()
