"""P0 regression tests: scheduling, freshness, batch search equivalence (no ROS)."""
import math
import random
import unittest
from collections import Counter

import numpy as np

from robot7dof_vision.frame_schedule import CaptureRateGate, FramePairer
from robot7dof_vision.fit_search import polish_peaks


class Clock:
    t = 100.0

    def __call__(self):
        return self.t


class ScheduleTests(unittest.TestCase):
    def test_30_hz_with_callback_jitter(self):
        rng = random.Random(42)
        gate = CaptureRateGate()
        last = -1.0
        old, new = 0, 0
        for i in range(1800):
            stamp = 10.0 + i / 30 + rng.uniform(-0.001, 0.001)
            arrival = i / 30 + rng.uniform(-0.011, 0.011)
            if arrival - last >= 0.85 / 30:
                old += 1
                last = arrival
            new += gate.check(stamp, arrival, 30.0) is None
        self.assertEqual(new, 1800)
        self.assertLess(old, 1600)

    def test_lower_rate_and_new_phase(self):
        gate = CaptureRateGate()
        accepted = [i for i in range(900) if gate.check(1+i/30, i/30, 15.0) is None]
        self.assertEqual(accepted, list(range(0, 900, 2)))
        self.assertIsNone(gate.check(100., 100., 15.0))
        self.assertEqual(gate.check(100., 100.1, 0), "duplicate_skip")
        self.assertEqual(gate.check(99.9, 100.2, 0), "backward_skip")
        self.assertIsNone(gate.check(90., 101., 15.0))  # epoch reset
        self.assertIsNone(gate.check(90.01, 101.01, 0.0))  # rate parameter changed

    def test_unstamped_uses_monotonic(self):
        gate = CaptureRateGate()
        self.assertIsNone(gate.check(0, 10, 20))
        self.assertEqual(gate.check(0, 10.01, 20), "rate_skip")
        self.assertIsNone(gate.check(0, 10.05, 20))
        self.assertIsNone(gate.check(5, 10.06, 20))


class PairTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.count = Counter()
        self.p = FramePairer(clock=self.clock, count=lambda key: self.count.update([key]))

    def next(self):
        return self.p.next(0.12, 0.0)

    def test_delayed_color_or_depth(self):
        for fps, cd, dd in [(8., 0., .55), (30., 0., .30), (30., .09, 0.), (9.4, .03, 0.)]:
            clock = Clock()
            p = FramePairer(clock=clock)
            events = sorted([(i/fps+cd, "c", i) for i in range(40)] +
                            [(i/fps+dd, "d", i) for i in range(40)])
            output = []
            for at, kind, i in events:
                clock.t = 100 + at
                (p.add_color if kind == "c" else p.add_depth)(i/fps, f"{kind}{i}")
                # No fallback before first depth if testing delayed depth.
                if dd and kind == "c":
                    continue
                pair = p.next(.12, 0)
                if pair is not None:
                    output.append(pair)
            self.assertEqual(output, [(f"c{i}", f"d{i}") for i in range(40)])

    def test_latest_pair_discards_old_backlog(self):
        for i in range(5):
            self.clock.t += .025
            self.p.add_color(1+i*.025, f"c{i}")
            self.p.add_depth(1+i*.025, f"d{i}")
        self.assertEqual(self.next(), ("c4", "d4"))
        self.assertEqual(self.count["pair_superseded_depth"], 4)
        self.assertIsNone(self.next())

    def test_duplicate_and_reused_color(self):
        self.p.add_color(1., "a")
        self.p.add_color(1., "duplicate")
        self.p.add_depth(1., "b")
        self.p.add_depth(1., "duplicate")
        self.assertEqual(self.next(), ("a", "b"))
        self.p.add_depth(1.05, "different depth")
        self.clock.t += .11
        self.assertIsNone(self.next())
        self.assertEqual(self.count["pair_reused_color_skip"], 1)
        self.assertEqual(self.count["pair_duplicate_color"], 1)
        self.assertEqual(self.count["pair_duplicate_depth"], 1)

    def test_stale_and_fallback_no_duplicate(self):
        self.p.add_color(1., "c1")
        self.p.add_depth(1., "d1")
        self.clock.t += .3
        self.assertIsNone(self.next())
        self.assertEqual(self.count["pair_stale_depth"], 1)
        self.clock.t += .5
        self.assertIsNone(self.next())  # stale color must not be published
        self.p.add_color(2., "c2")
        self.assertEqual(self.next(), ("c2", None))
        self.p.add_depth(2., "d2")
        self.assertIsNone(self.next())
        self.p.add_color(2.1, "c3")
        self.p.add_depth(2.1, "d3")
        self.assertEqual(self.next(), ("c3", "d3"))

    def test_clock_reset_and_out_of_order(self):
        self.p.add_color(5., "c")
        self.p.add_depth(5., "d")
        self.assertEqual(self.next(), ("c", "d"))
        self.p.add_color(4.99, "old")
        self.p.add_depth(4.99, "old")
        self.assertIsNone(self.next())
        self.p.add_color(3., "new epoch")
        self.p.add_depth(3., "new epoch depth")
        self.assertEqual(self.next(), ("new epoch", "new epoch depth"))
        self.assertEqual(self.count["pair_clock_reset"], 1)


def scalar_polish(q, score):
    """Original scalar code, independent of the new batch implementation."""
    q = q.copy()
    st = np.array([.7, .7, math.radians(1.5), .7])
    off = np.vstack([np.zeros(4), np.eye(4), -np.eye(4),
                     [[a,b,c,0] for a in (-1,1) for b in (-1,1) for c in (-1,1)]])
    for _ in range(30):
        cand = q + off * st
        cand[:,3] = np.clip(cand[:,3], -1.5, 1.5)
        s,e,m = score(cand)
        i = int(np.argmax(s))
        val,q,edge,mask = float(s[i]), cand[i], e[i], float(m[i])
        if i == 0:
            st = st / 2
            if st[0] < .08:
                break
    return val,q,edge,mask


class FitTests(unittest.TestCase):
    def test_batch_same_search_and_fewer_score_calls(self):
        rng = np.random.default_rng(9)
        for _ in range(40):
            seeds = rng.uniform(-3, 3, (3,4))
            goal = rng.uniform(-1, 1, (4,))
            calls = [0]
            def score(q):
                calls[0] += 1
                d = (q-goal)**2
                return -d.sum(1), d, d.max(1)
            reference = [scalar_polish(seed, score) for seed in seeds]
            scalar_calls = calls[0]
            calls[0] = 0
            actual = polish_peaks(seeds, score)
            for expected, got in zip(reference, actual):
                for x, y in zip(expected, got):
                    np.testing.assert_array_equal(x,y)
            self.assertLess(calls[0], scalar_calls)

    def test_single_and_empty_peak(self):
        def score(q):
            return -np.square(q).sum(1), np.abs(q), np.zeros(len(q))
        self.assertEqual(polish_peaks([], score), [])
        seed = np.zeros(4)
        for a,b in zip(polish_peaks([seed],score)[0],scalar_polish(seed,score)):
            np.testing.assert_array_equal(a,b)


if __name__ == "__main__":
    unittest.main()
