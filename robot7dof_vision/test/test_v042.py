"""ROS-free regression tests for v0.4.2 handoff and capture freshness."""
import math
import threading
import unittest

import numpy as np

from robot7dof_bridge.vision_freshness import (
    capture_age_s, fresh_age, result_capture_stamp, newer_capture, age_since_receive,
)
from robot7dof_vision.frame_schedule import LatestSlot
from robot7dof_vision.pose_symmetry import square_yaw, square_delta
from robot7dof_vision.fit_search import rotate_points


class FreshnessTests(unittest.TestCase):
    def test_invalid_and_future(self):
        for stamp in (None, 0, -1, float("nan"), float("inf"), 101, "bad"):
            self.assertIsNone(capture_age_s(stamp, 100))
        self.assertEqual(capture_age_s(100.01, 100), 0)

    def test_oldest_and_deadline(self):
        stamp = result_capture_stamp({"stamp": 100, "capture_stamp": 99.9})
        self.assertEqual(stamp, 99.9)
        self.assertIsNone(fresh_age(stamp, 100.3, 0.35))
        self.assertAlmostEqual(fresh_age(stamp, 100.1, 0.35), 0.2)
        self.assertIsNone(result_capture_stamp({"stamp": 100, "capture_stamp": 0}))

    def test_replay_epoch(self):
        self.assertFalse(newer_capture(10, 10, 10.1))
        self.assertFalse(newer_capture(9.9, 10, 10.1))
        self.assertTrue(newer_capture(10.1, 10, 10.1))
        self.assertTrue(newer_capture(1, 10, 1.1))

    def test_age_does_not_stop_after_receive(self):
        self.assertAlmostEqual(age_since_receive(.1, 50, 50.2), .3)
        self.assertTrue(math.isinf(age_since_receive(None, 50, 50.1)))
        self.assertTrue(math.isinf(age_since_receive(.1, 50, 49)))


class HandoffTests(unittest.TestCase):
    def test_latest_only(self):
        slot = LatestSlot()
        self.assertFalse(slot.put(1))
        self.assertTrue(slot.put(2))
        self.assertEqual(slot.get(0), 2)
        self.assertIsNone(slot.get(0))

    def test_close_wakes_consumer(self):
        slot = LatestSlot()
        got = []
        thread = threading.Thread(target=lambda: got.append(slot.get(2)))
        thread.start()
        slot.close()
        thread.join(1)
        self.assertFalse(thread.is_alive())
        self.assertEqual(got, [None])
        self.assertFalse(slot.put(3))
        self.assertIsNone(slot.get(0))


class GeometryTests(unittest.TestCase):
    def test_square_symmetry(self):
        a = math.radians(29)
        self.assertAlmostEqual(square_yaw(a - math.pi/2), a)
        self.assertAlmostEqual(square_delta(a - math.pi/2, a), 0)
        self.assertAlmostEqual(math.degrees(square_delta(math.radians(-44), math.radians(44))), 2)

    def test_rotation_equivalence(self):
        rng = np.random.default_rng(42)
        theta = rng.uniform(-math.pi, math.pi, 150)
        c, s = np.cos(theta), np.sin(theta)
        rotations = np.stack([c, -s, s, c], axis=-1).reshape(-1, 2, 2)
        points = rng.normal(size=(57, 2))
        np.testing.assert_allclose(rotate_points(rotations, points),
                                   np.einsum("bij,nj->bni", rotations, points),
                                   atol=1e-12, rtol=1e-12)


if __name__ == "__main__":
    unittest.main()
