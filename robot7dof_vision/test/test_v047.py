"""Host regression tests. Build the optional extension to test projection."""
import sys
import unittest
from unittest.mock import patch, MagicMock
import numpy as np

from robot7dof_vision.depth_budget import DepthBudget, ColorBudget
from robot7dof_vision.vision_benchmark import Stream, integration_checks, motion_metrics

try:
    from robot7dof_vision._projection import project
except ImportError:
    project = None


def fixture(width, height, count, bands):
    # Bypass only the OpenCV camera model setup. Test real scatter/merge.
    with patch.dict(sys.modules, {"cv2": MagicMock()}):
        from robot7dof_vision.preprocess import DepthRegistrarFast
    r = DepthRegistrarFast.__new__(DepthRegistrarFast)
    rng = np.random.default_rng(47)
    r.wc, r.hc, r.size_d, r.bands = width, height, (count, 1), bands
    r._wlut0 = np.zeros(65536, np.float32)
    r._wlut0[1:] = 1 / np.arange(1, 65536, dtype=np.float32)
    r.wlut, r.offset, r.tz = r._wlut0, 0., np.float32(-3.85)
    r.ku, r.kv = rng.uniform(-1000, 1000, (2,count)).astype('f')
    r.u0 = rng.uniform(-1, width+1, count).astype('f')
    r.v0 = rng.uniform(-1, height+1, count).astype('f')
    r.cz = rng.uniform(.95, 1.05, count).astype('f')
    r.outs = [np.empty(width*height+1, np.uint16) for _ in range(bands)]
    r._merge_scratch = np.empty(width*height, np.uint16)
    edges = np.linspace(0, count, bands+1).astype(int)
    r.slices = [slice(int(i), int(j)) for i,j in zip(edges,edges[1:])]
    r.pool = r.cmap = r.project_native = None
    z = rng.integers(300,1500,count,dtype=np.uint16)
    z[::7] = 0
    z[1::121] = 65535
    return r, z


@unittest.skipUnless(project, "build_ext --inplace required")
class Projection(unittest.TestCase):
    def test_equal(self):
        for bands in (1,2,3):
            r,z = fixture(41, 32, 16001, bands)
            for offset in (0., .077, -.07):
                r.set_offset(offset)
                for bias in (None, np.linspace(-.0001,.0001,z.size)):
                    r.set_bias(bias)
                    r.project_native = None
                    ref = r.apply(z)
                    r.project_native = project
                    np.testing.assert_array_equal(r.apply(z), ref)
                    np.testing.assert_array_equal(r.apply(z*0), 0)

    def test_invalid_buffers(self):
        r,z = fixture(9, 8, 36, 2)
        r.project_native = project
        r.set_bias(np.ones(10))
        with self.assertRaises(ValueError):
            r.apply(z)
        r.set_bias(None)
        r.ku = r.ku.astype('d')
        with self.assertRaises(ValueError):
            r.apply(z)
        r.ku = r.ku.astype('f')
        r.slices[-1] = slice(18, 37)
        with self.assertRaises(ValueError):
            r.apply(z)


class Dynamic(unittest.TestCase):
    def test_pressure(self):
        b,c = DepthBudget(dynamic=True), ColorBudget()
        for i in range(15):
            b.observe(i/30, i/30, True, .08)
        self.assertEqual(b.rate(15),4)
        c.update(b.pressure(.5),.5)
        self.assertEqual(c.rate(0,.6),8)
        self.assertEqual(c.rate(5,.6),5)
        self.assertEqual(c.rate(0,1.6),0)
        for i in range(15,75):
            b.observe(i/30,i/30,True,.01)
        self.assertEqual(b.rate(15),8)

    def test_motion(self):
        x = dict(is_moving=True, vel_world_mps=[.2,0,0])
        self.assertEqual(motion_metrics([x])["visible_moving"],1)
        self.assertEqual(motion_metrics([dict(x,occluded=True)])["visible_moving"],0)
        for v in (None, [0,0,0], [1,2,float("nan")], [1,2]):
            self.assertTrue(motion_metrics([dict(x,vel_world_mps=v)])["invalid_motion"])

    def test_dynamic_checks(self):
        s = Stream()
        def checks(end):
            return integration_checks({"/obstacles/json":s},end,end,expect_yolo=False,
                expect_obstacles=True,camera_only=True,dynamic=True)["checks"]
        self.assertFalse(checks(1)["obstacle_peak_age_ms"]["passed"])
        for i in range(30):
            stamp = 10**9 + i*33333333
            s.frame(i/30, stamp, stamp+85000000, {"visible_moving":1,"world_tf":True})
        self.assertTrue(checks(1)["visible_motion_frames"]["passed"])
        self.assertTrue(checks(1)["obstacle_peak_age_ms"]["passed"])
        self.assertFalse(checks(1.1)["obstacle_peak_age_ms"]["passed"])
        s.frame(1.,stamp,stamp+90000000,{})
        self.assertFalse(checks(1.1)["obstacle_stamp_errors"]["passed"])

    def test_priority(self):
        import os
        import threading
        from robot7dof_vision.depth_budget import lower_hd_priority
        with patch("sys.platform", "linux"), patch("os.getpriority",return_value=7), patch("os.setpriority") as call:
            self.assertEqual(lower_hd_priority(),7)
            call.assert_called_once_with(os.PRIO_PROCESS,threading.get_native_id(),7)
            call.side_effect = PermissionError()
            self.assertIsNone(lower_hd_priority())


class DepthRegression(unittest.TestCase):
    def test_invalid_point_cannot_replace_neighbour(self):
        r, _ = fixture(1, 1, 2, 1)
        for array in (r.ku, r.kv, r.u0, r.v0):
            array.fill(0)
        for backend in (None, project):
            r.project_native = backend
            for raw, scale, offset in ((65535, 1.01, 0), (65000, 1.02, 0),
                                       (2, 1, -2), (1, 1, -5)):
                r.cz[:] = [1, scale]
                r.tz = np.float32(offset)
                for good in (800, 0):
                    result = r.apply(np.array([good, raw], dtype=np.uint16))
                    self.assertEqual(result.item(), good + offset if good else 0)

    def test_fast_outage_and_recovery(self):
        for dynamic in (True, False):
            b = DepthBudget(dynamic=dynamic)
            self.assertEqual(b.rate(15, 0), 4 if dynamic else 15)
            b.observe(0, 1, True, .01)
            self.assertEqual(b.rate(15, .5), 15)
            self.assertEqual(b.rate(15, .51), 4 if dynamic else 15)
            self.assertEqual(b.rate(3, .51), 3)
            b.observe(1, 2, True, .01)
            self.assertEqual(b.rate(15, 1), 4 if dynamic else 12)
            for i in range(1, 61):
                b.observe(1+i/30, 2+i/30, True, .01)
            self.assertEqual(b.rate(15, 3), 8 if dynamic else 15)
