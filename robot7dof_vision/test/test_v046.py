"""Host-only regression tests for v0.4.6."""
import unittest
from robot7dof_vision.capture_guard import CaptureGuard
from robot7dof_vision.depth_budget import DepthBudget, RGBFallback
from robot7dof_vision.frame_schedule import LatestSlot, CaptureRateGate


class TestDepthBudget(unittest.TestCase):
    def setUp(self):
        self.b = DepthBudget()
        self.t = 100.

    def feed(self, n, age=.025, frozen=False):
        for _ in range(n):
            self.t += 1/30
            self.b.observe(self.t, 1 if frozen else self.t-age, age <= .1, age)

    def test_overload_recovery(self):
        self.feed(4, .08)
        self.assertEqual(self.b.rate(15), 15)
        self.feed(1, .08)
        self.assertEqual(self.b.rate(15), 12)
        self.feed(5, .08)
        self.assertEqual(self.b.rate(15), 8)
        self.assertEqual(self.b.rate(6), 6)
        self.assertEqual(self.b.rate(0), 8)
        self.feed(59)
        self.assertEqual(self.b.rate(15), 8)
        self.feed(1)
        self.assertEqual(self.b.rate(15), 12)
        self.feed(60)
        self.assertEqual(self.b.rate(15), 15)

    def test_t10b_replay(self):
        fast, hd = CaptureGuard(.10, .15), CaptureGuard(.15, .22)
        for i in range(8175):
            now = 100+i/27.25
            stamp = now-.361
            self.assertFalse(hd.accepts(stamp, now))
            self.assertFalse(fast.accepts(stamp, now))
            self.b.observe(now, stamp, False, .361)
        self.assertEqual(self.b.rate(15), 8)
        self.feed(150, frozen=True)
        self.assertEqual(self.b.rate(15), 8)

    def test_late_publication(self):
        for _ in range(5):
            self.b.overrun()
            self.feed(1)
        self.assertEqual(self.b.rate(15), 12)
        self.t += 1
        self.feed(1)
        self.assertEqual(self.b.rate(15), 8)

    def test_rgb_only_never_throttles_depth(self):
        f = RGBFallback()
        self.assertFalse(f.skip(1., False))
        self.assertTrue(f.skip(1.01, False))
        self.assertFalse(f.skip(1.02, True))
        self.assertFalse(f.skip(1.03, False))
        self.assertFalse(f.skip(1.24, False))

    def test_slots_independent_under_hd_stall(self):
        fast, hd = LatestSlot(), LatestSlot()
        gate = CaptureRateGate()
        kept = 0
        for i in range(300):
            msg = object()
            fast.put(msg)
            hd.put(msg)
            self.assertIs(fast.get(0), msg)
            kept += gate.check(1+i/30, i/30, self.b.rate(15)) is None
        self.assertEqual(kept, 150)
        self.assertIs(hd.get(0), msg)
        self.assertIsNone(hd.get(0))

    def test_color_lease_and_silence(self):
        from robot7dof_vision.depth_budget import ColorBudget
        color = ColorBudget()
        self.feed(1)
        self.assertEqual(self.b.pressure(self.t), 0)
        color.update(self.b.pressure(self.t + .6), 10.)
        self.assertEqual(color.rate(0., 10.1), 15.)
        self.assertEqual(color.rate(10., 10.1), 10.)
        color.update(255, 10.2)
        self.assertEqual(color.rate(0., 11.), 0.)
        color.update(1, 12.)
        self.assertEqual(color.rate(0., 12.2), 24.)
        color.update(0, 12.3)
        self.assertEqual(color.rate(0., 12.4), 0.)


class LaunchTests(unittest.TestCase):
    """Exercise actual launch parameter composition with stand-ins for ROS actions."""
    def launch(self, **overrides):
        import runpy
        from pathlib import Path
        from unittest.mock import MagicMock, patch

        names = ["ament_index_python.packages", "launch", "launch.actions",
                 "launch.launch_description_sources", "launch.substitutions", "launch_ros.actions"]
        modules = {n: MagicMock() for n in names}
        modules[names[0]].get_package_share_directory.return_value = "/test"
        modules["launch"].LaunchDescription.side_effect = lambda actions: actions
        modules["launch.actions"].DeclareLaunchArgument.side_effect = lambda name, **kw: (name, kw["default_value"])
        modules["launch_ros.actions"].Node.side_effect = lambda **kw: kw
        with patch.dict("sys.modules", modules):
            ns = runpy.run_path(str(Path(__file__).parents[1]/"launch"/"camera.launch.py"))
            cfg = dict(ns["generate_launch_description"]()[:-1])
            cfg.update(obstacles="true", yolo="true")
            cfg.update(overrides)
            modules["launch.substitutions"].LaunchConfiguration.side_effect = (
                lambda key: MagicMock(perform=lambda context: cfg[key]))
            return {n["name"]: n for n in ns["setup"](None) if isinstance(n, dict)}

    def test_isolated(self):
        nodes = self.launch(depth_isolated="true")
        self.assertNotIn("depth_filter_fast", nodes)
        p = nodes["depth_pipeline"]["parameters"][0]
        self.assertEqual((p["hd_threads"], p["fast_threads"]), (3, 2))
        self.assertTrue(p["isolated"] and p["capture_guard"])
        self.assertTrue(nodes["yolo_detector"]["parameters"][-1]["limit_rgb_fallback"])
        self.assertTrue(nodes["color_enhance"]["parameters"][-1]["adaptive_color"])
        self.assertEqual(nodes["depth_pipeline"]["additional_env"]["OPENBLAS_NUM_THREADS"], "1")

    def test_dynamic_profile(self):
        p = self.launch(dynamic_obstacles="true")["depth_pipeline"]["parameters"][0]
        self.assertTrue(p["dynamic_obstacles"] and p["isolated"] and p["capture_guard"])
        for kw in (dict(align="hw"), dict(capture_guard="false"), dict(obstacles="false")):
            with self.assertRaises(RuntimeError):
                self.launch(dynamic_obstacles="true", **kw)

    def test_control_and_legacy(self):
        nodes = self.launch()
        self.assertIn("depth_filter_fast", nodes)
        self.assertNotIn("depth_pipeline", nodes)
        self.assertFalse(nodes["color_enhance"]["parameters"][-1]["adaptive_color"])
        old = self.launch(depth_shared_ingress="true")
        self.assertFalse(old["depth_pipeline"]["parameters"][0]["isolated"])

    def test_reject_disabled_guard_and_missing_lanes(self):
        for key in ("capture_guard", "obstacles", "filter"):
            with self.assertRaises(RuntimeError):
                self.launch(depth_isolated="true", **{key: "false"})
