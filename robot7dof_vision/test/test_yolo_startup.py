"""Exercise YOLO startup through the model-loading boundary without ROS or a GPU."""
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch

import robot7dof_vision
import numpy  # noqa: F401 - keep native module loaded across sys.modules patches


class ParameterNode:
    def __init__(self, name):
        self.params = {}
        self.callbacks = []

    def declare_parameter(self, name, default):
        param = SimpleNamespace(name=name, value=self.overrides.get(name, default))
        # Jazzy runs registered on-set callbacks during declaration too.
        for callback in self.callbacks:
            result = callback([param])
            if not result.successful:
                raise ValueError(result.reason)
        self.params[name] = param
        return param

    def get_parameter(self, name):
        return self.params[name]

    def add_on_set_parameters_callback(self, callback):
        self.callbacks.append(callback)

    add_post_set_parameters_callback = create_publisher = create_timer = MagicMock()
    create_subscription = get_logger = MagicMock()


class ModelBoundary(Exception):
    pass


class StartupTests(unittest.TestCase):
    def startup(self, enabled, directory, *, v0414=False, v0415=False, v0416=False, v0417=False):
        names = ("rclpy", "rclpy.node", "rclpy.qos", "rclpy.time", "rcl_interfaces.msg",
                 "sensor_msgs.msg", "std_msgs.msg", "visualization_msgs.msg", "tf2_ros",
                 "robot7dof_vision.perf_probe", "cv2")
        modules = {name: MagicMock() for name in names}
        modules["rclpy.node"].Node = ParameterNode
        modules["rcl_interfaces.msg"].SetParametersResult = SimpleNamespace
        path = Path(__file__).parents[1] / "robot7dof_vision" / "yolo_detector.py"
        spec = spec_from_file_location("robot7dof_vision._startup_test", path)
        module = module_from_spec(spec)
        with patch.dict("sys.modules", modules), patch.object(robot7dof_vision, "_fit", MagicMock(), create=True):
            spec.loader.exec_module(module)
            cls = module.YoloDetector
            cls.overrides = dict.fromkeys(("vision_v049", "vision_v0410", "vision_v0411",
                                           "vision_v0412", "vision_v0413"), enabled)
            cls.overrides["vision_v0414"] = v0414
            cls.overrides["vision_v0415"] = v0415
            cls.overrides["vision_v0416"] = v0416
            cls.overrides["vision_v0417"] = v0417
            if directory is not None:
                cls.overrides["vision_evidence_dir"] = directory
            cls.load_model = MagicMock(side_effect=ModelBoundary)
            node = cls.__new__(cls)
            with self.assertRaises(ModelBoundary):
                node.__init__()
            self.assertEqual(node.evidence is not None, bool(directory))
            change = SimpleNamespace(name="vision_evidence_dir", value="/changed")
            self.assertFalse(node.callbacks[0]([change]).successful)
            for name in ("vision_v049", "vision_v0413", "vision_v0416", "vision_v0417"):
                change = SimpleNamespace(name=name, value=True)
                result = node.callbacks[0]([change])
                self.assertFalse(result.successful)
                self.assertIn("restart", result.reason)

    def test_default(self):
        self.startup(False, None)

    def test_t20_without_evidence(self):
        self.startup(True, None)

    def test_t20_with_evidence(self):
        self.startup(True, "/tmp/t20")

    def test_directory_requires_profile(self):
        with self.assertRaisesRegex(ValueError, "requires vision_v0413"):
            self.startup(False, "/tmp/t20")

    def test_t21_with_and_without_evidence(self):
        for directory in ("", "/tmp/t21"):
            with self.subTest(directory=directory):
                self.startup(True, directory, v0414=True)

    def test_t21_requires_t20(self):
        with self.assertRaisesRegex(ValueError, "requires vision_v0413"):
            self.startup(False, "", v0414=True)

    def test_t22(self):
        self.startup(True, "", v0414=True, v0415=True)
        self.startup(True, "/tmp/t22", v0414=True, v0415=True)
        with self.assertRaisesRegex(ValueError, "requires vision_v0414"):
            self.startup(True, "", v0415=True)

    def test_t23(self):
        self.startup(True, "", v0414=True, v0415=True, v0416=True)
        self.startup(True, "/tmp/t23", v0414=True, v0415=True, v0416=True)
        with self.assertRaisesRegex(ValueError, "requires vision_v0415"):
            self.startup(True, "", v0414=True, v0416=True)

    def test_t24(self):
        self.startup(True, "", v0414=True, v0415=True, v0416=True, v0417=True)
        self.startup(True, "/tmp/t24", v0414=True, v0415=True, v0416=True, v0417=True)
        with self.assertRaisesRegex(ValueError, "requires vision_v0416"):
            self.startup(True, "", v0414=True, v0415=True, v0417=True)
