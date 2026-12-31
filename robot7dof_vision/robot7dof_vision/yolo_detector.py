"""Node nhận dạng vật gắp bằng YOLO-seg + đo độ sâu + đổi sang hệ world (Giai đoạn 6, Phần D - v2).

    ros2 run robot7dof_vision yolo_detector --ros-args -p model:=$HOME/.ros/robot7dof_vision/yolo/best.engine
    ros2 launch robot7dof_vision camera.launch.py yolo:=true

Vào: /camera/color_enhanced/image_raw   ảnh màu đã chuẩn hóa (đúng ảnh dùng để chụp tập huấn luyện)
     /camera/depth_filtered/image_raw   độ sâu đã căn theo ảnh màu và đã lọc (16UC1, mm)
     /camera/depth_filtered/camera_info thông số nội của ảnh màu
Ra:  /targets/json    std_msgs/String {"stamp", "frame_id", "world_frame", "infer_ms", "targets": [...]}
     /targets/markers visualization_msgs/MarkerArray (cập nhật tăng dần không nháy DELETEALL)
     /targets/debug   bgr8: ảnh màu vẽ viền + số đo (chỉ phát khi có node nhận)
     /targets/debug/compressed  JPEG của ảnh trên, QoS reliable, tối đa debug_jpeg_hz (chỉ phát khi có node nhận):
                      cho bản sao số Unity, vì ROS-TCP-Endpoint đăng ký reliable nên không nhận được /targets/debug

obstacle_detector đọc /targets/json để loại trừ vật gắp; pick_place đọc tọa độ world và cờ `stable`.
"""
import array
import json
import math
import os
import threading
import time

import cv2
import numpy as np

from . import scheduler_probe
import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from .target_evidence import TargetEvidence
from .geometry import R_to_quat, R_to_rpy_deg, tf_msg_to_T
from .obstacles import Background, pixel_rays, plane_basis
from .depth_budget import RGBFallback
from .ros_utils import DATA_DIR, array_to_msg, camera_info_KD, color_view, depth16_view
from .color_pose import TopFaceFitter
from .frame_schedule import FramePairer, InferencePacer, LatestSlot
from robot7dof_bridge.vision_freshness import fresh_age, TARGET_MAX_AGE_S
from .targets import Target, TargetMeasurer, TargetParams, TargetSmoother, rasterize, refine_by_color, simplify_poly, validated
from .yolo_env import import_yolo
from .engine_contract import DEFAULT_ENGINE, resolve_model, manifest_path, load_manifest, check_runtime, precision_kwargs
from .vision_engine import runtime_fingerprint
from .engine_backend import POLICY, prediction_policy, backend_details, require_external_nms, engine_io

LATEST_ONLY = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
PALETTE = [(80, 200, 255), (255, 170, 40), (120, 255, 120), (255, 90, 200), (90, 90, 255), (255, 255, 90)]
YOLO_DIR = os.path.join(DATA_DIR, "yolo")


def default_model():
    return str(resolve_model(YOLO_DIR))


def stamp_s(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def target_in_world(t: Target, T_wo):
    """Đổi tâm khối, tâm mặt trên và hướng gắp từ hệ quang học ảnh màu sang hệ world."""
    if not t.ok or t.center_cam is None or t.top_center_cam is None or t.R_cam is None:
        return {}
    R_wo, t_wo = T_wo[:3, :3], T_wo[:3, 3]
    center_w = R_wo @ t.center_cam + t_wo
    top_w = R_wo @ t.top_center_cam + t_wo
    R_w = R_wo @ t.R_cam

    if t.round:
        yaw_w = 0.0
    else:
        yaw_raw = math.degrees(math.atan2(R_w[1, 0], R_w[0, 0]))
        if yaw_raw >= 90.0 or yaw_raw < -90.0:
            R_w = R_w.copy()
            R_w[:, 0] = -R_w[:, 0]
            R_w[:, 1] = -R_w[:, 1]
            yaw_w = (yaw_raw + 90.0) % 180.0 - 90.0
        else:
            yaw_w = yaw_raw

    rpy_w = R_to_rpy_deg(R_w)
    quat_w = R_to_quat(R_w)
    return {
        "center_world_m": [round(float(v), 4) for v in center_w],
        "center_world_mm": [round(float(v * 1000.0), 1) for v in center_w],
        "top_center_world_m": [round(float(v), 4) for v in top_w],
        "top_center_world_mm": [round(float(v * 1000.0), 1) for v in top_w],
        "yaw_world_deg": round(float(yaw_w), 1),
        "rpy_world_deg": [round(float(v), 2) for v in rpy_w],
        "quat_world_xyzw": [round(float(v), 5) for v in quat_w],
    }


def _del_marker(header, ns, mid):
    m = Marker()
    m.header, m.ns, m.id = header, ns, int(mid)
    m.action = Marker.DELETE
    return m


from .perf_probe import PerfProbe, stamp_ns


class YoloDetector(Node):
    def __init__(self):
        super().__init__("yolo_detector")
        self.declare_parameter("model_backend", "auto")  # startup: auto | pt | trt
        self.declare_parameter("model", "")             # trống = default_model()
        self.declare_parameter("cv_threads", 1)
        if int(self.get_parameter("cv_threads").value) > 0:
            cv2.setNumThreads(int(self.get_parameter("cv_threads").value))
        self.declare_parameter("imgsz", 1280)
        self.declare_parameter("conf", 0.5)
        self.declare_parameter("iou", 0.5)
        self.declare_parameter("device", "0")           # "0" = GPU đầu tiên, "cpu" = CPU
        self.declare_parameter("half", True)            # FP16 trên GPU (.pt); .engine đã tự mang
        self.declare_parameter("retina_masks", False)   # False: nhanh hơn 10–25 ms & nhẹ VRAM ở 1280
        self.declare_parameter("poly_eps_px", 1.5)      # nén đa giác mặt nạ (giảm kích thước JSON 5–10x)
        self.declare_parameter("limit_rgb_fallback", False)
        self.declare_parameter("pipeline_overlap", True)  # startup: GPU inference + CPU measurement
        self.declare_parameter("capture_max_age_s", TARGET_MAX_AGE_S)
        self.declare_parameter("pair_preferred_dt_s", 0.020)  # startup, <=0 restores v0.4.2 matcher
        self.v049 = self.declare_parameter("vision_v049", False).value
        self.v0410 = self.declare_parameter("vision_v0410", False).value
        self.v0411 = self.declare_parameter("vision_v0411", False).value
        self.v0412 = self.declare_parameter("vision_v0412", False).value
        self.v0413 = self.declare_parameter("vision_v0413", False).value
        self.v0414 = self.declare_parameter("vision_v0414", False).value
        self.v0415 = self.declare_parameter("vision_v0415", False).value
        self.v0416 = self.declare_parameter("vision_v0416", False).value
        self.v0417 = self.declare_parameter("vision_v0417", False).value
        if self.v0417 and not self.v0416:
            raise ValueError("vision_v0417 requires vision_v0416")
        if self.v0416 and not self.v0415:
            raise ValueError("vision_v0416 requires vision_v0415")
        if self.v0415 and not self.v0414:
            raise ValueError("vision_v0415 requires vision_v0414")
        if self.v0414 and not self.v0413:
            raise ValueError("vision_v0414 requires vision_v0413")
        if self.v0413 and not self.v0412:
            raise ValueError("vision_v0413 requires vision_v0412")
        if self.v0412 and not self.v0411:
            raise ValueError("vision_v0412 requires vision_v0411")
        if self.v0411 and not self.v0410:
            raise ValueError("vision_v0411 requires vision_v0410")
        if self.v0410:
            from . import _fit
            if not all(callable(getattr(_fit, name, None)) for name in ("project_edges", "edge_scores")):
                raise RuntimeError("rebuild robot7dof_vision for vision_v0410")
        self.declare_parameter("pair_grace_s", .080 if self.v0412 else .035)  # startup, shorter wait for a better color
        self.declare_parameter("inference_start_max_age_s", 0.250)  # reserve time for computation; 0 disables
        self.declare_parameter("rate_hz", 15.0)         # trần tần số chạy (0 = nhanh nhất có thể)
        self.declare_parameter("debug_jpeg_hz", 10.0)   # trần tần số /targets/debug/compressed (0 = tắt)
        self.declare_parameter("debug_jpeg_quality", 80)
        self.declare_parameter("debug_jpeg_width", 960)     # Unity hiện rộng nhất khoảng 640 px và giải nén ở luồng vẽ: 1280 chỉ tốn thêm; 0 = giữ nguyên cỡ
        self.declare_parameter("max_dt_s", 0.12)        # lệch thời gian tối đa giữa ảnh màu và độ sâu
        self.declare_parameter("world_frame", "world")
        self.declare_parameter("color_topic", "/camera/color_enhanced/image_raw")
        self.declare_parameter("depth_topic", "/camera/depth_filtered/image_raw")
        self.declare_parameter("info_topic", "/camera/depth_filtered/camera_info")
        self.declare_parameter("background_file", "")   # trống = background_<w>x<h>.npz nếu có
        self.declare_parameter("use_background", True)
        # Tham số lọc ổn định theo thời gian (TargetSmoother)
        # Tâm ngang + góc theo cạnh mặt trên trên ảnh màu (color_pose.py), chỉ cho vật đúng cỡ này; [0, 0, 0] = tắt, chỉ dùng độ sâu
        self.declare_parameter("color_box_mm", [28.0, 28.0, 92.0])
        self.declare_parameter("color_max_per_frame", 2)   # số vật khớp mỗi khung (~10-20 ms/vật), xoay vòng nếu nhiều hơn
        self.declare_parameter("smooth_enabled", True)
        self.declare_parameter("smooth_match_m", 0.025)
        self.declare_parameter("smooth_hold", 0 if self.v0413 else 3)
        self.declare_parameter("confirm_stable", 3)
        self.declare_parameter("smooth_median_win", 3)
        self._tp_defaults = TargetParams().__dict__
        for k, v in self._tp_defaults.items():
            self.declare_parameter(k, v)

        p = lambda k: self.get_parameter(k).value  # noqa: E731
        self.world_frame = str(p("world_frame")).lstrip("/")
        self.imgsz = int(p("imgsz"))
        self.conf = float(p("conf"))
        self.iou = float(p("iou"))
        self.device = str(p("device"))
        self.half = bool(p("half"))
        self.retina_masks = bool(p("retina_masks"))
        self.poly_eps_px = float(p("poly_eps_px"))
        self._infer_config = (self.imgsz, self.conf, self.iou, self.retina_masks, self.poly_eps_px)
        self.rate_hz = float(p("rate_hz"))
        self.pipeline_overlap = bool(p("pipeline_overlap"))
        self.rgb_fallback = RGBFallback() if p("limit_rgb_fallback") else None
        self.capture_max_age_s = float(p("capture_max_age_s"))
        self.inference_start_max_age_s = float(p("inference_start_max_age_s"))
        preferred = float(p("pair_preferred_dt_s"))
        grace = float(p("pair_grace_s"))
        if (not all(math.isfinite(v) for v in (preferred, grace, self.inference_start_max_age_s))
                or preferred < 0 or grace < 0 or self.inference_start_max_age_s < 0):
            raise ValueError("invalid pair/admission parameters")
        self._measurement_slot = LatestSlot()
        self._last_processed_stamp = None
        self.max_dt_s = float(p("max_dt_s"))
        self.smooth_enabled = bool(p("smooth_enabled"))
        self.color_box = self._box(p("color_box_mm"))
        if self.v0413 and (not self.color_box or not np.isfinite(self.color_box).all()
                           or not self.smooth_enabled or p("confirm_stable") < 3 or p("smooth_hold") != 0):
            raise ValueError("vision_v0413 requires finite positive box, smoothing, smooth_hold=0 and >=3 confirmations")
        self.color_max = max(1, int(p("color_max_per_frame")))
        self.fitter, self._turn = None, 0

        self._proc_lock = threading.Lock()  # bảo vệ cấu hình nóng, measurer, smoother, stats
        self.frames = FramePairer(count=lambda key: self.perf.count(key),
                                  deadline_wait=self.v049, preferred_dt_s=preferred or None, grace_s=grace if preferred else 0.1)         # bộ đệm ảnh màu & độ sâu, có khóa riêng
        self.info = None
        self.model = None
        self.engine_shape = None
        self.engine_validation = None
        self.engine_output = None
        self.measurer = None
        self.smoother = TargetSmoother(
            match_m=float(p("smooth_match_m")),
            hold=int(p("smooth_hold")),
            confirm_stable=int(p("confirm_stable")),
            median_win=int(p("smooth_median_win")),
            min_grip_mm=float(p("min_grip_mm")),
            max_grip_mm=float(p("max_grip_mm")),
        )
        self.stats = {"n": 0, "infer": [], "measure": [], "no_depth": 0, "n_pub": 0, "color_ok": 0, "color_no": 0}
        self._pub_mk_ids = set()
        self._t_align = 0.0

        # Jazzy also invokes on-set callbacks during declaration. Declare
        # startup-only parameters before installing the runtime guards.
        directory = self.declare_parameter("vision_evidence_dir", "").value
        if directory and not self.v0413:
            raise ValueError("vision_evidence_dir requires vision_v0413")

        self.add_on_set_parameters_callback(self._check_model_params)
        self.add_post_set_parameters_callback(self._after_set)
        self.perf = PerfProbe(self)
        self.perf.compact_frames = self.v0416
        self.evidence = TargetEvidence(directory, self.perf.count, burst=self.v0415) if directory else None
        self.pub_json = self.create_publisher(String, "/targets/json", 10)
        self.pub_mk = self.create_publisher(MarkerArray, "/targets/markers", 10)
        self.pub_dbg = self.create_publisher(Image, "/targets/debug", qos_profile_sensor_data)
        self.pub_jpg = self.create_publisher(CompressedImage, "/targets/debug/compressed", 2)
        self._t_raw = self._t_jpg = 0.0

        self.tf_buffer = None
        self._T_wo = None
        self._t_tf = 0.0
        self._tf_src = ""
        try:
            import tf2_ros
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        except Exception:  # noqa: BLE001
            self.get_logger().warn("không nạp được tf2_ros: chỉ phát tọa độ vật gắp trong hệ camera")

        self.create_subscription(Image, str(p("color_topic")), self.on_color, LATEST_ONLY)
        self.create_subscription(Image, str(p("depth_topic")), self.on_depth, LATEST_ONLY)
        self.create_subscription(CameraInfo, str(p("info_topic")), self.on_info, qos_profile_sensor_data)
        self.create_timer(10.0, self.report)
        self.load_model()
        self.running = True
        self.measure_worker = None
        if self.pipeline_overlap:
            self.measure_worker = threading.Thread(target=self.measure_loop, daemon=True, name="yolo_measure")
            self.measure_worker.start()
        self.worker = threading.Thread(target=self.loop, daemon=True, name="yolo_worker")
        self.worker.start()

    def _check_model_params(self, params):
        # Fixed-size engines must not accept a different shape at runtime.
        for prm in params:
            if prm.name.startswith("vision_v") or prm.name == "vision_evidence_dir" or (self.v0413 and prm.name in (
                    "color_box_mm", "smooth_enabled", "confirm_stable", "smooth_hold")):
                return SetParametersResult(successful=False, reason=f"{prm.name}: restart node")
            if prm.name in ("model", "model_backend", "device", "half", "pipeline_overlap"):
                return SetParametersResult(successful=False, reason=f"{prm.name}: restart node")
            if self.engine_shape is not None and prm.name == "imgsz" and int(prm.value) != max(self.engine_shape):
                return SetParametersResult(successful=False, reason="static engine input size; restart with matching model")
            if self.engine_validation and prm.name in ("conf", "iou", "retina_masks"):
                if prm.value != self.engine_validation[prm.name]:
                    return SetParametersResult(successful=False, reason="managed engine requires validated thresholds")
        return SetParametersResult(successful=True)

    def _after_set(self, params):
        with self._proc_lock:
            for prm in params:
                nm, val = prm.name, prm.value
                if nm == "world_frame":
                    self.world_frame = str(val).lstrip("/")
                    self._T_wo = None
                elif nm == "imgsz":
                    self.imgsz = int(val)
                elif nm == "conf":
                    self.conf = float(val)
                elif nm == "iou":
                    self.iou = float(val)
                elif nm == "retina_masks":
                    self.retina_masks = bool(val)
                elif nm == "poly_eps_px":
                    self.poly_eps_px = max(0.0, float(val))
                elif nm == "rate_hz":
                    self.rate_hz = float(val)
                elif nm == "capture_max_age_s":
                    self.capture_max_age_s = float(val)
                elif nm == "max_dt_s":
                    self.max_dt_s = float(val)
                elif nm == "color_box_mm":
                    self.color_box = self._box(val)
                    self.smoother.reset()
                elif nm == "color_max_per_frame":
                    self.color_max = max(1, int(val))
                elif nm == "smooth_enabled":
                    self.smooth_enabled = bool(val)
                    if not self.smooth_enabled:
                        self.smoother.reset()
                elif nm == "smooth_match_m":
                    self.smoother.match_m = float(val)
                elif nm == "smooth_hold":
                    self.smoother.hold = max(0, int(val))
                elif nm == "confirm_stable":
                    self.smoother.confirm_stable = max(1, int(val))
                elif nm == "smooth_median_win":
                    self.smoother.median_win = max(1, int(val))
                elif nm in self._tp_defaults:
                    if self.measurer is not None:
                        setattr(self.measurer.p, nm, type(getattr(self.measurer.p, nm))(val))
                    if nm == "min_grip_mm":
                        self.smoother.min_grip_mm = float(val)
                    elif nm == "max_grip_mm":
                        self.smoother.max_grip_mm = float(val)

            self._infer_config = (self.imgsz, self.conf, self.iou, self.retina_masks, self.poly_eps_px)

    # ------------------------------------------------------------------ nạp mô hình
    def load_model(self):
        by = str(self.get_parameter("model_backend").value).lower()
        explicit = str(self.get_parameter("model").value)
        try:
            path = str(resolve_model(YOLO_DIR, by, explicit))
            if not os.path.isfile(path):
                raise FileNotFoundError(path)
            if by == "auto" and not explicit and not path.lower().endswith(".engine") and os.path.isfile(os.path.join(YOLO_DIR, DEFAULT_ENGINE)):
                self.get_logger().warning("Managed TensorRT artifact not validated or stale; using " + path)
            if path.lower().endswith(".engine"):
                os.environ["YOLO_AUTOINSTALL"] = "false"
            YOLO = import_yolo()
            from ultralytics.utils import DEFAULT_CFG_DICT
            self._fp16_arg = precision_kwargs(DEFAULT_CFG_DICT)
            self.model_path = path
            self.model = YOLO(path, task="segment")
            managed = False
            if path.lower().endswith(".engine"):
                if manifest_path(path).is_file():
                    manifest, self.engine_shape = load_manifest(path)
                    check_runtime(manifest["runtime"], runtime_fingerprint(self.device))
                    self.engine_validation = manifest["validation"]
                    for key, value in (("conf", self.conf), ("iou", self.iou), ("retina_masks", self.retina_masks)):
                        if value != self.engine_validation[key]:
                            raise ValueError(f"{key} differs from engine validation; validate again")
                    managed = True
                    if self.v0410:
                        from .engine_output import EngineOutput
                        self.engine_output = EngineOutput(manifest["runtime"]["ultralytics"], self.perf.count)
                else:
                    raise ValueError("TensorRT requires passed v0.4.4b raw-NMS engine validation")
                if self.imgsz != max(self.engine_shape):
                    raise ValueError(f"imgsz must match static engine {self.engine_shape}")
            t0 = time.perf_counter()
            camera_hw = self.engine_validation["camera_shape"] if managed else (720, 1280)
            warm = np.zeros((*camera_hw, 3), np.uint8)
            self.predict(warm, self.imgsz, self.conf, self.iou, self.retina_masks)
            if managed:
                actual_details = backend_details(self.model)
                require_external_nms(actual_details)
                tensors, _ = engine_io(self.model, self.engine_shape)
                expected = self.engine_validation["backend_contract"]
                if tensors != sorted(expected["engine_io"], key=lambda t: t["name"]) or len(self.model.names) != expected["num_classes"]:
                    raise ValueError("live engine I/O differs from validated contract")
        except Exception as e:
            self.get_logger().error(f"không khởi tạo được YOLO: {e!r}; chọn yolo_backend:=pt để quay lại PyTorch")
            raise SystemExit(1) from e
        backend = getattr(getattr(self.model, "predictor", None), "model", None)
        self.perf.metadata.update(
            model_format=os.path.splitext(path)[1].lower(),
            requested_backend=by, selected_backend="tensorrt" if self.engine_shape else os.path.splitext(path)[1].lower(),
            engine_validated=managed, engine_input_hw=list(self.engine_shape) if self.engine_shape else None,
            engine_requested_precision="fp16" if managed else None,
            engine_inference_policy=POLICY if managed else None,
            engine_io_tensors=tensors if managed else None,
            backend_end2end=getattr(backend, "end2end", None),
            engine_warmup_ok=bool(self.engine_shape),
            backend=type(backend).__name__ if backend is not None else "unknown",
            backend_engine=bool(getattr(backend, "engine", False)),
            backend_pt=bool(getattr(backend, "pt", False)),
            model_file_is_pt=os.path.splitext(path)[1].lower() == ".pt",
            backend_onnx=bool(getattr(backend, "onnx", False)),
            backend_fp16=bool(getattr(backend, "fp16", False)),
            device=str(getattr(backend, "device", self.device)),
            imgsz=self.imgsz, pipeline_overlap=self.pipeline_overlap,
            capture_max_age_s=self.capture_max_age_s,
            vision_v049=self.v049, vision_v0417=self.v0417, vision_v0416=self.v0416, vision_v0415=self.v0415, vision_v0414=self.v0414, vision_v0413=self.v0413, vision_v0412=self.v0412, vision_v0411=self.v0411, vision_v0410=self.v0410, pair_preferred_dt_s=self.frames.preferred_dt_s, pair_grace_s=self.frames.grace_s,
            inference_start_max_age_s=self.inference_start_max_age_s)
        self.get_logger().info(
            f"mô hình {path}, lớp {self.model.names}, imgsz {self.imgsz}, thiết bị {self.device}, "
            f"retina_masks={self.retina_masks}; khởi động {1000 * (time.perf_counter() - t0):.0f} ms"
        )

    def predict(self, bgr, imgsz, conf, iou, retina_masks):
        fp16 = self.half and self.device != "cpu" and self.model_path.lower().endswith(".pt")
        shape_args = {}
        if self.engine_shape is not None:
            if self.engine_validation and tuple(bgr.shape[:2]) != tuple(self.engine_validation["camera_shape"]):
                raise ValueError("camera shape differs from validated engine input")
            shape_args = {"rect": False, **prediction_policy()}
            imgsz = list(self.engine_shape)
        return self.model.predict(
            bgr, imgsz=imgsz, conf=conf, iou=iou,
            device=self.device, **(self._fp16_arg if fp16 else {}), **shape_args,
            retina_masks=retina_masks, verbose=False,
        )[0]

    def lookup_world_T(self, source_frame, world_frame):
        src = (source_frame or "").lstrip("/")
        if self.tf_buffer is None or not world_frame or not src:
            return None
        now = time.monotonic()
        if self._T_wo is not None and self._tf_src == src and (now - self._t_tf) < 2.0:
            return self._T_wo
        try:
            tf = self.tf_buffer.lookup_transform(world_frame, src, Time())
            self._T_wo = tf_msg_to_T(tf.transform)
            self._tf_src = src
            self._t_tf = now
        except Exception:  # noqa: BLE001
            if self._T_wo is None:
                self.get_logger().warn(
                    f"chưa có TF {world_frame} <- {src} (chạy camera_tf.launch.py): "
                    "tạm phát vật gắp chỉ hệ camera", throttle_duration_sec=5.0,
                )
        return self._T_wo

    def on_color(self, msg):
        self.perf.count("color_input")
        stamp = stamp_s(msg.header)
        if fresh_age(stamp, self.get_clock().now().nanoseconds * 1e-9, self.capture_max_age_s) is None:
            self.perf.count("stale_color_ingress")
            return
        self.frames.add_color(stamp, msg)

    def on_depth(self, msg):
        self.perf.count("depth_input")
        stamp = stamp_s(msg.header)
        if fresh_age(stamp, self.get_clock().now().nanoseconds * 1e-9, self.capture_max_age_s) is None:
            self.perf.count("stale_depth_ingress")
            return
        self.frames.add_depth(stamp, msg)

    def on_info(self, msg):
        if self.info is None or (self.info.width, self.info.height) != (msg.width, msg.height):
            with self._proc_lock:
                self.info = msg
                self.measurer = None

    def same_size(self, color, depth):
        """depth nếu cùng cỡ với ảnh màu, không thì None (đã báo lỗi)."""
        if depth is not None and (depth.width, depth.height) != (color.width, color.height):
            self.get_logger().error(
                f"ảnh độ sâu {depth.width}x{depth.height} khác ảnh màu {color.width}x{color.height}: "
                "depth_filter phải căn độ sâu theo ảnh màu", throttle_duration_sec=10.0,
            )
            return None
        return depth

    def setup_measurer(self, w, h):
        """Khởi tạo TargetMeasurer (gọi bên trong self._proc_lock)."""
        if self.info is None:
            return False
        K, D = camera_info_KD(self.info)
        if K[0, 0] <= 0:
            self.get_logger().error("camera_info không có thông số nội", throttle_duration_sec=10.0)
            return False
        plane, bgd = None, None
        if bool(self.get_parameter("use_background").value):
            path = self.get_parameter("background_file").value or os.path.join(DATA_DIR, f"background_{w}x{h}.npz")
            if os.path.isfile(path):
                bg = Background.load(path)
                if bg.depth.shape == (h, w) and bg.plane is not None:
                    plane, bgd = bg.plane, bg.depth
                    self.get_logger().info(f"mặt ván lấy từ ảnh nền {path}")
        if plane is None:
            self.get_logger().info("không có ảnh nền hợp lệ: khớp mặt ván tại chỗ quanh từng vật")
            self.smoother.set_basis(None)
        else:
            self.smoother.set_basis(plane_basis(plane))
        p = TargetParams()
        for k in p.__dict__:
            setattr(p, k, type(getattr(p, k))(self.get_parameter(k).value))
        self.measurer = TargetMeasurer(K, D, pixel_rays((h, w), K, D), plane, p, bgd)
        self.smoother.set_grip_limits(p.min_grip_mm, p.max_grip_mm)
        self.fitter = TopFaceFitter(K, D, native=self.v0410)
        return True

    # ------------------------------------------------------------------ vòng xử lý
    def _pair_age(self, cmsg, dmsg):
        now = self.get_clock().now().nanoseconds * 1e-9
        ages = [fresh_age(stamp_s(m.header), now, self.capture_max_age_s)
                for m in (cmsg, dmsg) if m is not None]
        return max(ages) if ages and all(v is not None for v in ages) else None

    def loop(self):
        pacer = InferencePacer()
        while self.running and rclpy.ok():
            rate_hz, max_dt_s = self.rate_hz, self.max_dt_s
            if rate_hz > 0.0:
                remaining = pacer.remaining(time.monotonic(), rate_hz)
                if remaining > 0:
                    time.sleep(min(remaining, 0.05))
                    continue
            pair = self.frames.next(max_dt_s)
            if pair is None:
                continue
            if self.rgb_fallback and self.rgb_fallback.skip(time.monotonic(), pair[1] is not None):
                self.perf.count("rgb_fallback_skip")
                continue
            age = self._pair_age(*pair)
            if age is None:
                self.perf.count("stale_input_skip")
                continue
            if self.inference_start_max_age_s > 0 and age > self.inference_start_max_age_s:
                self.perf.count("inference_budget_skip")
                continue
            pacer.started(time.monotonic(), rate_hz, self.v0411 and pair[1] is not None)
            try:
                job = self.infer_pair(*pair, capture_age_at_start=age)
                if self.pipeline_overlap:
                    if self._measurement_slot.put(job):
                        self.perf.count("measurement_slot_overwrite")
                else:
                    self.measure_pair(job)
            except Exception as e:  # noqa: BLE001
                self.perf.count("error")
                self.get_logger().error(f"lỗi xử lý: {e!r}", throttle_duration_sec=5.0)

    def measure_loop(self):
        while self.running and rclpy.ok():
            job = self._measurement_slot.get()
            if job is None:
                continue
            try:
                self.measure_pair(job)
            except Exception as e:  # noqa: BLE001
                self.perf.count("error")
                self.get_logger().error(f"lỗi đo 3D: {e!r}", throttle_duration_sec=5.0)

    def infer_pair(self, cmsg, dmsg, capture_age_at_start=None):
        """Only this worker accesses the model / GPU result objects."""
        start = time.perf_counter()
        probe = scheduler_probe.start(self.v0414 and self.perf.enabled())
        dmsg = self.same_size(cmsg, dmsg)
        pair_wait_ms = self.frames.last_wait_ms
        img, enc = color_view(cmsg)
        bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if enc == "rgb8" else img
        imgsz, conf, iou, retina, poly_eps = self._infer_config

        t0 = time.perf_counter()
        r = self.predict(bgr, imgsz, conf, iou, retina)
        t1 = time.perf_counter()

        names = r.names
        dets = []
        polys = ()
        if r.masks is not None:
            if self.engine_output is not None and not retina:
                cls_arr, conf_arr, polys = self.engine_output.read(r)
            else:
                polys = r.masks.xy
                if len(polys):
                    cls_arr = r.boxes.cls.cpu().numpy().astype(int)
                    conf_arr = r.boxes.conf.cpu().numpy()
        if len(polys):
            for c, s, poly in zip(cls_arr, conf_arr, polys):
                if len(poly) < 3:
                    continue
                p_arr = np.array(poly, dtype=np.float32, copy=True)
                if poly_eps > 0.0:
                    p_arr = simplify_poly(p_arr, eps_px=poly_eps)
                if len(p_arr) >= 3:
                    dets.append((int(c), names[int(c)], float(s), p_arr))

        postprocess_done = time.perf_counter()
        # Do not pass the backend Result/tensors to the measurement thread.
        speed = getattr(r, "speed", {}) or {}
        backend_metrics = ({"inference_start_capture_age_ms": capture_age_at_start * 1000}
                           if capture_age_at_start is not None else {})
        for key in ("preprocess", "inference", "postprocess"):
            value = speed.get(key)
            if isinstance(value, (int, float)) and math.isfinite(value):
                backend_metrics["model_" + key + "_ms"] = float(value)
        backend_metrics.update(scheduler_probe.finish(probe, "inference"))
        self.perf.count("inference_done")
        return (cmsg, dmsg, bgr, dets, start, t0, t1, postprocess_done, pair_wait_ms, backend_metrics)

    def measure_pair(self, job):
        cmsg, dmsg, bgr, dets, start, t0, t1, postprocess_done, pair_wait_ms, backend_metrics = job
        measure_start = time.perf_counter()
        probe = scheduler_probe.start(self.v0414 and self.perf.enabled())
        age_at_measure = self._pair_age(cmsg, dmsg)
        if age_at_measure is None:
            self.perf.count("stale_measure_skip")
            return
        backend_metrics["measurement_start_capture_age_ms"] = age_at_measure * 1000
        color_ms = 0.0
        measured = 0
        stamp = stamp_s(cmsg.header)
        with self._proc_lock:
            if self._last_processed_stamp is not None and (
                    stamp <= self._last_processed_stamp or stamp - self._last_processed_stamp > 0.5):
                self.smoother.reset()
            self._last_processed_stamp = stamp
            if self.measurer is None and dmsg is not None:
                self.setup_measurer(cmsg.width, cmsg.height)
            targets = []
            if dmsg is None or self.measurer is None:
                self.stats["no_depth"] += 1
                targets = [
                    Target(c, n, s, False, "chưa có ảnh độ sâu khớp thời gian", poly_px=poly.tolist())
                    for c, n, s, poly in dets
                ]
            else:
                depth = depth16_view(dmsg)
                now = time.monotonic()
                if now - self._t_align >= 1.0:
                    self._t_align = now
                    if self.measurer.track_background(depth):
                        self.smoother.set_basis(plane_basis(self.measurer.plane))
                need_others = len(dets) > 1 and self._near_each_other(dets, self.measurer.p)
                masks = [rasterize(poly, depth.shape) for *_, poly in dets] if need_others else None
                for i, (c, n, s, poly) in enumerate(dets):
                    others = None
                    if need_others:
                        others = np.zeros(depth.shape, bool)
                        for j, m in enumerate(masks):
                            if j != i:
                                others |= m
                    targets.append(self.measurer.measure(c, n, s, poly, depth, others))
                refine_start = time.perf_counter()
                if self.v0413:
                    raw = targets
                    targets = validated(raw, self.color_box, self.perf.count)
                    if self.evidence and (len(raw) != 1 or not targets):
                        self.evidence.capture(stamp, stamp_s(dmsg.header), bgr, raw, self.color_box,
                                              depth=depth if self.v0415 else None)
                self._refine(targets, bgr)
                color_ms = (time.perf_counter()-refine_start)*1000
                measured = sum(t.pose_src == "color" for t in targets)

            if dmsg is None or self.measurer is None:
                # A fresh color outline is not a fresh 3D measurement. Never
                # republish a held graspable 3D target with a new color stamp.
                if self.evidence:
                    self.evidence.capture(stamp, None, bgr, targets, self.color_box)
                self.smoother.reset()
            elif self.smooth_enabled:
                targets = self.smoother.update(targets)
            else:
                targets.sort(key=lambda t: (not t.graspable, -t.conf))

            if self.v0413:
                checked = validated(targets, self.color_box, self.perf.count, final=True)
                if len(checked) != len(targets):
                    self.smoother.reset()
                targets = checked
            t2 = time.perf_counter()
            self.stats["n"] += 1
            self.stats["infer"].append(1000.0 * (t1 - t0))
            self.stats["measure"].append(1000.0 * (t2 - measure_start + postprocess_done - t1))
            self.stats["n_pub"] = len(targets)
            world_frame = self.world_frame

        if self._pair_age(cmsg, dmsg) is None:
            self.perf.count("stale_output_skip")
            with self._proc_lock:
                self.smoother.reset()
            return
        capture_stamp = min(stamp_s(m.header) for m in (cmsg, dmsg) if m is not None)
        if not self.publish(cmsg.header, targets, 1000.0 * (t1 - t0), world_frame, capture_stamp=capture_stamp):
            self.perf.count("stale_output_skip")
            with self._proc_lock:
                self.smoother.reset()
            return
        debug_start = time.perf_counter()
        self._publish_debug(cmsg.header, bgr, targets)
        end = time.perf_counter()
        backend_metrics.update(scheduler_probe.finish(probe, "measure_worker"))
        self.perf.frame(cmsg.header, infer_ms=(t1-t0)*1000, measure_ms=(t2-measure_start+postprocess_done-t1)*1000,
                        measurement_cpu_ms=(t2-measure_start)*1000,
                        color_refine_ms=color_ms, postprocess_ms=(postprocess_done-t1)*1000,
                        pair_wait_ms=pair_wait_ms, measurement_queue_ms=(measure_start-postprocess_done)*1000,
                        publication_ms=(debug_start-t2)*1000,
                        debug_ms=(end-debug_start)*1000, total_ms=(end-start)*1000,
                        rgb_depth_dt_ms=abs(stamp_ns(cmsg.header)-stamp_ns(dmsg.header))/1e6 if dmsg is not None else None,
                        depth_available=dmsg is not None, detections=len(dets), color_measured=measured, **backend_metrics)

    @staticmethod
    def _box(v):
        v = [float(x) for x in (v or [])]
        return v if len(v) == 3 and min(v) > 0 else None

    def _refine(self, targets, bgr):
        """Tâm ngang + góc theo ảnh màu (gọi bên trong self._proc_lock)."""
        ok = [t for t in targets if t.ok]
        if self.color_box is None or self.fitter is None or not ok:
            return
        n = min(self.color_max, len(ok))
        ok.sort(key=lambda t: float(t.top_center_cam[0]))          # thứ tự ổn định giữa các khung để xoay vòng đủ mọi vật
        p = self.measurer.p
        for i in range(n):
            t = ok[(self._turn + i) % len(ok)]
            try:
                good = refine_by_color(t, self.fitter, bgr, self.color_box, p.min_grip_mm, p.max_grip_mm)
            except (cv2.error, ValueError, np.linalg.LinAlgError) as e:
                good = False
                self.get_logger().warn(f"khớp ảnh màu lỗi: {e}", throttle_duration_sec=10.0)
            self.stats["color_ok" if good else "color_no"] += 1
        self._turn = (self._turn + n) % len(ok)

    @staticmethod
    def _near_each_other(dets, p):
        """Có hai vật sát nhau tới mức phần nở / vành quanh vật chạm nhau không (nếu không thì khỏi dựng mặt nạ cả khung)."""
        r = p.ring_out_px + 4
        bb = [(poly[:, 0].min() - r, poly[:, 1].min() - r, poly[:, 0].max() + r, poly[:, 1].max() + r) for *_, poly in dets]
        return any(a[0] < b[2] and b[0] < a[2] and a[1] < b[3] and b[1] < a[3] for i, a in enumerate(bb) for b in bb[i + 1:])

    def _publish_debug(self, header, bgr, targets):
        """Ảnh vẽ kết quả, chỉ tính khi có node nhận. Gọi sau khi đã phát /targets/json nên không làm trễ kết quả."""
        raw = self.pub_dbg.get_subscription_count() > 0
        hz = float(self.get_parameter("debug_jpeg_hz").value)
        now = time.monotonic()
        if self.v049:
            raw = raw and now - self._t_raw >= .2
        jpg = hz > 0 and self.pub_jpg.get_subscription_count() > 0 and now - self._t_jpg >= 1.0 / hz
        if not (raw or jpg):
            return
        img = draw_targets(bgr.copy(), targets)
        if raw:
            self._t_raw = now
            self.pub_dbg.publish(array_to_msg(img, "bgr8", header, direct=self.v049))
        if jpg:
            self._t_jpg = now if self.v049 else max(self._t_jpg + 1.0 / hz, now - 1.0 / hz)     # giữ nhịp trung bình: nguồn 15 Hz, trần 10 Hz -> 10 Hz, không tụt còn 7.5
            q = min(100, max(10, int(self.get_parameter("debug_jpeg_quality").value)))
            w = int(self.get_parameter("debug_jpeg_width").value)
            small = cv2.resize(img, (w, round(img.shape[0] * w / img.shape[1])), interpolation=cv2.INTER_AREA) if 0 < w < img.shape[1] else img
            ok, buf = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, q])
            if ok:
                self.pub_jpg.publish(CompressedImage(header=header, format="jpeg", data=array.array("B", buf.tobytes())))

    # ------------------------------------------------------------------ phát kết quả
    def _publish_markers(self, header, targets):
        ma = MarkerArray()
        cur_ids = set()
        for i, t in enumerate(targets):
            if not t.ok:
                continue
            cur_ids.add(i)
            m = Marker()
            m.header, m.ns, m.id = header, "targets", i
            m.type = Marker.CYLINDER if t.round else Marker.CUBE
            m.action = Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in t.center_cam)
            qx, qy, qz, qw = R_to_quat(t.R_cam)
            m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = (
                float(qx), float(qy), float(qz), float(qw),
            )
            m.scale.x, m.scale.y, m.scale.z = (max(float(v) / 1000.0, 0.001) for v in t.size_mm)
            m.color.r, m.color.g, m.color.b, m.color.a = (0.1, 0.9, 0.3, 0.7) if t.graspable else (0.9, 0.8, 0.1, 0.7)
            ma.markers.append(m)

            tx = Marker()
            tx.header, tx.ns, tx.id = header, "target_labels", i
            tx.type, tx.action = Marker.TEXT_VIEW_FACING, Marker.ADD
            top_lbl = t.top_center_cam + 0.025 * t.R_cam[:, 2]
            tx.pose.position.x, tx.pose.position.y, tx.pose.position.z = (float(v) for v in top_lbl)
            tx.scale.z = 0.018
            tx.color.r = tx.color.g = tx.color.b = tx.color.a = 1.0
            tx.text = f"{t.name} {t.conf:.2f}"
            ma.markers.append(tx)

        for gone_id in (self._pub_mk_ids - cur_ids):
            ma.markers.append(_del_marker(header, "targets", gone_id))
            ma.markers.append(_del_marker(header, "target_labels", gone_id))
        if ma.markers:
            self.pub_mk.publish(ma)
        self._pub_mk_ids = cur_ids

    def publish(self, header, targets, infer_ms, world_frame, capture_stamp=None):
        T_wo = self.lookup_world_T(header.frame_id, world_frame)
        items = []
        for i, t in enumerate(targets):
            d = dict(id=i, **t.to_dict())
            if T_wo is not None:
                d.update(target_in_world(t, T_wo))
            items.append(d)
        out = {
            "stamp": stamp_s(header),
            "capture_stamp": stamp_s(header) if capture_stamp is None else capture_stamp,
            "frame_id": header.frame_id,
            "world_frame": world_frame if T_wo is not None else "",
            "infer_ms": round(infer_ms, 1),
            "targets": items,
        }
        payload = String(data=json.dumps(out, ensure_ascii=False, separators=(",", ":")))
        if fresh_age(out["capture_stamp"], self.get_clock().now().nanoseconds * 1e-9,
                     self.capture_max_age_s) is None:
            return False
        self.pub_json.publish(payload)

        if self.pub_mk.get_subscription_count():
            self._publish_markers(header, targets)
        else:
            self._pub_mk_ids.clear()
        return True

    def report(self):
        with self._proc_lock:
            s = self.stats
            if not s["n"]:
                return
            snap = dict(s)
            wf = self.world_frame
            self.stats = {"n": 0, "infer": [], "measure": [], "no_depth": 0, "n_pub": s["n_pub"], "color_ok": 0, "color_no": 0}
        tf_state = f"TF {wf} OK" if self._T_wo is not None else "chưa có TF world"
        self.get_logger().info(
            f"{snap['n']} khung / 10 s ({snap['n'] / 10:.1f} fps), YOLO {np.mean(snap['infer']):.1f} ms, "
            f"đo {np.mean(snap['measure']):.1f} ms, {snap['n_pub']} vật gắp ({tf_state})"
            + (f", góc theo ảnh màu {snap['color_ok']}/{snap['color_ok'] + snap['color_no']}" if self.color_box else "")
            + (f", {snap['no_depth']} khung thiếu độ sâu" if snap["no_depth"] else "")
        )

    def destroy_node(self):
        self.running = False
        self._measurement_slot.close()
        if hasattr(self, "worker") and self.worker.is_alive():
            self.worker.join(timeout=2.0)
        if self.measure_worker is not None and self.measure_worker.is_alive():
            self.measure_worker.join(timeout=2.0)
        if self.evidence:
            self.evidence.close()
        super().destroy_node()


def draw_targets(img, targets, scale=1.0, offset=(0, 0)):
    """Vẽ viền + số đo vật gắp (chữ không dấu: OpenCV không vẽ được tiếng Việt có dấu).
    targets: list Target hoặc dict (từ /targets/json). scale: số hoặc (sx, sy)."""
    ox, oy = offset
    sxy = np.array(scale if np.ndim(scale) else (scale, scale), np.float32)
    small = float(sxy.min()) < 1.0
    h_img, w_img = img.shape[:2]
    for t in targets:
        raw_poly = t.poly_px if hasattr(t, "poly_px") else t.get("poly_px", [])
        if len(raw_poly) < 3:
            continue
        pts = np.clip(
            np.rint(np.asarray(raw_poly, np.float32).reshape(-1, 2) * sxy + [ox, oy]),
            -16384.0, 16384.0,
        ).astype(np.int32)
        d = t.to_dict() if hasattr(t, "to_dict") else t
        c = PALETTE[d["cls"] % len(PALETTE)] if d.get("graspable", False) else (0, 200, 255)
        if not d["ok"]:
            c = (0, 0, 255)
        cv2.polylines(img, [pts], True, c, 2, cv2.LINE_AA)
        txt = f"{d['name']} {d['conf']:.2f}"
        if d["ok"]:
            s = d["size_mm"]
            yaw_show = d.get("yaw_world_deg", d["yaw_deg"])
            txt += (
                f" D{s[0]:.0f} h{s[2]:.0f}" if d.get("round")
                else f" {s[0]:.0f}x{s[1]:.0f}x{s[2]:.0f} {yaw_show:+.0f}d"
            )
            if not d.get("graspable"):
                txt += " !kep"
        else:
            txt += " !do"
        x0 = min(max(0, int(pts[:, 0].min())), max(0, w_img - 60))
        y0 = min(max(int(pts[:, 1].min()) - 6, oy + 14), max(14, h_img - 6))
        cv2.putText(img, txt, (x0, y0), cv2.FONT_HERSHEY_SIMPLEX, 0.45 if small else 0.55, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(img, txt, (x0, y0), cv2.FONT_HERSHEY_SIMPLEX, 0.45 if small else 0.55, c, 1, cv2.LINE_AA)
    return img


def main(args=None):
    rclpy.init(args=args)
    try:
        n = YoloDetector()
    except SystemExit:
        rclpy.try_shutdown()
        return 1
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    main()
