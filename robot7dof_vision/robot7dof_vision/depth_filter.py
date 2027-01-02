"""Node lọc ảnh độ sâu: /camera/depth/image_raw -> /camera/depth_filtered/image_raw (16UC1, mm).

    ros2 run robot7dof_vision depth_filter --ros-args --params-file <config/depth_filter.yaml>

Chuỗi xử lý (lõi uint16 + OpenCV, đủ nhanh cho 1280x720 ở 30 fps):
  [căn theo ảnh màu bằng phần mềm, nếu register:=true] -> hiệu chỉnh inv_offset + ngưỡng (một bảng tra)
  -> bỏ điểm bay -> trung vị -> lấp lỗ nhỏ -> lọc theo thời gian.

register:=true dùng khi driver không tự căn ảnh độ sâu theo ảnh màu ở độ phân giải đang chạy
(camera.launch.py align:=sw). Khi đó node cần camera_info của cả hai camera và TF giữa hai hệ quang học
(driver Orbbec tự phát). Ảnh ra nằm trong hệ ảnh màu, cùng kích thước ảnh màu; camera_info ra là của ảnh màu.
Ảnh đã căn nhưng chưa lọc được phát ở `aligned_output` để so sánh.
decimate:=k (>1): giảm mẫu ảnh độ sâu gốc k lần NGAY KHI NHẬN (mỗi khối k×k lấy điểm gần nhất, bảo thủ cho vật cản), rồi
căn + lọc ở độ phân giải thấp; camera_info ra cũng co k lần. Dùng cho LÀN NHANH của phát hiện vật cản (camera.launch.py
chạy node thứ hai depth_filter_fast -> /camera/depth_fast/...): HD 1280x800 lọc 37 ms/khung, k = 2 còn ~9.6 ms, k = 4
~2.4 ms (đo 17/12) -> vật cản theo kịp 30 khung/s trong khi luồng HD vẫn phục vụ YOLO / đo vật gắp.

TỰ BÙ TRÔI (auto_offset, v0.3.1): độ sâu của camera trôi theo nhiệt độ / mỗi lần khởi động dù camera không xê dịch. Node đo
lại mặt ván mỗi giây, so với mặt phẳng z = board_z_mm của world qua TF (hiệu chuẩn Phần B) và cộng phần trôi vào inv_offset.
Chưa có TF world hoặc không thấy đủ mặt ván thì dùng inv_offset như trước. Trạng thái: ~/status (JSON, 1 Hz):
{"inv_offset" đang dùng, "drift" so với tham số, "drift_mm" tại mặt ván, "share" phần ván thấy được, "ok"}.
TIẾT KIỆM CPU: skip_idle = không ai nhận ảnh ra thì chỉ xử lý 1 khung/giây (để theo dõi trôi); max_hz = trần tần số.

Thông số trong config/depth_filter.yaml (đổi được lúc chạy bằng ros2 param set). Cứ 10 s node in thời gian
xử lý trung bình của từng bước.
"""
import copy
import json
import math
import threading
import time

import cv2
import numpy as np

from . import scheduler_probe
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from .board_ref import OffsetEstimator, board_reference, offset_to_mm
from .preprocess import BandedDepthFilter, DepthFilterParams, DepthRegistrarFast, load_depth_bias

# Chỉ giữ khung mới nhất: nếu xử lý chậm hơn camera thì bỏ khung cũ thay vì xếp hàng (tránh trễ dồn tới 300 ms)
LATEST_ONLY = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
from .preprocess import decimate_mean, decimate_min
from .ros_utils import array_to_msg, camera_info_KD, depth16_view, fixed_camera_info, scale_camera_info


from .perf_probe import PerfProbe
from .frame_schedule import CaptureRateGate, LatestSlot
from .capture_guard import CaptureGuard


class DepthFilterNode(Node):
    def __init__(self, node_name="depth_filter", *, shared_input=False, cli_args=None,
                 parameter_overrides=None, namespace=None):
        super().__init__(node_name, cli_args=cli_args, namespace=namespace,
                         parameter_overrides=parameter_overrides,
                         use_global_arguments=not shared_input)
        self.shared_input = shared_input
        self.budget = None
        self.project_native = None
        # Số luồng OpenCV của node này (song song đã do `threads` dải đảm nhận, mỗi dải chỉ cần 1 luồng OpenCV). Mặc định OpenCV dùng mọi nhân ở MỖI node, các node cùng giành
        # 12 nhân làm từng bước chậm đi 3–4 lần khi chạy chung (log 16/12). 0 = để OpenCV tự chọn.
        self.declare_parameter("cv_threads", 1)
        if int(self.get_parameter("cv_threads").value) > 0:
            cv2.setNumThreads(int(self.get_parameter("cv_threads").value))
        self.declare_parameter("input", "/camera/depth/image_raw")
        self.declare_parameter("input_info", "/camera/depth/camera_info")
        self.declare_parameter("output", "/camera/depth_filtered/image_raw")
        self.declare_parameter("output_info", "/camera/depth_filtered/camera_info")
        self.declare_parameter("register", False)
        self.declare_parameter("decimate", 1)              # > 1: làn nhanh cho vật cản (xem đầu file)
        self.k = max(1, int(self.get_parameter("decimate").value))
        self.declare_parameter("color_info", "/camera/color/camera_info")
        self.declare_parameter("aligned_output", "/camera/depth_aligned/image_raw")
        self.declare_parameter("threads", 4)              # số dải xử lý song song (lọc và căn ảnh)
        self.declare_parameter("depth_bias", True)        # dùng bản đồ hiệu chỉnh độ sâu theo vị trí nếu có file
        self.declare_parameter("depth_bias_file", "")     # trống = ~/.ros/robot7dof_vision/depth_bias_<w>x<h>.yaml
        for k, v in DepthFilterParams().__dict__.items():
            self.declare_parameter(k, v)
        self.declare_parameter("auto_offset", True)
        self.declare_parameter("auto_offset_period_s", 1.0)
        self.declare_parameter("auto_offset_max", 0.04)          # 1/m, tối đa so với inv_offset (~20 mm ở 0.7 m)
        self.declare_parameter("world_frame", "world")
        self.declare_parameter("board_rect_mm", [0.0, 0.0, 600.0, 500.0])   # mặt ván trong world: x0 y0 x1 y1
        self.declare_parameter("board_z_mm", 0.0)
        self.declare_parameter("board_exclude_mm", [70.0, 250.0, 120.0])    # các hình tròn x y r bỏ qua (đế robot)
        self.declare_parameter("skip_idle", True)
        self.declare_parameter("input_max_age_s", 0.0)  # startup, live launch overrides
        self.declare_parameter("output_max_age_s", 0.0)
        self.declare_parameter("filter_reserve_s", 0.0)  # startup, minimum compute budget left
        self.declare_parameter("max_hz", 0.0)                    # 0 = theo camera
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        self.guard = CaptureGuard(g("input_max_age_s"), g("output_max_age_s"))
        self.filter_reserve_s = float(g("filter_reserve_s"))
        if not math.isfinite(self.filter_reserve_s) or self.filter_reserve_s < 0:
            raise ValueError("filter_reserve_s must be finite and nonnegative")
        self.auto_offset = bool(g("auto_offset"))
        self.skip_idle, self.max_hz = bool(g("skip_idle")), float(g("max_hz"))
        self.base_offset = float(g("inv_offset"))
        self.drift = None                # OffsetEstimator khi đã có TF world và ảnh
        self._t_drift = self._t_drift_try = 0.0
        self._drift_warned = False
        self._t_idle = 0.0
        self._rate_gate = CaptureRateGate()
        self._filt_lock = threading.RLock()
        self._t_last_out = 0.0
        self._last_filtered_stamp = None
        self.filt = BandedDepthFilter(self._params(), int(self.get_parameter("threads").value))
        self.add_on_set_parameters_callback(self._on_set)
        self.register = bool(self.get_parameter("register").value)
        self.pub = self.create_publisher(Image, self.get_parameter("output").value, LATEST_ONLY)
        self.pub_info = self.create_publisher(CameraInfo, self.get_parameter("output_info").value,
                                              qos_profile_sensor_data)
        self.depth_info = self.color_info = None
        self.reg = None
        self.warned = False
        if not self.shared_input:
            self.create_subscription(Image, self.get_parameter("input").value, self.on_depth, LATEST_ONLY)
        self.create_subscription(CameraInfo, self.get_parameter("input_info").value, self.on_depth_info,
                                 qos_profile_sensor_data)
        self.create_subscription(CameraInfo, self.get_parameter("color_info").value, self.on_color_info,
                                 qos_profile_sensor_data)
        self.pub_status = self.create_publisher(String, "~/status", 5)
        self.pub_aligned = None
        if self.register or self.auto_offset:
            import tf2_ros
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        if self.register:
            self.pub_aligned = self.create_publisher(Image, self.get_parameter("aligned_output").value,
                                                     LATEST_ONLY)
        self.times = {"căn ảnh": [], "lọc": [], "tổng": []}
        self.n_in = 0
        self.perf = PerfProbe(self)
        self.perf.enable_ingress(self.get_parameter("input").value, self.guard)
        self.perf.metadata.update(input_max_age_s=self.guard.input_limit_s,
                                  output_max_age_s=self.guard.output_limit_s,
                                  bands=self.filt.bands, decimate=self.k, register=self.register,
                                  filter_reserve_s=self.filter_reserve_s, image_history_depth=1, shared_raw_ingress=self.shared_input)
        # hai bước chạy song song: luồng nhận khung căn ảnh, luồng phụ lọc + phát (numpy/OpenCV nhả GIL)
        self.slot = None
        self.cv = threading.Condition()
        self.running = True
        self.worker = threading.Thread(target=self.filter_loop, daemon=True)
        self.worker.start()
        if self.shared_input:
            self._raw_slot = LatestSlot()
            # Uses this node's default mutually exclusive callback group:
            # registration, CameraInfo, parameter updates stay serialized.
            self._raw_guard = self.create_guard_condition(self._drain_shared_input)
        self.create_timer(10.0, self.report)
        self.get_logger().info(f"lọc độ sâu ({'căn bằng phần mềm' if self.register else 'ảnh đã căn sẵn'}"
                               + (f", giảm mẫu {self.k} lần" if self.k > 1 else "") + "): "
                               f"{self.filt.p}")

    def _params(self):
        p = DepthFilterParams()
        for k in p.__dict__:
            setattr(p, k, type(getattr(p, k))(self.get_parameter(k).value))
        if bool(self.get_parameter("register").value):
            p.inv_offset = 0.0           # đã bù ngay trong phép chiếu (DepthRegistrarFast.set_offset)
        return p

    def _on_set(self, params):
        with self._filt_lock:
            return self._set_filter_params(params)

    def _set_filter_params(self, params):
        names = set(DepthFilterParams().__dict__)
        for prm in params:
            if prm.name == "median_ksize" and prm.value not in (3, 5):
                return SetParametersResult(successful=False, reason="median_ksize chỉ nhận 3 hoặc 5")
            if prm.name == "inv_offset":
                self.base_offset = float(prm.value)
                self.drift = None                      # đo lại từ đầu với mốc mới
            elif prm.name in names:
                cur = getattr(self.filt.p, prm.name)
                setattr(self.filt.p, prm.name, type(cur)(prm.value))
            elif prm.name == "auto_offset":
                if bool(prm.value) and not hasattr(self, "tf_buffer"):
                    return SetParametersResult(successful=False, reason="bật auto_offset lúc khởi động node (cần TF)")
                self.auto_offset, self.drift = bool(prm.value), None
            elif prm.name == "skip_idle":
                self.skip_idle = bool(prm.value)
            elif prm.name == "max_hz":
                self.max_hz = float(prm.value)
        self._apply_offset()
        self.filt.sync_params()
        return SetParametersResult(successful=True)

    # ------------------------------------------------------------------ bù lệch độ sâu
    def total_offset(self):
        """inv_offset đang dùng = tham số + phần trôi đo được."""
        d = self.drift
        return d.value if (self.auto_offset and d is not None and d.value is not None) else self.base_offset

    def _apply_offset(self):
        o = self.total_offset()
        if self.register:
            if self.reg is not None and abs(o - self.reg.offset) > 2e-4:       # < 0.1 mm: khỏi dựng lại bảng
                self.reg.set_offset(o)
        else:
            with self._filt_lock:
                if abs(o - self.filt.p.inv_offset) > 2e-4:
                    self.filt.p.inv_offset = o

    def _drift_ready(self, shape):
        """Dựng chuẩn mặt ván khi có TF world <- ảnh màu và camera_info. Thử lại mỗi 1 s."""
        if self.drift is not None and self.drift.ref.shape == shape:
            return True
        now = time.monotonic()
        if now - self._t_drift_try < 1.0 or self.color_info is None:
            return False
        self._t_drift_try = now
        from rclpy.time import Time
        from .geometry import tf_msg_to_T
        frame = self.color_info.header.frame_id or "camera_color_optical_frame"
        world = str(self.get_parameter("world_frame").value).lstrip("/")
        try:
            T = tf_msg_to_T(self.tf_buffer.lookup_transform(world, frame, Time()).transform)
        except Exception:  # noqa: BLE001 - chưa hiệu chuẩn hoặc TF chưa tới
            if not self._drift_warned:
                self._drift_warned = True
                self.get_logger().info(f"chưa có TF {world} <- {frame}: chưa tự bù trôi, dùng inv_offset = {self.base_offset:.4f}")
            return False
        info = self.color_info_fixed
        if (info.height, info.width) != shape:
            return False
        K, D = camera_info_KD(info)
        ex = [float(v) for v in self.get_parameter("board_exclude_mm").value]
        ref = board_reference(shape, K, D, T, [float(v) for v in self.get_parameter("board_rect_mm").value],
                              float(self.get_parameter("board_z_mm").value),
                              exclude_mm=[tuple(ex[i:i + 3]) for i in range(0, len(ex) - 2, 3)])
        if ref is None:
            if not self._drift_warned:
                self._drift_warned = True
                self.get_logger().warning("mặt ván (board_rect_mm) nằm ngoài khung hình: không tự bù trôi. Kiểm tra camera_world.yaml")
            return False
        self._z_board = float(np.median(1000.0 / ref.inv_ref))
        self.drift = OffsetEstimator(ref, max_abs=float(self.get_parameter("auto_offset_max").value))
        self.get_logger().info(f"tự bù trôi: mặt ván theo hiệu chuẩn cách camera {self._z_board:.1f} mm, {ref.n} điểm chuẩn")
        return True

    def _track_drift(self, d, applied):
        """d: ảnh cùng hệ ảnh màu, applied: phần bù đã có trong d. Đo tối đa mỗi auto_offset_period_s."""
        now = time.monotonic()
        if not self.auto_offset or not self._drift_ready(d.shape):
            return
        if self.drift.value is not None and now - self._t_drift < float(self.get_parameter("auto_offset_period_s").value):
            return
        self._t_drift = now
        first = self.drift.value is None
        # ngoài khoảng cho phép so với THAM SỐ (không phải so với giá trị đang dùng) thì coi là sai cảnh / sai hiệu chuẩn
        v = self.drift.update(d, applied)
        if v is not None and abs(v - self.base_offset) > self.drift.max_abs:
            self.drift.value = float(np.clip(v, self.base_offset - self.drift.max_abs, self.base_offset + self.drift.max_abs))
        self._apply_offset()
        if first and self.drift.value is not None:
            self.get_logger().info(f"độ trôi đo được {self.drift.value - self.base_offset:+.4f} 1/m "
                                   f"({self._drift_mm():+.1f} mm tại mặt ván) -> inv_offset = {self.drift.value:.4f}")
        if self.drift.n_bad == 10:
            self.get_logger().warning("10 lần liền không đo được mặt ván (bị che hoặc lệch quá xa): giữ mức bù hiện tại")
        self.pub_status.publish(String(data=json.dumps({
            "inv_offset": round(self.total_offset(), 5), "drift": round(self.total_offset() - self.base_offset, 5),
            "drift_mm": round(self._drift_mm(), 2), "share": round(self.drift.share, 3),
            "ok": self.drift.value is not None and self.drift.n_bad == 0})))

    def _drift_mm(self):
        """Nếu chỉ dùng tham số inv_offset thì mặt ván bị đo xa (+) / gần (−) hơn thật bao nhiêu mm."""
        return -offset_to_mm(self.total_offset() - self.base_offset, self._z_board)

    # ------------------------------------------------------------------ camera_info
    def on_depth_info(self, msg):
        self.depth_info = msg
        if not self.register:
            self.pub_info.publish(scale_camera_info(msg, self.k))

    def on_color_info(self, msg):
        if self.color_info is None or (msg.width, msg.height) != (self.color_info.width, self.color_info.height):
            self.color_info_fixed = scale_camera_info(fixed_camera_info(msg), self.k)   # K toàn 0 ở 1280x720 -> file
        self.color_info = msg
        if self.register:
            info = self.color_info_fixed
            info.header = msg.header
            self.pub_info.publish(info)

    def build_registrar(self):
        if self.depth_info is None or self.color_info is None:
            return None
        from rclpy.time import Time
        from .geometry import tf_msg_to_T
        src = self.depth_info.header.frame_id or "camera_depth_optical_frame"
        dst = self.color_info.header.frame_id or "camera_color_optical_frame"
        try:
            tf = self.tf_buffer.lookup_transform(dst, src, Time())
        except Exception:  # noqa: BLE001 - TF chưa tới
            return None
        T = tf_msg_to_T(tf.transform)
        Kd_full, Dd = camera_info_KD(self.depth_info)
        size_d_full = (self.depth_info.width, self.depth_info.height)
        Kd, _ = camera_info_KD(scale_camera_info(self.depth_info, self.k))
        Kc, Dc = camera_info_KD(self.color_info_fixed)
        size_d = (self.depth_info.width // self.k, self.depth_info.height // self.k)
        size_c = (self.color_info_fixed.width, self.color_info_fixed.height)
        self.get_logger().info(
            f"căn độ sâu {size_d[0]}x{size_d[1]} [{src}] -> {size_c[0]}x{size_c[1]} [{dst}]; "
            f"t = {np.round(T[:3, 3] * 1000, 1).tolist()} mm; "
            f"độ sâu fx fy cx cy = {np.round([Kd[0, 0], Kd[1, 1], Kd[0, 2], Kd[1, 2]], 1).tolist()}, "
            f"D = {np.round(Dd, 4).tolist()}; màu fx fy cx cy = "
            f"{np.round([Kc[0, 0], Kc[1, 1], Kc[0, 2], Kc[1, 2]], 1).tolist()}")
        try:
            reg = DepthRegistrarFast(Kd, Dd, size_d, Kc, Dc, size_c, T[:3, :3], T[:3, 3] * 1000.0,
                                     bands=int(self.get_parameter("threads").value))
            reg.project_native = self.project_native
            if self.get_parameter("depth_bias").value:
                b = load_depth_bias(size_d_full, Kd_full, self.get_parameter("depth_bias_file").value)
                if b is not None:
                    reg.set_bias(decimate_mean(b[0], self.k) / 1000.0)    # 1/m -> 1/mm, co theo giảm mẫu
                    self.get_logger().info(f"hiệu chỉnh độ sâu theo vị trí: {b[1]}")
                else:
                    self.get_logger().info("chưa có bản đồ hiệu chỉnh độ sâu theo vị trí (depth_flatfield)")
            reg.set_offset(self.total_offset())
            return reg
        except ValueError as e:
            self.get_logger().error(f"không căn được ảnh độ sâu: {e}. Kiểm tra /camera/depth/camera_info")
            self.register_failed = True
            return None

    # ------------------------------------------------------------------ xử lý
    def submit_shared_input(self, msg):
        """Ingress callback holds only a reference, never copies image bytes."""
        if self._raw_slot.put(msg):
            self.perf.count("raw_slot_overwrite")
            if self.k > 1 and self.budget is not None and self.budget.rapid:
                self.budget.stalled()
        self._raw_guard.trigger()

    def _drain_shared_input(self):
        msg = self._raw_slot.get(timeout=0)
        if msg is not None:
            self.on_depth(msg)
        # A new raw frame may have arrived while registration ran; re-arm
        # rather than relying on two guard triggers being queued separately.
        if self._raw_slot.pending():
            self._raw_guard.trigger()

    def stop(self):
        if self.shared_input:
            self._raw_slot.close()
        with self.cv:
            self.running = False
            self.cv.notify_all()
        self.worker.join()

    def _decision(self, header, reason, **metrics):
        self.perf.count(reason)
        if self.budget is not None and self.budget.unified:
            self.perf.decision(header, reason, pressure_level=self.budget.pressure(time.monotonic()), **metrics)

    def _accept_capture(self, header, *, output=False, reserve_s=0.0):
        stamp = header.stamp.sec + header.stamp.nanosec * 1e-9
        return self.guard.accepts(stamp, self.get_clock().now().nanoseconds * 1e-9, output=output, reserve_s=reserve_s)

    def on_depth(self, msg):
        self.perf.count("input")
        try:
            self._on_depth(msg)
        except Exception as e:
            self.perf.count("error")
            self.get_logger().error(f"bỏ khung độ sâu lỗi: {e!r}", throttle_duration_sec=5.0)

    def _on_depth(self, msg):
        accepted = self.perf.admit(self.guard, msg.header)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.budget is not None and self.k > 1:
            before, after = self.budget.observe(time.monotonic(), stamp, accepted,
                                                self.get_clock().now().nanoseconds * 1e-9 - stamp)
            if self.budget.windowed:
                self.perf.metadata.update(self.budget.window, hd_budget_level=after)
            if before != after:
                self.perf.count("budget_reduce" if after > before else "budget_restore")
                self.perf.metadata["hd_budget_level"] = after
        if not accepted:
            self._decision(msg.header, "stale_input_skip")
            return
        t0 = time.perf_counter()
        now = time.monotonic()
        rate = self.max_hz
        if self.budget is not None and self.k == 1:
            rate = self.budget.rate(rate, now)
            self.perf.metadata["effective_hd_hz"] = rate
        unified_hd = self.k == 1 and self.budget is not None and self.budget.unified
        # Only the cadence gate can defer an eligible HD frame in v0.4.17.
        # Bound admission, not output: a stalled worker/expired capture still cannot publish.
        reason = self._rate_gate.check(stamp, now, rate, max_wait_s=.25,
                                       defer=self.budget.hd_stall(now)) if unified_hd else self._rate_gate.check(stamp, now, rate)
        if unified_hd and self._rate_gate.forced:
            self.perf.count("hd_cadence_recovery")
        if reason:
            self.perf.count(reason)
            if unified_hd and (reason != "rate_skip" or (rate <= 8. and
                    now - getattr(self, "_last_hd_skip_trace", -float("inf")) >= .1)):
                self._last_hd_skip_trace = now
                self.perf.decision(msg.header, reason, hd_admitted_hz=rate,
                                   pressure_level=self.budget.pressure(now))
            return
        if self.k == 1 and self.budget is not None and self.budget.defer_hd_registration(now):
            self.perf.count("hd_pre_register_yield")
            return
        busy = self.pub.get_subscription_count() > 0 or (
            self.pub_aligned is not None and self.pub_aligned.get_subscription_count() > 0)
        idle = self.skip_idle and not busy
        if idle:
            self.perf.count("idle")
            if not self.auto_offset or now - self._t_idle < 1.0:
                return
            self._t_idle = now
        if str(msg.encoding).lower() not in ("16uc1", "mono16"):
            raise ValueError(f"unsupported depth encoding: {msg.encoding}")
        if msg.width <= 0 or msg.height <= 0 or msg.step < 2 * msg.width or msg.step % 2:
            raise ValueError("invalid depth image shape/stride")
        probe = scheduler_probe.start(self.budget is not None and self.budget.early and self.perf.enabled())
        trace_age = self.budget is not None and self.budget.unified and bool(probe)
        input_age_ms = (self.get_clock().now().nanoseconds * 1e-9 - stamp)*1000 if trace_age else None
        d = depth16_view(msg)
        if (self.k == 2 and getattr(self, "min2", None) is not None
                and d.flags.c_contiguous and d.flags.aligned and d.dtype == np.uint16):
            h, w = d.shape
            d = np.frombuffer(self.min2(d, h, w), np.uint16).reshape(h//2, w//2)
        elif self.k > 1:
            d = decimate_min(d, self.k)
        # The shared ingress passes the same immutable ROS image to both lanes.
        # Only copy header since registration sets its frame_id.
        header = copy.deepcopy(msg.header)
        if self.register:
            if getattr(self, "register_failed", False):
                return
            if self.reg is None:
                self.reg = self.build_registrar()
                if self.reg is None:
                    return
            if (d.shape[1], d.shape[0]) != self.reg.size_d:
                self.get_logger().error(f"ảnh độ sâu {d.shape[1]}x{d.shape[0]} khác camera_info "
                                        f"{self.reg.size_d}: tạo lại phép căn")
                self.reg = None
                return
            applied = self.reg.offset
            d = self.reg.apply(d)
            if not self._accept_capture(header, output=True):
                if self.budget is not None and self.budget.dynamic and self.k > 1:
                    self.budget.overrun()
                self._decision(header, "stale_register_skip")
                return
            self._track_drift(d, applied)
            header.frame_id = self.color_info.header.frame_id
            self.times["căn ảnh"].append((time.perf_counter() - t0) * 1000)
            self.n_in += 1
            if self.n_in in (5, 300):
                fill = 100.0 * np.count_nonzero(d) / d.size
                (self.get_logger().info if fill > 30 else self.get_logger().error)(
                    f"ảnh độ sâu sau khi căn: {fill:.1f} % điểm có độ sâu"
                    + ("" if fill > 30 else " (quá ít: thông số nội hoặc TF giữa hai camera sai?)"))
            if self.pub_aligned.get_subscription_count():
                aligned_msg = array_to_msg(d, "16UC1", header)
                if self._accept_capture(header, output=True):
                    self.pub_aligned.publish(aligned_msg)
        else:
            if self.color_info is not None and d.shape == (self.color_info_fixed.height, self.color_info_fixed.width):
                self._track_drift(d, 0.0)              # driver đã căn sẵn: d là độ sâu gốc, phần bù nằm trong bảng tra của bộ lọc
        if idle:
            return
        if (not self.register and not self.warned and self.color_info is not None
              and (msg.width // self.k, msg.height // self.k) != (self.color_info_fixed.width,
                                                                   self.color_info_fixed.height)):
            self.get_logger().warning(
                f"ảnh độ sâu {msg.width}x{msg.height} khác ảnh màu {self.color_info.width}x"
                f"{self.color_info.height}: driver chưa căn ảnh. Chạy camera.launch.py align:=sw để căn bằng phần mềm")
            self.warned = True
        if not self._accept_capture(header, output=True):
            if self.budget is not None and self.budget.dynamic and self.k > 1:
                self.budget.overrun()
            self._decision(header, "stale_register_skip")
            return
        if (self.k > 1 and self.budget is not None and self.budget.unified
                and not self._accept_capture(header, output=True, reserve_s=self.filter_reserve_s)):
            self.budget.stalled()
            self._decision(header, "fast_register_budget_skip")
            return
        stage = scheduler_probe.finish(probe, "registration")
        if trace_age and stage:
            stage["registration_input_age_ms"] = input_age_ms
            stage["registration_output_age_ms"] = (self.get_clock().now().nanoseconds * 1e-9-stamp)*1000
        if unified_hd and stage:
            stage["hd_admitted_hz"] = rate
            stage["hd_admission_pressure"] = self.budget.pressure(now)
            stage["hd_cadence_recovery"] = int(self._rate_gate.forced)
        with self.cv:                                   # giao cho luồng lọc; khung cũ chưa xử lý thì bỏ
            if self.slot is not None:
                self.perf.count("slot_overwrite")
                if self.k > 1 and self.budget is not None and self.budget.windowed:
                    self.budget.overwritten()
            self.slot = (d, header, t0, time.perf_counter(), stage)
            self.cv.notify()

    def configure_hd_priority(self, role):
        if self.k == 1 and self.budget is not None and self.budget.dynamic:
            from .depth_budget import lower_hd_priority
            value = lower_hd_priority()
            self.perf.metadata["hd_nice_" + role] = value
            if value is None:
                self.get_logger().warning("Cannot lower HD thread priority")

    def filter_loop(self):
        first = True
        while self.running:
            with self.cv:
                while self.slot is None and self.running:
                    self.cv.wait(0.5)
                if not self.running:
                    return
                d, header, t0, queued, stage = self.slot
                self.slot = None
            try:
                # Lane configuration is complete before the first enqueue.
                if first:
                    self.configure_hd_priority("filter")
                    first = False
                self._filter_frame(d, header, t0, queued, stage)
            except Exception as e:
                self.perf.count("error")
                with self._filt_lock:
                    self.filt.reset()
                if self.budget is not None and self.budget.unified and self.k > 1:
                    self.budget.fast_mode.reset()
                self.get_logger().error(f"lỗi lọc độ sâu: {e!r}", throttle_duration_sec=5.0)

    def _filter_frame(self, d, header, t0, queued, stage):
        t1 = time.perf_counter()
        if self.k > 1 and self.budget is not None and self.budget.queued(t1 - queued):
            self.perf.count("fast_queue_relief")
        if not self._accept_capture(header, output=True):
            if self.k > 1 and self.budget is not None and self.budget.rapid:
                self.budget.stalled()
            if self.budget is not None and self.budget.unified and self.k > 1:
                self.budget.fast_mode.dropped()
            self._decision(header, "stale_filter_queue_skip")
            return
        if not self._accept_capture(header, output=True, reserve_s=self.filter_reserve_s):
            if self.k > 1 and self.budget is not None and self.budget.rapid:
                self.budget.stalled()
            if self.budget is not None and self.budget.unified and self.k > 1:
                self.budget.fast_mode.dropped()
            self._decision(header, "filter_budget_skip")
            return
        trace = bool(stage) and getattr(self.budget, "adaptive", False)
        lock_start = time.perf_counter() if trace else None
        with self._filt_lock:
            if trace:
                stage["filter_lock_wait_ms"] = (time.perf_counter() - lock_start) * 1000
            # Recheck after possible parameter/offset lock contention.
            if not self._accept_capture(header, output=True, reserve_s=self.filter_reserve_s):
                if self.k > 1 and self.budget is not None and self.budget.rapid:
                    self.budget.stalled()
                if self.budget is not None and self.budget.unified and self.k > 1:
                    self.budget.fast_mode.dropped()
                self._decision(header, "filter_budget_skip")
                return
            stamp = header.stamp.sec + header.stamp.nanosec * 1e-9
            if (self.k == 1 and self.budget is not None and self.budget.early
                    and self.budget.yield_hd(time.monotonic(), time.perf_counter() - queued)):
                self.perf.count("hd_yield_fast")
                return
            if stage and self.budget is not None and self.budget.unified:
                stage["filter_start_age_ms"] = (self.get_clock().now().nanoseconds * 1e-9-stamp)*1000
            prev = self._last_filtered_stamp
            if (t1 - self._t_last_out > 0.5 or
                    (prev is not None and (stamp <= prev or stamp - prev > 0.5))):
                self.filt.reset()
                if self.budget is not None and self.budget.unified and self.k > 1:
                    self.budget.fast_mode.reset()
            self._t_last_out = t1
            self._last_filtered_stamp = stamp
            probe = scheduler_probe.start(bool(stage))
            if self.budget is not None and self.budget.protect:
                # Process HD recovery probes on the existing low-priority
                # thread. Preserve band boundaries and temporal history.
                pressure = self.budget.pressure(time.monotonic())
                if stage:
                    stage["admission_pressure"] = pressure
                adaptive = self.k > 1 and getattr(self.budget, "adaptive", False)
                age = self.get_clock().now().nanoseconds * 1e-9 - stamp if adaptive else None
                serial = self.budget.serial_filter(self.k > 1, pressure, self.filt.last_work_ms,
                                                   (time.perf_counter()-queued)*1000, age)
                if serial:
                    self.perf.count("hd_serial_probe" if self.k == 1 else "fast_serial_recovery")
                runqueue = True
                if self.budget.latency:
                    self.band_frame += 1
                    every = self.band_schedstat_every
                    runqueue = bool(every and (self.band_frame - 1) % every == 0)
                trial = self.budget.unified and self.k > 1
                work_started = time.perf_counter() if trial else None
                out = self.filt.apply_mm(d, metrics=stage if stage else None, serial=serial, runqueue=runqueue)
                if trial:
                    self.budget.fast_mode.observe(serial, self.filt.last_work_ms,
                                                 (time.perf_counter()-work_started)*1000)
            else:
                out = self.filt.apply_mm(d)
        t2 = time.perf_counter()
        if not self._accept_capture(header, output=True):
            if self.budget is not None and self.k > 1:
                self.budget.overrun()
            if trace:
                stage.update(scheduler_probe.finish(probe, "filter_worker"))
                stage["filter_ms"] = (t2 - t1) * 1000
            self._decision(header, "stale_filter_output_skip", **(stage if trace else {}))
            if self.budget is not None and self.budget.unified and self.k > 1:
                self.budget.fast_mode.reset()
            with self._filt_lock:
                self.filt.reset()
            return
        outgoing = array_to_msg(out, "16UC1", header, direct=getattr(self.budget, "balanced", False))
        if not self._accept_capture(header, output=True):
            if self.budget is not None and self.k > 1:
                self.budget.overrun()
            if trace:
                stage.update(scheduler_probe.finish(probe, "filter_worker"))
                stage["filter_ms"] = (t2 - t1) * 1000
            self._decision(header, "stale_filter_output_skip", **(stage if trace else {}))
            if self.budget is not None and self.budget.unified and self.k > 1:
                self.budget.fast_mode.reset()
            with self._filt_lock:
                self.filt.reset()
            return
        if self.budget is not None and self.k > 1 and self.get_clock().now().nanoseconds * 1e-9 - stamp > .085:
            self.budget.overrun()
        self.pub.publish(outgoing)
        if self.k > 1 and self.budget is not None and self.budget.windowed:
            self.budget.published(self.get_clock().now().nanoseconds * 1e-9 - stamp, time.monotonic())
        self.times["lọc"].append((t2 - t1) * 1000)
        self.times["tổng"].append((time.perf_counter() - t0) * 1000)
        if stage:
            stage.update(scheduler_probe.finish(probe, "filter_worker"))
            stage["pressure_level"] = self.budget.pressure(time.monotonic())
        self.perf.frame(header, **stage, preprocess_ms=(queued-t0)*1000, queue_ms=(t1-queued)*1000,
                        filter_ms=(t2-t1)*1000, publish_ms=(time.perf_counter()-t2)*1000,
                        total_ms=(time.perf_counter()-t0)*1000)

    def report(self):
        tot = list(self.times["tổng"])
        if tot:
            st = self.filt.last_stats
            parts = ", ".join(f"{k} {np.mean(v):.1f}" for k, v in self.times.items() if v)
            self.get_logger().info(f"{len(tot)} khung ra / 10 s; ms TB: {parts}; lớn nhất {max(tot):.1f} ms; "
                                   f"khung cuối: bỏ {st.get('flying', 0)} điểm bay, lấp {st.get('filled', 0)} điểm"
                                   + (f"; bù trôi {self._drift_mm():+.1f} mm (thấy {100 * self.drift.share:.0f} % ván)"
                                      if self.auto_offset and self.drift is not None and self.drift.value is not None else ""))
        for v in self.times.values():
            v.clear()


def main(args=None):
    rclpy.init(args=args)
    n = DepthFilterNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.stop()
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
