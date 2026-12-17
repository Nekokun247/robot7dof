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

Thông số trong config/depth_filter.yaml (đổi được lúc chạy bằng ros2 param set). Cứ 10 s node in thời gian
xử lý trung bình của từng bước.
"""
import threading
import time

import cv2
import numpy as np
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from .preprocess import BandedDepthFilter, DepthFilterParams, DepthRegistrarFast, load_depth_bias

# Chỉ giữ khung mới nhất: nếu xử lý chậm hơn camera thì bỏ khung cũ thay vì xếp hàng (tránh trễ dồn tới 300 ms)
LATEST_ONLY = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
from .preprocess import decimate_mean, decimate_min
from .ros_utils import array_to_msg, camera_info_KD, depth16_view, fixed_camera_info, scale_camera_info


class DepthFilterNode(Node):
    def __init__(self):
        super().__init__("depth_filter")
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
        self.filt = BandedDepthFilter(self._params(), int(self.get_parameter("threads").value))
        self.add_on_set_parameters_callback(self._on_set)
        self.register = bool(self.get_parameter("register").value)
        self.pub = self.create_publisher(Image, self.get_parameter("output").value, qos_profile_sensor_data)
        self.pub_info = self.create_publisher(CameraInfo, self.get_parameter("output_info").value,
                                              qos_profile_sensor_data)
        self.depth_info = self.color_info = None
        self.reg = None
        self.warned = False
        self.create_subscription(Image, self.get_parameter("input").value, self.on_depth, LATEST_ONLY)
        self.create_subscription(CameraInfo, self.get_parameter("input_info").value, self.on_depth_info,
                                 qos_profile_sensor_data)
        self.create_subscription(CameraInfo, self.get_parameter("color_info").value, self.on_color_info,
                                 qos_profile_sensor_data)
        if self.register:
            import tf2_ros
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
            self.pub_aligned = self.create_publisher(Image, self.get_parameter("aligned_output").value,
                                                     qos_profile_sensor_data)
        self.times = {"căn ảnh": [], "lọc": [], "tổng": []}
        self.n_in = 0
        # hai bước chạy song song: luồng nhận khung căn ảnh, luồng phụ lọc + phát (numpy/OpenCV nhả GIL)
        self.slot = None
        self.cv = threading.Condition()
        self.running = True
        self.worker = threading.Thread(target=self.filter_loop, daemon=True)
        self.worker.start()
        self.create_timer(10.0, self.report)
        self.get_logger().info(f"lọc độ sâu ({'căn bằng phần mềm' if self.register else 'ảnh đã căn sẵn'}"
                               + (f", giảm mẫu {self.k} lần" if self.k > 1 else "") + "): "
                               f"{self.filt.p}")

    def _params(self):
        p = DepthFilterParams()
        for k in p.__dict__:
            setattr(p, k, type(getattr(p, k))(self.get_parameter(k).value))
        return p

    def _on_set(self, params):
        names = set(DepthFilterParams().__dict__)
        for prm in params:
            if prm.name == "median_ksize" and prm.value not in (3, 5):
                return SetParametersResult(successful=False, reason="median_ksize chỉ nhận 3 hoặc 5")
            if prm.name in names:
                cur = getattr(self.filt.p, prm.name)
                setattr(self.filt.p, prm.name, type(cur)(prm.value))
        self.filt.sync_params()
        return SetParametersResult(successful=True)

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
            if self.get_parameter("depth_bias").value:
                b = load_depth_bias(size_d_full, Kd_full, self.get_parameter("depth_bias_file").value)
                if b is not None:
                    reg.set_bias(decimate_mean(b[0], self.k) / 1000.0)    # 1/m -> 1/mm, co theo giảm mẫu
                    self.get_logger().info(f"hiệu chỉnh độ sâu theo vị trí: {b[1]}")
                else:
                    self.get_logger().info("chưa có bản đồ hiệu chỉnh độ sâu theo vị trí (depth_flatfield)")
            return reg
        except ValueError as e:
            self.get_logger().error(f"không căn được ảnh độ sâu: {e}. Kiểm tra /camera/depth/camera_info")
            self.register_failed = True
            return None

    # ------------------------------------------------------------------ xử lý
    def on_depth(self, msg):
        t0 = time.perf_counter()
        d = depth16_view(msg)
        if self.k > 1:
            d = decimate_min(d, self.k)
        header = msg.header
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
            d = self.reg.apply(d)
            header.frame_id = self.color_info.header.frame_id
            self.times["căn ảnh"].append((time.perf_counter() - t0) * 1000)
            self.n_in += 1
            if self.n_in in (5, 300):
                fill = 100.0 * np.count_nonzero(d) / d.size
                (self.get_logger().info if fill > 30 else self.get_logger().error)(
                    f"ảnh độ sâu sau khi căn: {fill:.1f} % điểm có độ sâu"
                    + ("" if fill > 30 else " (quá ít: thông số nội hoặc TF giữa hai camera sai?)"))
            if self.pub_aligned.get_subscription_count():
                self.pub_aligned.publish(array_to_msg(d, "16UC1", header))
        elif (not self.warned and self.color_info is not None
              and (msg.width // self.k, msg.height // self.k) != (self.color_info_fixed.width,
                                                                   self.color_info_fixed.height)):
            self.get_logger().warning(
                f"ảnh độ sâu {msg.width}x{msg.height} khác ảnh màu {self.color_info.width}x"
                f"{self.color_info.height}: driver chưa căn ảnh. Chạy camera.launch.py align:=sw để căn bằng phần mềm")
            self.warned = True
        with self.cv:                                   # giao cho luồng lọc; khung cũ chưa xử lý thì bỏ
            self.slot = (d, header, t0)
            self.cv.notify()

    def filter_loop(self):
        while self.running:
            with self.cv:
                while self.slot is None and self.running:
                    self.cv.wait(0.5)
                if not self.running:
                    return
                d, header, t0 = self.slot
                self.slot = None
            t1 = time.perf_counter()
            out = self.filt.apply_mm(d)
            t2 = time.perf_counter()
            self.pub.publish(array_to_msg(out, "16UC1", header))
            self.times["lọc"].append((t2 - t1) * 1000)
            self.times["tổng"].append((time.perf_counter() - t0) * 1000)

    def report(self):
        tot = list(self.times["tổng"])
        if tot:
            st = self.filt.last_stats
            parts = ", ".join(f"{k} {np.mean(v):.1f}" for k, v in self.times.items() if v)
            self.get_logger().info(f"{len(tot)} khung ra / 10 s; ms TB: {parts}; lớn nhất {max(tot):.1f} ms; "
                                   f"khung cuối: bỏ {st.get('flying', 0)} điểm bay, lấp {st.get('filled', 0)} điểm")
        for v in self.times.values():
            v.clear()


def main(args=None):
    rclpy.init(args=args)
    n = DepthFilterNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.running = False
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
