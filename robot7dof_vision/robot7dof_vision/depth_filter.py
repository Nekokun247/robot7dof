"""Node lọc ảnh độ sâu: /camera/depth/image_raw -> /camera/depth_filtered/image_raw (16UC1, mm).

    ros2 run robot7dof_vision depth_filter --ros-args --params-file <config/depth_filter.yaml>

Chuỗi xử lý (lõi uint16 + OpenCV, đủ nhanh cho 1280x720 ở 30 fps):
  [căn theo ảnh màu bằng phần mềm, nếu register:=true] -> hiệu chỉnh inv_offset + ngưỡng (một bảng tra)
  -> bỏ điểm bay -> trung vị -> lấp lỗ nhỏ -> lọc theo thời gian.

register:=true dùng khi driver không tự căn ảnh độ sâu theo ảnh màu ở độ phân giải đang chạy
(camera.launch.py align:=sw). Khi đó node cần camera_info của cả hai camera và TF giữa hai hệ quang học
(driver Orbbec tự phát). Ảnh ra nằm trong hệ ảnh màu, cùng kích thước ảnh màu; camera_info ra là của ảnh màu.
Ảnh đã căn nhưng chưa lọc được phát ở `aligned_output` để so sánh.

Thông số trong config/depth_filter.yaml (đổi được lúc chạy bằng ros2 param set). Cứ 10 s node in thời gian
xử lý trung bình của từng bước.
"""
import time

import numpy as np
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from .preprocess import DepthFilter, DepthFilterParams, DepthRegistrar
from .ros_utils import array_to_msg, camera_info_KD, depth16_view


class DepthFilterNode(Node):
    def __init__(self):
        super().__init__("depth_filter")
        self.declare_parameter("input", "/camera/depth/image_raw")
        self.declare_parameter("input_info", "/camera/depth/camera_info")
        self.declare_parameter("output", "/camera/depth_filtered/image_raw")
        self.declare_parameter("output_info", "/camera/depth_filtered/camera_info")
        self.declare_parameter("register", False)
        self.declare_parameter("color_info", "/camera/color/camera_info")
        self.declare_parameter("aligned_output", "/camera/depth_aligned/image_raw")
        for k, v in DepthFilterParams().__dict__.items():
            self.declare_parameter(k, v)
        self.filt = DepthFilter(self._params())
        self.add_on_set_parameters_callback(self._on_set)
        self.register = bool(self.get_parameter("register").value)
        self.pub = self.create_publisher(Image, self.get_parameter("output").value, qos_profile_sensor_data)
        self.pub_info = self.create_publisher(CameraInfo, self.get_parameter("output_info").value,
                                              qos_profile_sensor_data)
        self.depth_info = self.color_info = None
        self.reg = None
        self.warned = False
        self.create_subscription(Image, self.get_parameter("input").value, self.on_depth, qos_profile_sensor_data)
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
        self.create_timer(10.0, self.report)
        self.get_logger().info(f"lọc độ sâu ({'căn bằng phần mềm' if self.register else 'ảnh đã căn sẵn'}): "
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
            self.pub_info.publish(msg)

    def on_color_info(self, msg):
        self.color_info = msg
        if self.register:
            self.pub_info.publish(msg)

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
        Kd, Dd = camera_info_KD(self.depth_info)
        Kc, Dc = camera_info_KD(self.color_info)
        reg = DepthRegistrar(Kd, Dd, (self.depth_info.width, self.depth_info.height),
                             Kc, Dc, (self.color_info.width, self.color_info.height), T[:3, :3], T[:3, 3] * 1000.0)
        self.get_logger().info(f"căn độ sâu {self.depth_info.width}x{self.depth_info.height} [{src}] -> "
                               f"{self.color_info.width}x{self.color_info.height} [{dst}], "
                               f"t = {np.round(T[:3, 3] * 1000, 1)} mm")
        return reg

    # ------------------------------------------------------------------ xử lý
    def on_depth(self, msg):
        t0 = time.perf_counter()
        d = depth16_view(msg)
        header = msg.header
        if self.register:
            if self.reg is None:
                self.reg = self.build_registrar()
                if self.reg is None:
                    return
            d = self.reg.apply(d)
            header.frame_id = self.color_info.header.frame_id
            self.times["căn ảnh"].append((time.perf_counter() - t0) * 1000)
            if self.pub_aligned.get_subscription_count():
                self.pub_aligned.publish(array_to_msg(d, "16UC1", header))
        elif (not self.warned and self.color_info is not None
              and (msg.width, msg.height) != (self.color_info.width, self.color_info.height)):
            self.get_logger().warning(
                f"ảnh độ sâu {msg.width}x{msg.height} khác ảnh màu {self.color_info.width}x"
                f"{self.color_info.height}: driver chưa căn ảnh. Chạy camera.launch.py align:=sw để căn bằng phần mềm")
            self.warned = True
        t1 = time.perf_counter()
        out = self.filt.apply_mm(d)
        t2 = time.perf_counter()
        self.pub.publish(array_to_msg(out, "16UC1", header))
        self.times["lọc"].append((t2 - t1) * 1000)
        self.times["tổng"].append((time.perf_counter() - t0) * 1000)

    def report(self):
        tot = self.times["tổng"]
        if tot:
            st = self.filt.last_stats
            parts = ", ".join(f"{k} {np.mean(v):.1f}" for k, v in self.times.items() if v)
            self.get_logger().info(f"{len(tot)} khung / 10 s; ms TB: {parts}; lớn nhất {max(tot):.1f} ms; "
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
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
