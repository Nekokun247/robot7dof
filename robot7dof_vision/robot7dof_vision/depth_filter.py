"""Node lọc ảnh độ sâu: /camera/depth/image_raw -> /camera/depth_filtered/image_raw (16UC1, mm).

    ros2 run robot7dof_vision depth_filter --ros-args --params-file <config/depth_filter.yaml>

Thông số trong config/depth_filter.yaml (đổi được lúc chạy bằng ros2 param set).
Camera_info được chép sang /camera/depth_filtered/camera_info để các node sau dùng như ảnh gốc.
"""
import time

import numpy as np
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from .preprocess import DepthFilter, DepthFilterParams
from .ros_utils import depth_m_to_msg, depth_msg_to_m


class DepthFilterNode(Node):
    def __init__(self):
        super().__init__("depth_filter")
        self.declare_parameter("input", "/camera/depth/image_raw")
        self.declare_parameter("input_info", "/camera/depth/camera_info")
        self.declare_parameter("output", "/camera/depth_filtered/image_raw")
        self.declare_parameter("output_info", "/camera/depth_filtered/camera_info")
        for k, v in DepthFilterParams().__dict__.items():
            self.declare_parameter(k, v)
        self.filt = DepthFilter(self._params())
        self.add_on_set_parameters_callback(self._on_set)
        self.pub = self.create_publisher(Image, self.get_parameter("output").value, qos_profile_sensor_data)
        self.pub_info = self.create_publisher(CameraInfo, self.get_parameter("output_info").value,
                                              qos_profile_sensor_data)
        self.create_subscription(Image, self.get_parameter("input").value, self.on_depth, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, self.get_parameter("input_info").value,
                                 lambda m: self.pub_info.publish(m), qos_profile_sensor_data)
        self.times = []
        self.create_timer(10.0, self.report)
        self.get_logger().info(f"lọc độ sâu: {self.filt.p}")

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
        t = self.filt.temporal
        t.alpha, t.delta, t.persist = (self.filt.p.temporal_alpha, self.filt.p.temporal_delta_m,
                                       self.filt.p.temporal_persist)
        t.reset()
        return SetParametersResult(successful=True)

    def on_depth(self, msg):
        t0 = time.perf_counter()
        out = self.filt.apply(depth_msg_to_m(msg))
        self.pub.publish(depth_m_to_msg(out, msg.header))
        self.times.append((time.perf_counter() - t0) * 1000)

    def report(self):
        if self.times:
            a = np.array(self.times)
            st = self.filt.last_stats
            self.get_logger().info(f"{a.size} khung / 10 s, xử lý TB {a.mean():.1f} ms, lớn nhất {a.max():.1f} ms; "
                                   f"khung cuối: bỏ {st.get('flying', 0)} điểm bay, lấp {st.get('filled', 0)} điểm")
            self.times = []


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
