"""Đổi ảnh độ sâu của Gazebo (32FC1, mét) sang dạng của camera Orbbec thật (16UC1, mm; 0 = không có độ sâu),
để các node giai đoạn 6 (depth_filter, check_depth, nhận diện) chạy được nguyên trạng trên camera ảo."""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image


class DepthMM(Node):
    def __init__(self):
        super().__init__("depth_mm")
        self.pub = self.create_publisher(Image, "/camera/depth/image_raw", 5)          # RELIABLE như driver Orbbec
        self.pub_info = self.create_publisher(CameraInfo, "/camera/depth/camera_info", 5)
        self.create_subscription(Image, "/camera/depth/image_raw_m", self.on_depth, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, "/camera/color/camera_info", self.on_info, qos_profile_sensor_data)

    def on_info(self, m):
        self.pub_info.publish(m)                 # ảnh độ sâu đã căn theo ảnh màu: dùng chung thông số nội

    def on_depth(self, m):
        if m.encoding != "32FC1":
            self.get_logger().warn(f"bỏ qua encoding {m.encoding}", throttle_duration_sec=5.0)
            return
        d = np.frombuffer(m.data, dtype=np.float32).reshape(m.height, m.width)
        mm = np.where(np.isfinite(d) & (d > 0), np.round(d * 1000.0), 0).clip(0, 65535).astype(np.uint16)
        o = Image()
        o.header = m.header
        o.height, o.width, o.encoding, o.is_bigendian = m.height, m.width, "16UC1", 0
        o.step = m.width * 2
        o.data = mm.tobytes()
        self.pub.publish(o)


def main():
    rclpy.init()
    rclpy.spin(DepthMM())
