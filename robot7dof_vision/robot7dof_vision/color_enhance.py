"""Node tăng cường ảnh màu (tùy chọn): /camera/color/image_raw -> /camera/color_enhanced/image_raw.

    ros2 run robot7dof_vision color_enhance --ros-args -p mode:=auto_gamma -p target:=110.0
    # mode: none | gamma | clahe | auto_gamma

Chỉ dùng nếu đo bằng image_quality thấy cần. Nếu dùng thì ảnh huấn luyện YOLO và ảnh lúc chạy
phải đi qua đúng cùng chế độ và thông số này.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from .preprocess import AutoGamma, enhance_color
from .ros_utils import bgr_to_msg, image_to_numpy


class ColorEnhance(Node):
    def __init__(self):
        super().__init__("color_enhance")
        self.declare_parameter("input", "/camera/color/image_raw")
        self.declare_parameter("output", "/camera/color_enhanced/image_raw")
        self.declare_parameter("mode", "none")
        self.declare_parameter("gamma", 1.0)
        self.declare_parameter("clahe_clip", 2.0)
        self.declare_parameter("clahe_tile", 8)
        self.declare_parameter("target", 110.0)        # auto_gamma: độ sáng trung bình mong muốn
        self.declare_parameter("gamma_max", 2.2)
        self.auto = AutoGamma(float(self.get_parameter("target").value), 1.0,
                              float(self.get_parameter("gamma_max").value))
        self.n = 0
        self.pub = self.create_publisher(Image, self.get_parameter("output").value, qos_profile_sensor_data)
        self.create_subscription(Image, self.get_parameter("input").value, self.on_img, qos_profile_sensor_data)

    def on_img(self, msg):
        g = lambda k: self.get_parameter(k).value
        img = image_to_numpy(msg)
        if g("mode") == "auto_gamma":
            self.auto.target = float(g("target"))
            self.auto.g_max = float(g("gamma_max"))
            out = self.auto.apply(img)
            self.n += 1
            if self.n % 300 == 0:
                self.get_logger().info(f"auto_gamma: γ = {self.auto.gamma:.2f}")
        else:
            out = enhance_color(img, g("mode"), float(g("gamma")), float(g("clahe_clip")),
                                int(g("clahe_tile")))
        self.pub.publish(bgr_to_msg(out, msg.header))


def main(args=None):
    rclpy.init(args=args)
    n = ColorEnhance()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
