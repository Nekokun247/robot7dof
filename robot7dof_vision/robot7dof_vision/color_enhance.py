"""Node tăng cường ảnh màu (tùy chọn): /camera/color/image_raw -> /camera/color_enhanced/image_raw.

    ros2 run robot7dof_vision color_enhance --ros-args -p mode:=auto_gamma -p target:=110.0
    ros2 run robot7dof_vision color_enhance --ros-args -p mode:=reference -p ref_roi:="[u0,v0,u1,v1]"
    # mode: none | gamma | clahe | auto_gamma | reference
    # reference: chuẩn hóa theo mảng giấy trắng/xám mờ cố định trong ảnh (lấy ref_roi bằng pick_roi)

Chỉ dùng nếu đo bằng image_quality thấy cần. Nếu dùng thì ảnh huấn luyện YOLO và ảnh lúc chạy
phải đi qua đúng cùng chế độ và thông số này.
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image

from .preprocess import AutoGamma, ReferenceNormalizer, enhance_color
from .ros_utils import array_to_msg, color_view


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
        self.declare_parameter("measure_roi", [0, 0, 0, 0])   # auto_gamma: vùng đo sáng, 0 = cả ảnh
        self.declare_parameter("ref_roi", [0, 0, 0, 0])       # reference: vùng mảng tham chiếu (pixel)
        self.declare_parameter("ref_target", 200.0)           # reference: mức xám mong muốn của mảng
        self.declare_parameter("ref_roi_size", [0, 0])        # ref_roi chọn trên ảnh W x H; [0,0] = không kiểm
        mroi = self._roi("measure_roi")
        self.auto = AutoGamma(float(self.get_parameter("target").value), 1.0,
                              float(self.get_parameter("gamma_max").value), roi=mroi)
        rroi = self._roi("ref_roi")
        self.ref = ReferenceNormalizer(rroi, float(self.get_parameter("ref_target").value)) if rroi else None
        if self.get_parameter("mode").value == "reference" and self.ref is None:
            self.get_logger().error("mode reference cần ref_roi (chạy pick_roi để lấy); tạm để nguyên ảnh")
        self.n = 0
        self.size_ok = None
        self.add_post_set_parameters_callback(self._after_set)   # đổi ref_roi... lúc chạy là có hiệu lực ngay
        self.pub = self.create_publisher(Image, self.get_parameter("output").value, qos_profile_sensor_data)
        latest = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, self.get_parameter("input").value, self.on_img, latest)

    def _after_set(self, params):
        names = {p.name for p in params}
        if names & {"ref_roi", "ref_target", "ref_roi_size"}:
            rroi = self._roi("ref_roi")
            self.ref = ReferenceNormalizer(rroi, float(self.get_parameter("ref_target").value)) if rroi else None
            self.size_ok = None
            self.get_logger().info(f"reference: ref_roi = {rroi}, ref_roi_size = "
                                   f"{list(self.get_parameter('ref_roi_size').value)}")
        if names & {"measure_roi"}:
            self.auto.roi = self._roi("measure_roi")

    def _roi(self, name):
        v = [int(x) for x in self.get_parameter(name).value]
        return tuple(v) if len(v) == 4 and v[2] > v[0] and v[3] > v[1] else None

    def check_size(self, w, h):
        rs = [int(x) for x in self.get_parameter("ref_roi_size").value]
        ok = len(rs) != 2 or rs == [0, 0] or rs == [w, h]
        if not ok:
            self.get_logger().error(
                f"ref_roi chọn trên ảnh {rs[0]}x{rs[1]} nhưng ảnh đang là {w}x{h} (khác tầm nhìn, không quy đổi được): "
                "chạy pick_roi chọn lại mảng giấy rồi sửa ref_roi, ref_roi_size trong config/color_enhance_<profile>.yaml. "
                "Tạm để nguyên ảnh.")
        return ok

    def on_img(self, msg):
        g = lambda k: self.get_parameter(k).value
        img, enc = color_view(msg)                 # không sao chép; giữ thứ tự kênh của camera (rgb8)
        mode = g("mode")
        if mode == "reference":
            if self.size_ok is None:
                self.size_ok = self.check_size(msg.width, msg.height)
            out = self.ref.apply(img) if (self.ref and self.size_ok) else img
            self.n += 1
            if self.ref and self.n % 300 == 0:
                k = self.ref.k
                if k is not None and enc == "rgb8":
                    k = k[::-1]
                self.get_logger().info(f"reference: trạng thái {self.ref.status}, hệ số B G R = "
                                       f"{'chưa có' if k is None else ', '.join(f'{x:.2f}' for x in k)}")
        elif mode == "auto_gamma":
            self.auto.target = float(g("target"))
            self.auto.g_max = float(g("gamma_max"))
            out = self.auto.apply(img)
            self.n += 1
            if self.n % 300 == 0:
                self.get_logger().info(f"auto_gamma: γ = {self.auto.gamma:.2f}")
        elif mode == "clahe":
            bgr = img[:, :, ::-1] if enc == "rgb8" else img
            out, enc = enhance_color(np.ascontiguousarray(bgr), "clahe", clahe_clip=float(g("clahe_clip")),
                                     clahe_tile=int(g("clahe_tile"))), "bgr8"
        else:
            out = enhance_color(img, mode, float(g("gamma")))
        self.pub.publish(array_to_msg(out, enc, msg.header))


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
