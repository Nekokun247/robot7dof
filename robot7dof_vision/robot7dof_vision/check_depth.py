"""Kiểm tra luồng ảnh và độ sâu của camera (Phần A).

    ros2 run robot7dof_vision check_depth                      # đo một lần
    ros2 run robot7dof_vision check_depth --ros-args -p mode:=step   # đo chênh lệch với khối cao h

In ra: fps ảnh màu và ảnh độ sâu, độ trễ (giờ hệ thống − stamp), tỉ lệ điểm ảnh có độ sâu,
độ sâu trung vị và dao động tại vùng giữa ảnh (hoặc tại pixel u, v).
Chế độ step đo mặt ván, rồi đo lại khi đặt một khối cao h đã biết dưới vùng đo: hiệu hai lần đo
phải bằng h. Cách này không phụ thuộc vị trí điểm gốc đo sâu bên trong camera.
"""
import math
import sys
import threading
import time

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from .ros_utils import depth_msg_to_m, spin_in_thread, stamp_s, stop_spin


class Rate:
    def __init__(self):
        self.t = []          # đồng hồ monotonic: không bị chỉnh giật như giờ hệ thống
        self.lat = []
        self.stamps = []
        self.info = None

    def add(self, msg):
        now = time.time()
        self.t.append(time.monotonic())
        self.lat.append(now - stamp_s(msg))
        self.stamps.append(stamp_s(msg))
        self.info = (msg.width, msg.height, msg.encoding, msg.header.frame_id)

    def report(self, name):
        if len(self.t) < 2:
            return f"{name}: không nhận được ảnh"
        fps = (len(self.t) - 1) / (self.t[-1] - self.t[0])
        lat = np.array(self.lat) * 1000
        w, h, enc, fr = self.info
        s = f"{name}: {w}x{h} {enc} [{fr}]  {fps:5.1f} fps"
        if np.all(np.abs(lat) < 5000):
            s += f"  trễ TB {lat.mean():5.1f} ms, lớn nhất {lat.max():5.1f} ms"
        else:
            s += ("  trễ: không tính được (stamp không theo giờ hệ thống; đặt time_domain/"
                  "giờ toàn cục trong launch, hoặc dùng 'ros2 topic delay')")
        back = [b - a for a, b in zip(self.stamps, self.stamps[1:]) if b < a]
        if back:
            s += (f"\n    ⚠ stamp lùi {len(back)} lần (lớn nhất {min(back):.3f} s): giờ hệ thống đang bị "
                  "chỉnh giật, xem mục Lỗi thường gặp")
        return s


class CheckDepth(Node):
    def __init__(self):
        super().__init__("check_depth")
        self.declare_parameter("color_topic", "/camera/color/image_raw")
        self.declare_parameter("depth_topic", "/camera/depth/image_raw")
        self.declare_parameter("seconds", 5.0)
        self.declare_parameter("roi_px", 20)
        self.declare_parameter("u", -1)
        self.declare_parameter("v", -1)
        self.declare_parameter("mode", "once")
        self.color = Rate()
        self.depth = Rate()
        self.roi_vals = []
        self.fill = []
        self.fill_c = []
        self.band = None
        self.active = threading.Event()
        self.lock = threading.Lock()
        self.create_subscription(Image, self.get_parameter("color_topic").value,
                                 self.on_color, qos_profile_sensor_data)
        self.create_subscription(Image, self.get_parameter("depth_topic").value,
                                 self.on_depth, qos_profile_sensor_data)

    def on_color(self, msg):
        if self.active.is_set():
            with self.lock:
                self.color.add(msg)

    def on_depth(self, msg):
        if not self.active.is_set():
            return
        d = depth_msg_to_m(msg)
        h, w = d.shape
        u = self.get_parameter("u").value
        v = self.get_parameter("v").value
        u = w // 2 if u < 0 else u
        v = h // 2 if v < 0 else v
        r = int(self.get_parameter("roi_px").value) // 2
        patch = d[max(0, v - r):v + r + 1, max(0, u - r):u + r + 1]
        ok = patch[patch > 0]
        with self.lock:
            self.depth.add(msg)
            valid = d > 0
            self.fill.append(float(np.count_nonzero(valid)) / d.size)
            c = valid[h // 4:3 * h // 4, w // 4:3 * w // 4]
            self.fill_c.append(float(np.count_nonzero(c)) / c.size)
            rows = np.flatnonzero(valid.mean(axis=1) > 0.05)
            cols = np.flatnonzero(valid.mean(axis=0) > 0.05)
            if rows.size and cols.size:
                self.band = (int(rows[0]), int(rows[-1]), int(cols[0]), int(cols[-1]), h, w)
            if ok.size > 0.5 * patch.size:
                self.roi_vals.append(float(np.median(ok)) * 1000)

    def run(self):
        with self.lock:
            self.color, self.depth, self.roi_vals, self.fill = Rate(), Rate(), [], []
            self.fill_c, self.band = [], None
        self.active.set()
        time.sleep(float(self.get_parameter("seconds").value))
        self.active.clear()
        with self.lock:
            print(self.color.report("ảnh màu  "))
            print(self.depth.report("ảnh độ sâu"))
            if self.fill:
                print(f"tỉ lệ điểm có độ sâu: toàn ảnh {100 * np.mean(self.fill):.1f} %, "
                      f"vùng giữa (1/2 rộng x 1/2 cao) {100 * np.mean(self.fill_c):.1f} %")
            if self.band:
                r0, r1, c0, c1, h, w = self.band
                print(f"vùng có độ sâu: hàng {r0}–{r1}, cột {c0}–{c1} (ảnh {w}x{h}); ngoài vùng này "
                      "ảnh màu rộng hơn tầm nhìn cảm biến độ sâu")
            if self.roi_vals:
                a = np.array(self.roi_vals)
                print(f"độ sâu vùng đo: trung vị {np.median(a):.1f} mm, dao động (độ lệch chuẩn) "
                      f"{a.std():.2f} mm, {a.size} khung")
                return float(np.median(a))
            print("vùng đo không có độ sâu hợp lệ (bị thủng ảnh độ sâu?)")
            return float("nan")


def main(args=None):
    rclpy.init(args=args)
    node = CheckDepth()
    ex, th = spin_in_thread(node)
    try:
        if node.get_parameter("mode").value == "step":
            input("Bước 1: để trống vùng giữa ảnh (thấy mặt ván), Enter để đo ...")
            a = node.run()
            input("\nBước 2: đặt khối cao h đã biết, mặt trên phẳng, vào giữa ảnh, Enter để đo ...")
            b = node.run()
            h = float(input("\nNhập chiều cao thật h (mm, đo bằng thước kẹp): ").replace(",", "."))
            if math.isfinite(a) and math.isfinite(b):
                m = a - b
                print(f"\nchênh lệch đo được {m:.1f} mm, thật {h:.1f} mm -> sai số {m - h:+.1f} mm "
                      f"({'✓ đạt' if abs(m - h) <= 5 else '✗ vượt'} ±5 mm)")
        else:
            node.run()
    finally:
        stop_spin(ex, th)
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
