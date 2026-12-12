"""Chọn một vùng chữ nhật trên ảnh camera, in ra [u0, v0, u1, v1] để dán vào tham số.

    ros2 run robot7dof_vision pick_roi                    # kéo chuột chọn vùng, Enter để xác nhận
    ros2 run robot7dof_vision pick_roi --ros-args -p shrink:=0.15

Dùng cho ref_roi (mảng giấy tham chiếu) và measure_roi / roi (vùng mặt ván). Vùng in ra đã thu vào mỗi
cạnh một tỉ lệ `shrink` để tránh mép giấy. Không mở được cửa sổ thì lưu ảnh có lưới tọa độ để đọc tay.
"""
import os
import sys
import time

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from .ros_utils import DATA_DIR, image_to_numpy, spin_in_thread, stop_spin


class Grab(Node):
    def __init__(self):
        super().__init__("pick_roi")
        self.declare_parameter("topic", "/camera/color/image_raw")
        self.declare_parameter("shrink", 0.15)
        self.img = None
        self.create_subscription(Image, self.get_parameter("topic").value, self.cb, qos_profile_sensor_data)

    def cb(self, m):
        if self.img is None:
            self.img = image_to_numpy(m)


def grid(img, step=40):
    out = img.copy()
    h, w = out.shape[:2]
    for x in range(0, w, step):
        cv2.line(out, (x, 0), (x, h), (0, 255, 255) if x % 200 == 0 else (0, 120, 120), 1)
        cv2.putText(out, str(x), (x + 2, 12), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 255, 255), 1)
    for y in range(0, h, step):
        cv2.line(out, (0, y), (w, y), (0, 255, 255) if y % 200 == 0 else (0, 120, 120), 1)
        cv2.putText(out, str(y), (2, y - 2), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 255, 255), 1)
    return out


def main(args=None):
    rclpy.init(args=args)
    node = Grab()
    ex, th = spin_in_thread(node)
    t_end = time.time() + 10
    while node.img is None and time.time() < t_end:
        time.sleep(0.05)
    shrink = float(node.get_parameter("shrink").value)
    img = node.img
    stop_spin(ex, th)
    node.destroy_node()
    rclpy.try_shutdown()
    if img is None:
        print("không nhận được ảnh sau 10 s: camera đã chạy chưa?")
        return 1
    os.makedirs(DATA_DIR, exist_ok=True)
    path = os.path.join(DATA_DIR, "pick_roi_grid.png")
    cv2.imwrite(path, grid(img))
    try:
        x, y, w, h = cv2.selectROI("Chon vung, Enter de xac nhan, c de huy", img, showCrosshair=True)
        cv2.destroyAllWindows()
    except cv2.error:
        print(f"không mở được cửa sổ; đọc tọa độ trên ảnh lưới: {path}")
        return 0
    if w <= 0 or h <= 0:
        print(f"đã hủy; ảnh lưới để đọc tay: {path}")
        return 0
    dx, dy = int(w * shrink), int(h * shrink)
    roi = [x + dx, y + dy, x + w - dx, y + h - dy]
    print(f"vùng chọn: x={x} y={y} w={w} h={h}")
    print(f"đã thu vào {shrink:.0%} mỗi cạnh: [{roi[0]},{roi[1]},{roi[2]},{roi[3]}]")
    ih, iw = img.shape[:2]
    print(f'dùng: -p ref_roi:="[{roi[0]},{roi[1]},{roi[2]},{roi[3]}]"   (ảnh {iw}x{ih})')
    print("nếu đây là MẢNG GIẤY tham chiếu:")
    print(f'  thử ngay:  ros2 param set /color_enhance ref_roi_size "[{iw},{ih}]" && '
          f'ros2 param set /color_enhance ref_roi "[{roi[0]},{roi[1]},{roi[2]},{roi[3]}]"')
    prof = "hd" if (iw, ih) == (1280, 720) else "vga" if (iw, ih) == (640, 480) else "<profile>"
    print(f"  lưu lâu dài vào config/color_enhance_{prof}.yaml:  ref_roi: [{roi[0]}, {roi[1]}, {roi[2]}, {roi[3]}]"
          f"   ref_roi_size: [{iw}, {ih}]")
    print("nếu đây là VÙNG VÁN TRỐNG: dùng số ở dòng 'đã thu vào' cho -p roi:=... của image_quality")
    return 0


if __name__ == "__main__":
    sys.exit(main())
