"""Chọn vùng thẻ Trắng lì (ref_roi) hoặc vùng mặt ván (roi) trên ảnh camera, kiểm tra chất lượng thẻ ngay tại chỗ.

ros2 run robot7dof_vision pick_roi                  # kéo chuột quanh thẻ Trắng lì trên ảnh gốc
ros2 run robot7dof_vision pick_roi --ros-args -p shrink:=0.15
"""

import os
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from .preprocess import WHITE_CARD_SRGB, _srgb_to_lin
from .ros_utils import DATA_DIR, image_to_numpy, spin_in_thread, stop_spin


class Grab(Node):
    def __init__(self):
        super().__init__("pick_roi")
        self.declare_parameter("topic", "/camera/color/image_raw")
        self.declare_parameter("shrink", 0.15)
        self.img = None
        self.create_subscription(
            Image, self.get_parameter("topic").value, self.cb, qos_profile_sensor_data
        )

    def cb(self, m):
        if self.img is None:
            self.img = image_to_numpy(m)


def grid(img, step=40):
    out = img.copy()
    h, w = out.shape[:2]
    for x in range(0, w, step):
        cv2.line(
            out, (x, 0), (x, h), (0, 255, 255) if x % 200 == 0 else (0, 120, 120), 1
        )
        cv2.putText(
            out, str(x), (x + 2, 12), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 255, 255), 1
        )
    for y in range(0, h, step):
        cv2.line(
            out, (0, y), (w, y), (0, 255, 255) if y % 200 == 0 else (0, 120, 120), 1
        )
        cv2.putText(
            out, str(y), (2, y - 2), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 255, 255), 1
        )
    return out


def main(args=None):
    rclpy.init(args=args)
    node = Grab()
    ex, th = spin_in_thread(node)
    t_end = time.time() + 10
    while node.img is None and time.time() < t_end:
        time.sleep(0.05)
    shrink = min(max(float(node.get_parameter("shrink").value), 0.0), 0.4)
    topic = str(node.get_parameter("topic").value)
    img = node.img
    stop_spin(ex, th)
    node.destroy_node()
    rclpy.try_shutdown()
    if img is None:
        print(f"không nhận được ảnh trên {topic} sau 10 s: camera đã chạy chưa?")
        return 1
    os.makedirs(DATA_DIR, exist_ok=True)
    path = os.path.join(DATA_DIR, "pick_roi_grid.png")
    cv2.imwrite(path, grid(img))
    try:
        x, y, w, h = cv2.selectROI(
            "Chon the Trang li (Enter xac nhan, c huy)", img, showCrosshair=True
        )
        cv2.destroyAllWindows()
    except cv2.error:
        print(f"không mở được cửa sổ; đọc tọa độ trên ảnh lưới: {path}")
        return 0
    if w <= 0 or h <= 0:
        print(f"đã hủy; ảnh lưới để đọc tay: {path}")
        return 0

    dx, dy = int(w * shrink), int(h * shrink)
    ih, iw = img.shape[:2]
    roi = [max(0, x + dx), max(0, y + dy), min(iw, x + w - dx), min(ih, y + h - dy)]
    rw, rh = roi[2] - roi[0], roi[3] - roi[1]
    if rw < 4 or rh < 4 or rw * rh < 20:
        print(
            f"vùng sau khi thu nhỏ quá bé ({rw}x{rh} = {rw * rh} px < 20 px): hãy kéo rộng hơn hoặc giảm shrink"
        )
        return 1

    patch = img[roi[1] : roi[3], roi[0] : roi[2]]
    p = np.ascontiguousarray(patch).reshape(-1, 3)
    mean_c, std_c = cv2.meanStdDev(patch)
    bgr_m = mean_c.ravel()
    std_m = float(std_c.mean())
    sat_pct = float(100.0 * np.mean(np.any(p >= 248, axis=1)))
    cast_pct = float(
        100.0 * (bgr_m.max() - bgr_m.min()) / max(float(bgr_m.mean()), 1e-6)
    )
    m_lin = np.maximum(_srgb_to_lin(bgr_m / 255.0), 1e-6)
    chroma_ratio = float(m_lin.max() / m_lin.min())
    k_preview = float(_srgb_to_lin(WHITE_CARD_SRGB / 255.0)) / m_lin

    print(f"topic: {topic}")
    print(
        f"vùng chọn: x={x} y={y} w={w} h={h} -> thu vào {shrink:.0%}: "
        f"[{roi[0]}, {roi[1]}, {roi[2]}, {roi[3]}] (ảnh {iw}x{ih}, {rw}x{rh} px)"
    )
    print(
        f"đo trên vùng chọn: BGR TB = [{bgr_m[0]:.1f}, {bgr_m[1]:.1f}, {bgr_m[2]:.1f}] "
        f"(mức sáng {bgr_m.mean():.1f}, std {std_m:.1f}, ám màu {cast_pct:.1f} %, "
        f"tỉ lệ sắc độ tuyến tính {chroma_ratio:.2f}, lóa/cháy {sat_pct:.1f} %)"
    )
    print(
        f"hệ số bù dự kiến (cho ref_target={WHITE_CARD_SRGB}): k_BGR = "
        f"[{k_preview[0]:.2f}, {k_preview[1]:.2f}, {k_preview[2]:.2f}]"
    )

    if sat_pct > 1.0 or float(bgr_m.max()) >= 245.0:
        print(
            "  CẢNH BÁO: thẻ Trắng lì đang quá sáng / chạm trần (>= 245) — dời khỏi điểm lóa đèn hoặc giảm phơi sáng!"
        )
    elif float(bgr_m.mean()) < 70.0:
        print(
            "  CẢNH BÁO: thẻ Trắng lì nằm ở vùng hơi tối (< 70) — dời vào vùng sáng đều hơn để giảm nhiễu hạt."
        )
    if std_m > 12.0:
        print(
            "  CẢNH BÁO: độ đồng đều kém (std > 12) — kiểm tra bóng đổ hoặc thu nhỏ ROI tránh mép thẻ."
        )
    if chroma_ratio > 4.0:
        print(
            "  CẢNH BÁO: sắc độ cao (> 4.0) — kiểm tra lại có chọn nhầm ngoài thẻ Trắng lì không."
        )
    if np.any((k_preview < 0.4) | (k_preview > 6.0)):
        print(
            "  CẢNH BÁO: hệ số bù dự kiến vượt dải [0.4, 6.0] — cần kiểm tra lại ánh sáng hoặc vùng chọn."
        )

    prof = (
        "hd"
        if (iw, ih) == (1280, 720)
        else "vga" if (iw, ih) == (640, 480) else "<profile>"
    )
    print(f"\n--- Cấu hình cho THẺ TRẮNG LÌ (ref_target = {WHITE_CARD_SRGB}) ---")
    print(
        f'  thử ngay: ros2 param set /color_enhance ref_roi_size "[{iw},{ih}]" && '
        f"ros2 param set /color_enhance ref_target {WHITE_CARD_SRGB} && "
        f'ros2 param set /color_enhance ref_roi "[{roi[0]},{roi[1]},{roi[2]},{roi[3]}]"'
    )
    print(f"  lưu vào config/color_enhance_{prof}.yaml:")
    print(f"    ref_roi: [{roi[0]}, {roi[1]}, {roi[2]}, {roi[3]}]")
    print(f"    ref_roi_size: [{iw}, {ih}]")
    print(f"    ref_target: {WHITE_CARD_SRGB}")
    print("\n--- Nếu đây là VÙNG VÁN TRỐNG ---")
    print(f'  dùng cho image_quality: -p roi:="[{roi[0]},{roi[1]},{roi[2]},{roi[3]}]"')
    return 0


if __name__ == "__main__":
    sys.exit(main())
