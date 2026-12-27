"""Chụp ảnh cho tập huấn luyện YOLO (tài liệu YOLO, bước 4).

    ros2 launch robot7dof_vision camera.launch.py
    ros2 run robot7dof_vision capture_dataset --ros-args -p out_dir:=$HOME/datasets/vat_gap -p session:=s01

Chụp từ đúng topic node YOLO sẽ dùng (/camera/color_enhanced/image_raw, 1280x720), lưu PNG không nén mất dữ liệu
vào <out_dir>/raw/<session>/<session>_<số>.png (đánh số nối tiếp nếu phiên đã có ảnh).
Phím: Space lưu 1 ảnh · n lưu 1 ảnh NỀN (không có vật gắp nào: ghi luôn nhãn rỗng, khỏi gán) · a bật/tắt tự chụp mỗi
`interval_s` giây · q/Esc thoát.
Lúc tự chụp, ảnh gần như giống hệt ảnh vừa lưu (cảnh chưa xê dịch) bị bỏ qua, để không tốn công gán nhãn. Bấm Space / n thì luôn lưu.
"""
import glob
import os
import re
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from .ros_utils import color_view, spin_in_thread, stop_spin


def thumb(bgr):
    """Ảnh xám 640x360 làm mờ nhẹ: đủ mịn để thấy hộp 28 mm (~40 px HD) chỉ XOAY tại chỗ, không nhạy nhiễu."""
    g = cv2.cvtColor(cv2.resize(bgr, (640, 360), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY)
    return cv2.GaussianBlur(g, (3, 3), 0)


def scene_change(a, b):
    """Mức khác nhau giữa hai ảnh thu nhỏ: % điểm đổi độ sáng > 12 mức."""
    if a is None or b is None:
        return 100.0
    return 100.0 * float(np.mean(cv2.absdiff(a, b) > 12))


def next_index(folder, session):
    nums = [int(m.group(1)) for f in glob.glob(os.path.join(folder, f"{session}_*.png"))
            if (m := re.search(r"_(\d+)\.png$", f))]
    return max(nums, default=0) + 1


class Capture(Node):
    def __init__(self):
        super().__init__("capture_dataset")
        self.declare_parameter("topic", "/camera/color_enhanced/image_raw")
        self.declare_parameter("out_dir", os.path.expanduser("~/datasets/vat_gap"))
        self.declare_parameter("session", "s01")
        self.declare_parameter("interval_s", 1.5)
        self.declare_parameter("min_change_pct", 0.03)    # tự chụp: cảnh đổi ít hơn % diện tích này so với ảnh trước thì bỏ qua
        self.lock = threading.Lock()
        self.frame, self.n_rx = None, 0
        self.create_subscription(Image, self.get_parameter("topic").value, self.on_img, qos_profile_sensor_data)

    def on_img(self, msg):
        img, enc = color_view(msg)
        bgr = img[:, :, ::-1] if enc == "rgb8" else img
        with self.lock:
            self.frame = np.ascontiguousarray(bgr)
            self.n_rx += 1


def main(args=None):
    rclpy.init(args=args)
    node = Capture()
    ex, th = spin_in_thread(node)
    out = os.path.join(os.path.expanduser(node.get_parameter("out_dir").value), "raw",
                       node.get_parameter("session").value)
    session = node.get_parameter("session").value
    os.makedirs(out, exist_ok=True)
    idx = next_index(out, session)
    n0 = idx - 1
    interval = float(node.get_parameter("interval_s").value)
    min_change = float(node.get_parameter("min_change_pct").value)
    print(f"lưu vào {out} (bắt đầu từ số {idx}). Space: chụp · n: chụp ảnh nền · a: tự chụp {interval} s · q: thoát", flush=True)
    win = "capture_dataset (Space chup, n anh nen, a tu chup, q thoat)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win, 960, 540)
    auto, t_auto, last_thumb, flash, skipped, n_bg = False, 0.0, None, 0.0, 0, 0
    try:
        while rclpy.ok():
            with node.lock:
                frame = node.frame
            if frame is None:
                cv2.waitKey(100)
                continue
            want = empty = manual = False
            k = cv2.waitKey(30) & 0xFF
            if k in (ord("q"), 27) or cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1:
                break
            if k in (ord(" "), ord("n")):
                want, manual, empty = True, True, k == ord("n")
            elif k == ord("a"):
                auto = not auto
                t_auto = time.monotonic()
            if auto and time.monotonic() - t_auto >= interval:
                want, t_auto = True, time.monotonic()
            if want:
                th_ = thumb(frame)
                ch = scene_change(th_, last_thumb)
                if ch < min_change and not manual:
                    skipped += 1
                    print(f"bỏ qua: cảnh chỉ đổi {ch:.2f} % so với ảnh trước (xê dịch vật rồi chụp)", flush=True)
                else:
                    path = os.path.join(out, f"{session}_{idx:04d}.png")
                    if not cv2.imwrite(path, frame, [cv2.IMWRITE_PNG_COMPRESSION, 1]):
                        print(f"KHÔNG GHI ĐƯỢC {path} (hết dung lượng?)", flush=True)
                        continue
                    if empty:                              # ảnh nền: nhãn rỗng = "đã xem, không có vật gắp"
                        open(os.path.splitext(path)[0] + ".txt", "w").close()
                        n_bg += 1
                    last_thumb, idx, flash = th_, idx + 1, time.monotonic()
            show = cv2.resize(frame, (960, 540), interpolation=cv2.INTER_AREA)
            if time.monotonic() - flash < 0.15:
                show = cv2.addWeighted(show, 0.5, np.full_like(show, 255), 0.5, 0)
            txt = f"{session}: {idx - 1 - n0} anh moi (tong {idx - 1})  nen {n_bg}  bo qua {skipped}  " + \
                  ("TU CHUP" if auto else "Space chup | n anh nen | a tu chup | q thoat")
            cv2.putText(show, txt, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(show, txt, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255) if auto else (255, 255, 255),
                        2, cv2.LINE_AA)
            cv2.imshow(win, show)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        print(f"xong: {idx - 1 - n0} ảnh mới ({n_bg} ảnh nền) trong {out}", flush=True)
        stop_spin(ex, th)
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
