"""Chụp ảnh nền cho phát hiện vật cản (E1): độ sâu của mặt ván trống + độ nhiễu từng điểm.
Khoanh vùng làm việc (chỉ xét vật cản trong vùng này, lưu kèm ảnh nền): ros2 run robot7dof_vision pick_workspace

    ros2 run robot7dof_vision capture_background                    # khi camera.launch.py đang chạy
    ros2 run robot7dof_vision capture_background --ros-args -p frames:=90

Trước khi chụp: dọn hết vật trên ván (chỉ để lại thứ cố định: cột gá, dây, mảng giấy tham chiếu), đưa robot về
tư thế đỗ sẽ dùng khi quét vật cản, giữ cảnh đứng yên. Mọi thứ có mặt lúc chụp sẽ thành "nền" và không bao giờ
bị coi là vật cản. Chụp lại khi: đổi chỗ camera, đổi profile độ phân giải, chạy lại depth_flatfield, đổi tư thế
đỗ của robot hoặc thêm vật cố định mới.

Lưu ~/.ros/robot7dof_vision/background_<w>x<h>.npz và ảnh xem trước background_<w>x<h>.png.
"""
import os
import sys
import time

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from .obstacles import Background, background_from_frames, plane_layers
from .ros_utils import DATA_DIR, camera_info_KD, depth16_view, spin_in_thread, stop_spin


class Grab(Node):
    def __init__(self):
        super().__init__("capture_background")
        self.declare_parameter("depth_topic", "/camera/depth_filtered/image_raw")
        self.declare_parameter("info_topic", "/camera/depth_filtered/camera_info")
        self.declare_parameter("frames", 60)
        self.n = int(self.get_parameter("frames").value)
        self.frames, self.info = [], None
        self.create_subscription(Image, self.get_parameter("depth_topic").value, self.on_depth, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, self.get_parameter("info_topic").value, self.on_info,
                                 qos_profile_sensor_data)

    def on_info(self, m):
        self.info = m

    def on_depth(self, m):
        if len(self.frames) < self.n:
            self.frames.append(depth16_view(m).copy())


def main(args=None):
    rclpy.init(args=args)
    node = Grab()
    ex, th = spin_in_thread(node)
    print(f"chụp nền: thu {node.n} khung, ván phải trống và cảnh đứng yên ...", flush=True)
    t_end = time.time() + 30
    while (len(node.frames) < node.n or node.info is None) and time.time() < t_end:
        time.sleep(0.1)
    frames, info = node.frames, node.info
    stop_spin(ex, th)
    node.destroy_node()
    rclpy.try_shutdown()
    if len(frames) < 10 or info is None:
        print("không đủ khung hoặc chưa có camera_info: camera.launch.py đã chạy chưa?")
        return 1
    h, w = frames[0].shape
    if (info.width, info.height) != (w, h):
        print(f"camera_info {info.width}x{info.height} khác ảnh độ sâu {w}x{h}")
        return 1
    K, D = camera_info_KD(info)
    bg = background_from_frames(frames, K, D)
    if bg.plane is None:
        print("không khớp được mặt phẳng ván (quá ít điểm có độ sâu)")
        return 1
    bg.meta.update({"time": time.strftime("%Y-%m-%d %H:%M:%S"), "size": [w, h]})
    os.makedirs(DATA_DIR, exist_ok=True)
    path = os.path.join(DATA_DIR, f"background_{w}x{h}.npz")
    if os.path.isfile(path):                       # giữ vùng làm việc đã khoanh
        try:
            old = Background.load(path)
            if "workspace_roi" in old.meta and old.depth.shape == bg.depth.shape:
                bg.meta["workspace_roi"] = old.meta["workspace_roi"]
        except Exception:  # noqa: BLE001
            pass
    bg.save(path)
    n = bg.plane[:3]
    tilt = np.degrees(np.arccos(abs(n[2])))
    d = bg.depth.astype(np.float32)
    v = d > 0
    lo, hi = np.percentile(d[v], [2, 98])
    vis = cv2.applyColorMap(np.clip((hi - d) / max(hi - lo, 1) * 255, 0, 255).astype(np.uint8), cv2.COLORMAP_TURBO)
    vis[~v] = 0
    cv2.imwrite(os.path.join(DATA_DIR, f"background_{w}x{h}.png"), vis)
    print(f"✓ đã lưu {path}")
    if "workspace_roi" in bg.meta:
        print(f"  giữ vùng làm việc đã khoanh: {bg.meta['workspace_roi']} (khoanh lại: pick_workspace)")
    else:
        print("  chưa khoanh vùng làm việc: chạy pick_workspace để bỏ vật ngoài ván")
    print(f"  có độ sâu {bg.meta['valid_pct']:.1f} % ảnh; độ nhiễu trung vị {bg.meta['sigma_median_mm']:.2f} mm")
    print(f"  mặt ván cách camera {abs(bg.plane[3]) * 1000:.0f} mm (theo pháp tuyến), nghiêng {tilt:.1f}° so với trục camera")
    _, layers, _ = plane_layers(bg.depth, K, D)
    if len(layers) > 1:
        print("  các lớp mặt phẳng thấy trong ảnh (lấy lớp gần camera nhất làm mặt ván):")
        for i, (dist, frac, _) in enumerate(layers):
            note = "  <- mặt ván" if i == 0 else f"  (thấp hơn ván {1000 * (dist - layers[0][0]):.0f} mm: sàn/bàn?)"
            print(f"    {dist * 1000:6.0f} mm, {100 * frac:4.0f} % điểm{note}")
    return 0


class GrabColor(Node):
    def __init__(self):
        super().__init__("pick_workspace")
        self.declare_parameter("color_topic", "/camera/color_enhanced/image_raw")
        self.img = None
        self.create_subscription(Image, self.get_parameter("color_topic").value, self.on_img, qos_profile_sensor_data)

    def on_img(self, m):
        from .ros_utils import color_view
        a, enc = color_view(m)
        self.img = np.ascontiguousarray(a[:, :, ::-1] if enc == "rgb8" else a)


def main_pick_workspace(args=None):
    """Khoanh vùng làm việc (thường là tấm ván) bằng chuột trên ảnh màu; lưu vào ảnh nền."""
    rclpy.init(args=args)
    node = GrabColor()
    ex, th = spin_in_thread(node)
    t_end = time.time() + 10
    while node.img is None and time.time() < t_end:
        time.sleep(0.1)
    img = node.img
    stop_spin(ex, th)
    node.destroy_node()
    rclpy.try_shutdown()
    if img is None:
        print("không nhận được ảnh màu: camera.launch.py đã chạy chưa?")
        return 1
    h, w = img.shape[:2]
    path = os.path.join(DATA_DIR, f"background_{w}x{h}.npz")
    if not os.path.isfile(path):
        print(f"chưa có ảnh nền {path}: chạy capture_background trước")
        return 1
    bg = Background.load(path)
    if bg.depth.shape != (h, w):
        print(f"ảnh nền {bg.depth.shape[1]}x{bg.depth.shape[0]} khác ảnh màu {w}x{h}")
        return 1
    show = img.copy()
    show[bg.depth == 0] = (show[bg.depth == 0] * 0.4).astype(np.uint8)       # chỗ không có độ sâu: tối đi
    old = bg.meta.get("workspace_roi")
    if old:
        cv2.rectangle(show, tuple(old[:2]), tuple(old[2:]), (0, 255, 255), 1)
    print("kéo chuột khoanh vùng làm việc (tấm ván, phần robot với tới), Enter/Space để lưu, c để hủy", flush=True)
    win = "pick_workspace: keo chuot, Enter luu, c huy"
    x, y, rw, rh = cv2.selectROI(win, show, showCrosshair=False, fromCenter=False)
    cv2.destroyAllWindows()
    if rw < 20 or rh < 20:
        print("đã hủy, không đổi gì")
        return 1
    roi = [int(x), int(y), int(x + rw), int(y + rh)]
    bg.meta["workspace_roi"] = roi
    bg.save(path)
    print(f"✓ vùng làm việc {roi} đã lưu vào {path}; khởi động lại obstacle_detector để áp dụng")
    return 0


if __name__ == "__main__":
    sys.exit(main())
