"""Đo chất lượng ảnh màu và ảnh độ sâu trên cảnh đứng yên, so sánh trước/sau tiền xử lý.

    ros2 run robot7dof_vision image_quality
    ros2 run robot7dof_vision image_quality --ros-args -p frames:=60 \\
        -p color_topics:="['/camera/color/image_raw','/camera/color_enhanced/image_raw']" \\
        -p depth_topics:="['/camera/depth/image_raw','/camera/depth_filtered/image_raw']"

Giữ cảnh đứng yên (robot không chạy) trong lúc đo. Ảnh mẫu lưu ở ~/.ros/robot7dof_vision/quality_<giờ>/.
"""
import datetime
import json
import os
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from .preprocess import color_metrics, depth_metrics
from .ros_utils import (DATA_DIR, camera_info_KD, depth_msg_to_m, image_to_numpy, spin_in_thread,
                        stop_spin)

CHECKS_COLOR = [  # (khóa, nhãn, đạt nếu, mô tả ngưỡng)
    ("brightness", "độ sáng TB (0–255)", lambda v: 90 <= v <= 170, "90–170"),
    ("clip_high_pct", "% điểm cháy sáng", lambda v: v < 1.0, "< 1 %"),
    ("clip_low_pct", "% điểm tối đen", lambda v: v < 1.0, "< 1 %"),
    ("contrast", "độ tương phản (std)", lambda v: v > 30, "> 30"),
    ("noise", "nhiễu giữa 2 khung (mức xám)", lambda v: v < 3.0, "< 3"),
    ("flicker_pct", "nhấp nháy độ sáng", lambda v: v < 1.0, "< 1 % (đèn 50 Hz)"),
    ("cast_pct", "ám màu cả ảnh (chỉ đúng khi cảnh xám)", lambda v: v < 10.0, "< 10 %"),
    ("ref_cast_pct", "ám màu mảng tham chiếu", lambda v: v < 5.0, "< 5 %"),
    ("ref_level", "mức sáng mảng tham chiếu", lambda v: 150 <= v <= 240, "150–240"),
    ("sharpness", "độ nét (phương sai Laplacian)", lambda v: True, "so sánh tương đối"),
]
CHECKS_DEPTH = [
    ("fill_center_pct", "% có độ sâu vùng giữa", lambda v: v >= 90, "≥ 90 %"),
    ("temporal_std_mm", "dao động theo thời gian (trung vị)", lambda v: v <= 2.0, "≤ 2 mm"),
    ("temporal_std_p95_mm", "dao động theo thời gian (p95)", lambda v: v <= 4.0, "≤ 4 mm"),
    ("plane_rms_mm", "độ lệch mặt phẳng vùng đo (RMS)", lambda v: v <= 2.0, "≤ 2 mm"),
    ("plane_p99_mm", "độ lệch mặt phẳng, p99", lambda v: v <= 5.0, "≤ 5 mm"),
    ("plane_bowl_mm", "độ lõm (+) / lồi (−) tâm → mép vùng đo", lambda v: abs(v) <= 3.0, "|.| ≤ 3 mm"),
    ("flying_pct", "% điểm bay", lambda v: v <= 0.5, "≤ 0.5 %"),
]


class Quality(Node):
    def __init__(self):
        super().__init__("image_quality")
        self.declare_parameter("color_topics", ["/camera/color/image_raw"])
        self.declare_parameter("depth_topics", ["/camera/depth/image_raw"])
        self.declare_parameter("info_topic", "/camera/color/camera_info")
        self.declare_parameter("frames", 30)
        self.declare_parameter("roi", [280, 200, 360, 280])      # u0 v0 u1 v1: vùng mặt ván phẳng
        self.declare_parameter("ref_roi", [0, 0, 0, 0])          # mảng giấy tham chiếu (pick_roi); 0 = bỏ qua
        self.n = int(self.get_parameter("frames").value)
        self.K = None
        self.D = None
        self.buf = {}
        self.create_subscription(CameraInfo, self.get_parameter("info_topic").value, self.on_info,
                                 qos_profile_sensor_data)
        for t in self._list_param("color_topics"):
            self.buf[t] = ("color", [])
            self.create_subscription(Image, t, lambda m, t=t: self.on_img(t, m), qos_profile_sensor_data)
        for t in self._list_param("depth_topics"):
            self.buf[t] = ("depth", [])
            self.create_subscription(Image, t, lambda m, t=t: self.on_img(t, m), qos_profile_sensor_data)

    def _list_param(self, name):
        """Danh sách chuỗi; `-p name:="[]"` (rỗng, ROS 2 không đoán được kiểu) được hiểu là bỏ qua."""
        try:
            v = self.get_parameter(name).value
        except Exception:
            return []
        return [t for t in (v or []) if t]

    def on_info(self, m):
        if self.K is None:
            self.K, self.D = camera_info_KD(m)

    def on_img(self, t, m):
        kind, lst = self.buf[t]
        if len(lst) >= self.n:
            return
        # độ sâu giữ uint16 mm nếu có thể (60 khung 1280x720 float sẽ tốn hơn 200 MB)
        lst.append(image_to_numpy(m) if kind == "color" or m.encoding.lower() in ("16uc1", "mono16")
                   else depth_msg_to_m(m))

    def done(self):
        return all(len(lst) >= self.n for _, lst in self.buf.values())


def colorize(d):
    v = d > 0
    z = np.zeros(d.shape, np.uint8)
    if v.any():
        lo, hi = np.percentile(d[v], 2), np.percentile(d[v], 98)
        z[v] = np.clip(255 * (d[v] - lo) / max(hi - lo, 1e-6), 1, 255).astype(np.uint8)
    out = cv2.applyColorMap(z, cv2.COLORMAP_TURBO)
    out[~v] = 0
    return out


def main(args=None):
    rclpy.init(args=args)
    node = Quality()
    ex, th = spin_in_thread(node)
    print(f"thu {node.n} khung mỗi topic, giữ cảnh đứng yên ...", flush=True)
    t_end = time.time() + 30
    while not node.done() and time.time() < t_end:
        time.sleep(0.1)
    out_dir = os.path.join(DATA_DIR, f"quality_{datetime.datetime.now():%Y%m%d_%H%M%S}")
    os.makedirs(out_dir, exist_ok=True)
    roi = tuple(int(v) for v in node.get_parameter("roi").value)
    report = {}
    for t, (kind, lst) in node.buf.items():
        name = t.strip("/").replace("/", "_")
        if len(lst) < 3:
            print(f"\n{t}: chỉ nhận {len(lst)} khung, bỏ qua")
            continue
        if kind == "color":
            m = color_metrics(lst)
            rr = [int(v) for v in node.get_parameter("ref_roi").value]
            if len(rr) == 4 and rr[2] > rr[0] and rr[3] > rr[1]:
                patch = lst[-1][rr[1]:rr[3], rr[0]:rr[2]].reshape(-1, 3).astype(float).mean(axis=0)
                m["ref_bgr"] = [round(float(v), 1) for v in patch]
                m["ref_level"] = float(patch.mean())
                m["ref_cast_pct"] = float(100 * (patch.max() - patch.min()) / max(patch.mean(), 1e-6))
            cv2.imwrite(os.path.join(out_dir, f"{name}.png"), lst[-1])
            checks = CHECKS_COLOR
        else:
            m = depth_metrics(lst, node.K, roi, node.D)
            res = m.pop("_plane_resid", None)
            if res is not None:
                # ảnh phần dư mặt phẳng: xanh = thấp hơn mặt phẳng, đỏ = cao hơn, thang ±5 mm
                g = np.clip((np.nan_to_num(-res) + 5.0) / 10.0 * 255, 0, 255).astype(np.uint8)
                img = cv2.applyColorMap(g, cv2.COLORMAP_JET)
                img[np.isnan(res)] = 0
                cv2.imwrite(os.path.join(out_dir, f"{name}_plane_resid.png"),
                            cv2.resize(img, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST))
            last_m = lst[-1].astype(np.float32) / 1000.0 if lst[-1].dtype == np.uint16 else lst[-1]
            cv2.imwrite(os.path.join(out_dir, f"{name}.png"), colorize(last_m))
            np.save(os.path.join(out_dir, f"{name}.npy"), last_m)
            checks = CHECKS_DEPTH
        report[t] = m
        print(f"\n{t}  ({len(lst)} khung)")
        for k, label, ok, rule in checks:
            if k in m and isinstance(m[k], float) and np.isfinite(m[k]):
                print(f"  {'✓' if ok(m[k]) else '✗'} {label:38s} {m[k]:9.2f}   ({rule})")
        if kind == "color":
            print(f"    trung bình B, G, R = {m['bgr_mean']}")
            if "ref_bgr" in m:
                print(f"    mảng tham chiếu B, G, R = {m['ref_bgr']}  (ván gỗ màu cam thì ám màu cả ảnh "
                      "cao là đúng; xem dòng mảng tham chiếu)")
    with open(os.path.join(out_dir, "report.json"), "w", encoding="utf-8") as f:
        json.dump(report, f, ensure_ascii=False, indent=1)
    print(f"\nvùng đo mặt phẳng (u0 v0 u1 v1) = {roi}; ảnh mẫu và report.json: {out_dir}")
    stop_spin(ex, th)
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
