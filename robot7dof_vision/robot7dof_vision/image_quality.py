"""Đo chất lượng ảnh màu và ảnh độ sâu trên cảnh đứng yên, so sánh trước/sau tiền xử lý (chuẩn thẻ Trắng lì).

    ros2 run robot7dof_vision image_quality --ros-args -p frames:=30 \
        -p color_topics:="['/camera/color/image_raw','/camera/color_enhanced/image_raw']" \
        -p depth_topics:="[]" -p ref_roi:="[u0,v0,u1,v1]" -p ref_target:=195.0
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

from .preprocess import WHITE_CARD_SRGB, _srgb_to_lin, color_metrics, depth_metrics
from .ros_utils import (
    DATA_DIR,
    camera_info_KD,
    depth_msg_to_m,
    image_to_numpy,
    spin_in_thread,
    stop_spin,
)


def make_color_checks(ref_target):
    lo, hi = max(10.0, ref_target - 25.0), min(245.0, ref_target + 25.0)
    return [
        ("brightness", "độ sáng TB (0–255)", lambda v: 85 <= v <= 175, "85–175"),
        ("clip_high_pct", "% điểm cháy sáng", lambda v: v < 1.0, "< 1 %"),
        ("clip_low_pct", "% điểm tối đen", lambda v: v < 1.0, "< 1 %"),
        ("contrast", "độ tương phản (std)", lambda v: v > 30, "> 30"),
        ("noise", "nhiễu giữa 2 khung (mức xám)", lambda v: v < 3.0, "< 3"),
        ("flicker_pct", "nhấp nháy độ sáng", lambda v: v < 1.0, "< 1 % (đèn 50 Hz)"),
        (
            "cast_pct",
            "ám màu cả ảnh (chỉ đúng khi cảnh xám)",
            lambda v: v < 10.0,
            "< 10 %",
        ),
        ("ref_cast_pct", "ám màu thẻ Trắng lì", lambda v: v < 3.0, "< 3 %"),
        (
            "ref_level",
            f"mức sáng thẻ Trắng lì (đích {ref_target:.0f})",
            lambda v, a=lo, b=hi: a <= v <= b,
            f"{lo:.0f}–{hi:.0f}",
        ),
        ("ref_std", "độ đồng đều trên thẻ (std)", lambda v: v < 12.0, "< 12"),
        ("ref_sat_pct", "% điểm lóa trên thẻ", lambda v: v < 1.0, "< 1 %"),
        (
            "ref_chroma_ratio",
            "tỉ lệ sắc độ tuyến tính thẻ",
            lambda v: v < 1.15,
            "< 1.15 (sau cân bằng)",
        ),
        (
            "sharpness",
            "độ nét (phương sai Laplacian)",
            lambda v: True,
            "so sánh tương đối",
        ),
    ]


CHECKS_DEPTH = [
    ("fill_center_pct", "% có độ sâu vùng giữa", lambda v: v >= 90, "≥ 90 %"),
    (
        "temporal_std_mm",
        "dao động theo thời gian (trung vị)",
        lambda v: v <= 2.0,
        "≤ 2 mm",
    ),
    (
        "temporal_std_p95_mm",
        "dao động theo thời gian (p95)",
        lambda v: v <= 4.0,
        "≤ 4 mm",
    ),
    ("plane_rms_mm", "độ lệch mặt phẳng vùng đo (RMS)", lambda v: v <= 2.0, "≤ 2 mm"),
    ("plane_p99_mm", "độ lệch mặt phẳng, p99", lambda v: v <= 5.0, "≤ 5 mm"),
    (
        "plane_bowl_mm",
        "độ lõm (+) / lồi (−) tâm → mép vùng đo",
        lambda v: abs(v) <= 3.0,
        "|.| ≤ 3 mm",
    ),
    ("flying_pct", "% điểm bay", lambda v: v <= 0.5, "≤ 0.5 %"),
]


class Quality(Node):
    def __init__(self):
        super().__init__("image_quality")
        self.declare_parameter("color_topics", ["/camera/color/image_raw"])
        self.declare_parameter("depth_topics", ["/camera/depth/image_raw"])
        self.declare_parameter("info_topic", "/camera/color/camera_info")
        self.declare_parameter("frames", 30)
        self.declare_parameter("roi", [280, 200, 360, 280])
        self.declare_parameter("ref_roi", [0, 0, 0, 0])
        self.declare_parameter("ref_target", WHITE_CARD_SRGB)
        self.n = int(self.get_parameter("frames").value)
        self.K = None
        self.D = None
        self.buf = {}
        self.create_subscription(
            CameraInfo,
            self.get_parameter("info_topic").value,
            self.on_info,
            qos_profile_sensor_data,
        )
        for t in self._list_param("color_topics"):
            self.buf[t] = ("color", [])
            self.create_subscription(
                Image, t, lambda m, t=t: self.on_img(t, m), qos_profile_sensor_data
            )
        for t in self._list_param("depth_topics"):
            self.buf[t] = ("depth", [])
            self.create_subscription(
                Image, t, lambda m, t=t: self.on_img(t, m), qos_profile_sensor_data
            )

    def _list_param(self, name):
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
        lst.append(
            image_to_numpy(m)
            if kind == "color" or m.encoding.lower() in ("16uc1", "mono16")
            else depth_msg_to_m(m)
        )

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


def measure_ref_card(frames, rr):
    """Đo thẻ tham chiếu trên 5 khung cuối bằng trung bình cắt 10% hai đầu (khớp ReferenceNormalizer)."""
    u0, v0, u1, v1 = rr
    h, w = frames[-1].shape[:2]
    if u0 < 0 or v0 < 0 or u1 > w or v1 > h or u1 <= u0 or v1 <= v0:
        return None
    sub = frames[-min(5, len(frames)) :]
    means, stds, sats = [], [], []
    for f in sub:
        patch = f[v0:v1, u0:u1]
        n = patch.shape[0] * patch.shape[1]
        if n < 10:
            continue
        p = np.ascontiguousarray(patch).reshape(-1, 3)
        _, std_c = cv2.meanStdDev(patch)
        stds.append(float(std_c.mean()))
        sats.append(float(100.0 * np.mean(np.any(p >= 248, axis=1))))
        lo, hi = int(0.1 * n), max(int(0.1 * n) + 1, int(0.9 * n))
        kth = (lo, hi - 1) if hi - 1 > lo else lo
        means.append(np.partition(p, kth, axis=0)[lo:hi].mean(axis=0, dtype=np.float64))
    if not means:
        return None
    bgr = np.mean(means, axis=0)
    m_lin = np.maximum(_srgb_to_lin(bgr / 255.0), 1e-6)
    chroma = float(m_lin.max() / m_lin.min())
    return bgr, float(np.mean(stds)), float(np.mean(sats)), chroma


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
    rr = [int(v) for v in node.get_parameter("ref_roi").value]
    ref_target = float(node.get_parameter("ref_target").value)
    checks_color = make_color_checks(ref_target)
    report = {}

    for t, (kind, lst) in node.buf.items():
        name = t.strip("/").replace("/", "_")
        if len(lst) < 3:
            print(f"\n{t}: chỉ nhận {len(lst)} khung, bỏ qua")
            continue
        if kind == "color":
            m = color_metrics(lst)
            if len(rr) == 4 and rr[2] > rr[0] and rr[3] > rr[1]:
                rc = measure_ref_card(lst, rr)
                if rc is None:
                    h, w = lst[-1].shape[:2]
                    print(f"  CẢNH BÁO ({t}): ref_roi {rr} nằm ngoài khung ảnh {w}x{h}")
                else:
                    patch, ref_std, ref_sat, ref_chroma = rc
                    m["ref_bgr"] = [round(float(v), 1) for v in patch]
                    m["ref_level"] = float(patch.mean())
                    m["ref_std"] = ref_std
                    m["ref_sat_pct"] = ref_sat
                    m["ref_chroma_ratio"] = ref_chroma
                    m["ref_cast_pct"] = float(
                        100.0
                        * (patch.max() - patch.min())
                        / max(float(patch.mean()), 1e-6)
                    )
            cv2.imwrite(os.path.join(out_dir, f"{name}.png"), lst[-1])
            checks = checks_color
        else:
            m = depth_metrics(lst, node.K, roi, node.D)
            res = m.pop("_plane_resid", None)
            if res is not None:
                g = np.clip((np.nan_to_num(-res) + 5.0) / 10.0 * 255, 0, 255).astype(
                    np.uint8
                )
                img = cv2.applyColorMap(g, cv2.COLORMAP_JET)
                img[np.isnan(res)] = 0
                cv2.imwrite(
                    os.path.join(out_dir, f"{name}_plane_resid.png"),
                    cv2.resize(img, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST),
                )
            last_m = (
                lst[-1].astype(np.float32) / 1000.0
                if lst[-1].dtype == np.uint16
                else lst[-1]
            )
            cv2.imwrite(os.path.join(out_dir, f"{name}.png"), colorize(last_m))
            np.save(os.path.join(out_dir, f"{name}.npy"), last_m)
            checks = CHECKS_DEPTH

        report[t] = m
        print(f"\n{t} ({len(lst)} khung)")
        for k, label, ok, rule in checks:
            if k in m and isinstance(m[k], float) and np.isfinite(m[k]):
                print(f"  {'✓' if ok(m[k]) else '✗'} {label:42s} {m[k]:8.2f} ({rule})")
        if kind == "color":
            print(f"  trung bình B, G, R = {m['bgr_mean']}")
            if "ref_bgr" in m:
                print(
                    f"  thẻ Trắng lì B, G, R = {m['ref_bgr']} (đích {ref_target:.0f}; "
                    "ván gỗ màu cam làm ám màu cả ảnh cao là bình thường, hãy nhìn dòng thẻ Trắng lì)"
                )

    with open(os.path.join(out_dir, "report.json"), "w", encoding="utf-8") as f:
        json.dump(report, f, ensure_ascii=False, indent=1)
    print(
        f"\nvùng đo mặt phẳng (u0 v0 u1 v1) = {roi}; ảnh mẫu và report.json: {out_dir}"
    )
    stop_spin(ex, th)
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
