"""Kiểm tra luồng ảnh và độ sâu của camera (Phần A).

    ros2 run robot7dof_vision check_depth                      # đo một lần
    ros2 run robot7dof_vision check_depth --ros-args -p mode:=step   # đo chênh lệch với khối cao h

In ra: fps ảnh màu và ảnh độ sâu, độ trễ (giờ hệ thống − stamp), tỉ lệ điểm ảnh có độ sâu,
độ sâu trung vị và dao động tại vùng giữa ảnh (hoặc tại pixel u, v).
Chế độ step đo mặt ván, rồi đo lại khi đặt một khối cao h đã biết dưới vùng đo: hiệu hai lần đo
phải bằng h. Cách này không phụ thuộc vị trí điểm gốc đo sâu bên trong camera.
Ở chế độ step, sau khi đặt khối, một cửa sổ hiện ảnh màu phủ độ sâu để bạn kéo chuột khoanh quanh
khối (select:=true, mặc định); vùng khoanh có lẫn mặt ván cũng được. Mặt ván lấy ở lần đo 1, mặt
trên khối lấy từ các điểm cao hơn mặt ván ở lần đo 2 (đỉnh biểu đồ tần suất). Muốn dùng lại
vùng cũ mà không mở cửa sổ: -p roi:="[u0,v0,u1,v1]". Tắt chọn bằng chuột: -p select:=false (dùng u, v).
"""
import math
import sys
import threading
import time
import warnings

import numpy as np
import cv2

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from .preprocess import correct_depth, inv_offset_from_step
from .ros_utils import depth_msg_to_m, image_to_numpy, spin_in_thread, stamp_s, stop_spin

KEEP_FRAMES = 60   # số khung độ sâu giữ lại mỗi lần đo để tính theo vùng chọn sau
TOL_MM = 3.0


def roi_series_mm(frames, roi):
    """Trung vị độ sâu (mm) trong vùng roi = (u0, v0, u1, v1) của từng khung; bỏ khung thủng > 50 %."""
    u0, v0, u1, v1 = roi
    out = []
    for d in frames:
        patch = d[v0:v1, u0:u1]
        ok = patch[patch > 0]
        if patch.size and ok.size > 0.5 * patch.size:
            out.append(float(np.median(ok)) * (1.0 if d.dtype == np.uint16 else 1000.0))
    return np.array(out)


def top_surface_series_mm(frames, roi, board_mm, min_rise_mm=10.0):
    """Độ sâu mặt trên vật (mm) trong roi của từng khung, khi roi có cả mặt ván lẫn vật.

    Chỉ giữ điểm cao hơn mặt ván trên min_rise_mm; trong số đó lấy đỉnh của biểu đồ tần suất
    (mặt trên phẳng cho một đỉnh nhọn, còn mặt bên và mép vật trải rộng), rồi lấy trung vị các điểm
    cách đỉnh không quá 5 mm. Trả về (dãy độ sâu, tỉ lệ điểm cao hơn mặt ván trung bình)."""
    u0, v0, u1, v1 = roi
    out, frac = [], []
    for d in frames:
        patch = d[v0:v1, u0:u1].astype(np.float32) * (1.0 if d.dtype == np.uint16 else 1000.0)
        ok = patch[patch > 0]
        if not patch.size or ok.size < 0.5 * patch.size:
            continue
        up = ok[ok < board_mm - min_rise_mm]
        frac.append(up.size / ok.size)
        if up.size < 0.05 * ok.size:
            continue
        lo, hi = np.floor(up.min()), np.ceil(up.max()) + 1
        hist, edges = np.histogram(up, bins=np.arange(lo, hi + 1, 1.0))
        peak = edges[np.argmax(hist)] + 0.5
        out.append(float(np.median(up[np.abs(up - peak) <= 5.0])))
    return np.array(out), (float(np.mean(frac)) if frac else 0.0)


def overlay(color_bgr, frames):
    """Ảnh màu phủ bản đồ độ sâu (trung vị theo thời gian) để thấy rõ mặt trên của khối."""
    st = np.stack(frames[-15:]).astype(np.float32)
    if frames[-1].dtype == np.uint16:
        st /= 1000.0
    cnt = np.count_nonzero(st > 0, axis=0)
    st[st <= 0] = np.nan
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)
        d = np.nan_to_num(np.nanmedian(st, axis=0))   # trung vị các khung có độ sâu
    d[cnt < 0.2 * st.shape[0]] = 0                     # chỉ tô đen chỗ gần như luôn thủng
    valid = d > 0
    if not valid.any():
        return color_bgr
    lo, hi = np.percentile(d[valid], [2, 98])
    g = np.clip((d - lo) / max(hi - lo, 1e-3) * 255, 0, 255).astype(np.uint8)
    cm = cv2.applyColorMap(255 - g, cv2.COLORMAP_JET)
    cm[~valid] = 0
    if color_bgr is None or color_bgr.shape[:2] != d.shape:
        return cm
    return cv2.addWeighted(color_bgr, 0.5, cm, 0.5, 0)


def select_roi(img):
    win = "Khoanh quanh khoi (co lan mat van cung duoc), Enter xac nhan, c huy"
    x, y, w, h = cv2.selectROI(win, img, showCrosshair=True)
    cv2.destroyWindow(win)
    cv2.waitKey(1)
    if w < 4 or h < 4:
        return None
    return (x, y, x + w, y + h)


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
        self.declare_parameter("select", True)                 # step: chọn vùng bằng chuột
        self.declare_parameter("roi", [0, 0, 0, 0])            # u0 v0 u1 v1 cố định (bỏ qua cửa sổ)
        self.frames = []
        self.last_color = None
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
                self.last_color = msg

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
            self.frames.append(np.clip(np.rint(d * 1000.0), 0, 65535).astype(np.uint16))   # mm: nhẹ bộ nhớ
            if len(self.frames) > KEEP_FRAMES:
                self.frames.pop(0)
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
            self.fill_c, self.band, self.frames = [], None, []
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


def color_image(msg):
    try:
        return image_to_numpy(msg) if msg is not None else None
    except Exception:  # noqa: BLE001 - định dạng lạ thì chỉ hiện bản đồ độ sâu
        return None


def step(node):
    roi = [int(v) for v in node.get_parameter("roi").value]
    fixed = len(roi) == 4 and roi[2] > roi[0] and roi[3] > roi[1]
    use_gui = bool(node.get_parameter("select").value) and not fixed
    where = "vùng sẽ đặt khối" if (use_gui or fixed) else "vùng quanh điểm (u, v)"
    input(f"Bước 1: để trống {where} (thấy mặt ván), Enter để đo ...")
    a_run = node.run()
    with node.lock:
        fa = list(node.frames)
    input("\nBước 2: đặt khối cao h đã biết, mặt trên phẳng, vào vùng đo, Enter để đo ...")
    b_run = node.run()
    with node.lock:
        fb, cmsg = list(node.frames), node.last_color
    if use_gui and fb:
        try:
            r = select_roi(overlay(color_image(cmsg), fb))
        except cv2.error as e:
            print(f"không mở được cửa sổ chọn vùng ({e.__class__.__name__}); dùng u, v")
            r = None
        if r is None:
            print("chưa chọn vùng: dùng vùng quanh (u, v)")
        else:
            roi, fixed = list(r), True
            print(f"vùng đo đã chọn: u0 v0 u1 v1 = {roi}  "
                  f"(dùng lại: -p roi:=\"[{roi[0]},{roi[1]},{roi[2]},{roi[3]}]\")")
    if fixed:
        sa = roi_series_mm(fa, roi)
        if sa.size == 0:
            print("vùng chọn không có độ sâu hợp lệ ở lần đo mặt ván (thủng ảnh độ sâu?)")
            a = b = float("nan")
        else:
            a = float(np.median(sa))
            u0, v0, u1, v1 = roi
            vf = [np.count_nonzero(d[v0:v1, u0:u1] > 0) / max(d[v0:v1, u0:u1].size, 1) for d in fb]
            print(f"tỉ lệ điểm có độ sâu trong vùng chọn khi có khối: TB {100 * np.mean(vf):.0f} %, "
                  f"thấp nhất {100 * np.min(vf):.0f} %")
            sb, frac = top_surface_series_mm(fb, roi, a)
            print(f"mặt ván: {a:.1f} mm (dao động {sa.std():.2f}), {sa.size} khung")
            print(f"phần vùng chọn cao hơn mặt ván > 10 mm: {100 * frac:.0f} %")
            if sb.size == 0:
                print("✗ không thấy vật cao hơn mặt ván trong vùng chọn: khối có nằm trong vùng không?")
                b = float("nan")
            else:
                b = float(np.median(sb))
                print(f"mặt trên khối: {b:.1f} mm (dao động {sb.std():.2f}), {sb.size} khung")
    else:
        a, b = a_run, b_run
    h = float(input("\nNhập chiều cao thật h (mm, đo bằng thước kẹp): ").replace(",", "."))
    if math.isfinite(a) and math.isfinite(b):
        m = a - b
        print(f"\nchênh lệch đo được {m:.1f} mm, thật {h:.1f} mm -> sai số {m - h:+.1f} mm "
              f"({'✓ đạt' if abs(m - h) <= TOL_MM else '✗ vượt'} ±{TOL_MM:.0f} mm)")
        c = inv_offset_from_step(a / 1000, b / 1000, h / 1000)
        if math.isfinite(c):
            zb = float(correct_depth(np.array([a / 1000], np.float32), c)[0]) * 1000
            print(f"hệ số hiệu chỉnh để chênh lệch đúng bằng h: inv_offset = {c:.4f} 1/m "
                  f"(mặt ván sau hiệu chỉnh {zb:.0f} mm; so với thước từ camera xuống ván)")
            print("  đo trên topic đã hiệu chỉnh thì số này là phần còn thiếu: cộng vào inv_offset đang dùng")


def main(args=None):
    rclpy.init(args=args)
    node = CheckDepth()
    ex, th = spin_in_thread(node)
    try:
        if node.get_parameter("mode").value == "step":
            step(node)
        else:
            node.run()
    finally:
        stop_spin(ex, th)
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
