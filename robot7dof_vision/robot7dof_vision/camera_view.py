"""Giao diện xem camera: 4 ô ảnh (màu gốc, màu đã chuẩn hóa, độ sâu gốc, độ sâu đã lọc).

    ros2 run robot7dof_vision camera_view
    ros2 run robot7dof_vision camera_view --ros-args -p scale:=0.75     # màn hình nhỏ

Rê chuột lên bất kỳ ô nào: hiện pixel (u, v), độ sâu gốc và đã lọc (mm), chiều cao so với mặt ván,
màu B G R, điểm 3D trong hệ quang học (đã khử méo ống kính) và trong hệ world (khi đã có TF từ Phần B).
Ô độ sâu tô màu theo chiều cao so với mặt ván (0–150 mm), nên vật nổi hẳn lên; phím d đổi sang tô theo
khoảng cách tới camera.

Phím: q/Esc thoát · s chụp (4 ảnh PNG + độ sâu .npy vào ~/.ros/robot7dof_vision/snap_<giờ>/)
      d đổi kiểu tô độ sâu · p dừng/chạy hình · g bật/tắt lưới 50 px · o bật/tắt vật cản và vật gắp (YOLO)
      h ẩn/hiện hướng dẫn
Chữ trên ảnh không dấu vì OpenCV không vẽ được tiếng Việt có dấu.
"""
import datetime
import json
import os
import sys
import threading
import time

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from .ros_utils import DATA_DIR, camera_info_KD, color_view, depth16_view, spin_in_thread, stop_spin
from .vision_core import deproject

W, H = 640, 480
PANELS = [("color", "Mau goc"), ("enhanced", "Mau da chuan hoa"),
          ("depth", "Do sau goc"), ("filtered", "Do sau da loc")]
HEIGHT_RANGE_MM = 150.0
BAR = 30          # thanh trạng thái dưới cùng (px)


# ----------------------------------------------------------------------------- vẽ (không cần ROS)
def board_depth_m(d):
    """Độ sâu mặt ván: trung vị vùng giữa ảnh (mặt ván chiếm đa số)."""
    h, w = d.shape
    c = d[h // 4:3 * h // 4, w // 4:3 * w // 4]
    v = c[c > 0]
    return float(np.median(v)) if v.size else float("nan")


def colorize_depth(d, mode="height", board_m=None, rng=(0.45, 0.80)):
    """height: tô theo chiều cao so với mặt ván 0–150 mm (xanh = mặt ván, đỏ = cao); range: theo khoảng cách."""
    v = d > 0
    if mode == "height" and board_m and np.isfinite(board_m):
        x = (board_m - d) * 1000.0 / HEIGHT_RANGE_MM
    else:
        x = (rng[1] - d) / (rng[1] - rng[0])
    g = np.clip(x * 255.0, 0, 255).astype(np.uint8)
    out = cv2.applyColorMap(g, cv2.COLORMAP_TURBO)
    out[~v] = 0
    return out


def fit(img):
    """Đưa ảnh về đúng ô 640x480 (ảnh 1280x720, ảnh độ sâu chưa căn 640x400 ...)."""
    if img is None:
        out = np.full((H, W, 3), 40, np.uint8)
        cv2.putText(out, "chua co anh", (230, 245), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (200, 200, 200), 2)
        return out, 1.0, 1.0
    h, w = img.shape[:2]
    if (w, h) == (W, H):
        return img, 1.0, 1.0
    return cv2.resize(img, (W, H), interpolation=cv2.INTER_NEAREST), w / W, h / H


def label(img, text, org, scale=0.5, color=(255, 255, 255)):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)


def height_legend(img, mode, board_m):
    x0, y0, w, h = W - 30, 40, 14, 200
    bar = cv2.applyColorMap(np.linspace(255, 0, h).astype(np.uint8).reshape(-1, 1), cv2.COLORMAP_TURBO)
    img[y0:y0 + h, x0:x0 + w] = cv2.resize(bar, (w, h))
    if mode == "height" and board_m and np.isfinite(board_m):
        top, bot = f"{HEIGHT_RANGE_MM:.0f}mm", "0 (van)"
    else:
        top, bot = "450mm", "800mm"
    label(img, top, (x0 - 52, y0 + 10), 0.4)
    label(img, bot, (x0 - 58, y0 + h), 0.4)


def compose(frames, mode="height", grid=False, ref_roi=None, help_on=True, sizes=None):
    """frames: dict tên -> ảnh gốc (màu BGR uint8 hoặc độ sâu m, cỡ bất kỳ). Mỗi ô 640x480.
    Trả về (ảnh ghép, độ sâu mặt ván)."""
    small = {k: fit(v)[0] if v is not None else None for k, v in frames.items()}   # thu nhỏ trước: nhanh
    base = small.get("filtered")
    if base is None:
        base = small.get("depth")
    board = board_depth_m(base) if base is not None else float("nan")
    tiles = []
    for key, title in PANELS:
        img = small.get(key)
        if img is not None and img.ndim == 2:
            img = colorize_depth(img, mode, board)
        tile = fit(img)[0].copy()
        if grid:
            tile[::50, :] = (tile[::50, :] * 0.5 + 60).astype(np.uint8)
            tile[:, ::50] = (tile[:, ::50] * 0.5 + 60).astype(np.uint8)
        src = frames.get(key)
        sz = (sizes or {}).get(key) or (None if src is None else (src.shape[1], src.shape[0]))
        if ref_roi and key in ("color", "enhanced") and sz is not None:
            sx, sy = sz[0] / W, sz[1] / H
            u0, v0, u1, v1 = ref_roi
            cv2.rectangle(tile, (int(u0 / sx), int(v0 / sy)), (int(u1 / sx), int(v1 / sy)), (0, 255, 255), 1)
        if key in ("depth", "filtered") and src is not None:
            height_legend(tile, mode, board)
        if sz is not None:
            title += f"  {sz[0]}x{sz[1]}"
        label(tile, title, (10, 22), 0.6)
        tiles.append(tile)
    bar = np.full((BAR, 2 * W, 3), 30, np.uint8)
    if help_on:
        cv2.putText(bar, "q thoat | s chup | d kieu do sau | p dung | g luoi | o vat can+vat gap | h huong dan", (2 * W - 640, 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (180, 255, 180), 1, cv2.LINE_AA)
    out = np.vstack([np.hstack(tiles[:2]), np.hstack(tiles[2:]), bar])
    return out, board




def draw_obstacles(img, data, sizes):
    """Vẽ vật cản (đa giác mặt trên + nhãn) lên ô ảnh màu, ảnh màu đã chuẩn hóa và ảnh độ sâu đã lọc."""
    if not data:
        return
    for key, (ox, oy) in (("color", (0, 0)), ("enhanced", (W, 0)), ("filtered", (W, H))):
        sz = sizes.get(key)
        if not sz:
            continue
        sx, sy = W / sz[0], H / sz[1]
        for o in data.get("obstacles", []):
            pts = np.array([[ox + u * sx, oy + v * sy] for u, v in o["poly_px"]], np.int32)
            c = (60, 60, 255) if o.get("touches_edge") else (0, 160, 255)
            foot = o.get("foot_px") or []
            if len(foot) == 4:
                # đáy (trên mặt ván) nét đậm, mặt trên nét mảnh + 4 cạnh đứng: vật cao trông "lệch" so với vết
                # trên ván là do phối cảnh của mặt trên, khối 3D vẫn đúng chỗ
                fp = np.array([[ox + u * sx, oy + v * sy] for u, v in foot], np.int32)
                cv2.polylines(img, [fp], True, c, 2, cv2.LINE_AA)
                cv2.polylines(img, [pts], True, c, 1, cv2.LINE_AA)
                for a_, b_ in zip(fp, pts):
                    cv2.line(img, tuple(int(t) for t in a_), tuple(int(t) for t in b_), c, 1, cv2.LINE_AA)
            else:
                cv2.polylines(img, [pts], True, c, 2, cv2.LINE_AA)
            s = o["size_mm"]
            txt = f"{o['id']} {s[0]:.0f}x{s[1]:.0f}x{s[2]:.0f} {o['yaw_deg']:+.0f}d"
            if o.get("touches_edge"):
                txt += " (mep)"
            x0, y0 = pts[:, 0].min(), max(pts[:, 1].min() - 6, oy + 14)
            label(img, txt, (int(x0), int(y0)), 0.45, c)


def draw_targets_view(img, data, sizes):
    """Vẽ vật gắp (/targets/json của yolo_detector) lên ô ảnh màu đã chuẩn hóa và ô độ sâu đã lọc."""
    from .yolo_detector import draw_targets
    tg = data.get("targets", []) if data else []
    for key, off in (("enhanced", (W, 0)), ("filtered", (W, H))):
        sz = sizes.get(key)
        if sz and tg:
            draw_targets(img, tg, (W / sz[0], H / sz[1]), off)


def status_text(img, text):
    """Dòng trạng thái ở thanh dưới cùng."""
    cv2.putText(img, text, (10, 2 * H + 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 160), 1, cv2.LINE_AA)


def src_px(size, ut, vt):
    """Tọa độ ô (640x480) -> tọa độ trên ảnh gốc cỡ size = (w, h)."""
    w, h = size
    return min(int(ut * w / W), w - 1), min(int(vt * h / H), h - 1)


def probe(frames, ut, vt, K, D, board_m, T_world_opt=None, sizes=None, getter=None):
    """Các dòng thông tin tại vị trí (ut, vt) của ô 640x480, đọc trên ảnh gốc từng luồng.
    frames: ảnh (gốc hoặc đã thu nhỏ); sizes: cỡ ảnh gốc; getter(key, u, v): giá trị trên ảnh gốc."""
    sizes = sizes or {k: (v.shape[1], v.shape[0]) for k, v in frames.items()}

    def val(key, u, v):
        if getter is not None:
            x = getter(key, u, v)
            if x is not None:
                return x
        img = frames[key]
        if (img.shape[1], img.shape[0]) == sizes[key]:
            return img[v, u]
        return img[src_px((img.shape[1], img.shape[0]), u * W / sizes[key][0], v * H / sizes[key][1])[::-1]]

    has = lambda k: k in frames and frames[k] is not None  # noqa: E731
    if has("color"):
        uc, vc = src_px(sizes["color"], ut, vt)
        lines = [f"u={uc} v={vc} (anh {sizes['color'][0]}x{sizes['color'][1]})"]
        b, g, r = (int(x) for x in val("color", uc, vc))
        lines.append(f"mau goc BGR {b} {g} {r}")
    else:
        uc, vc = ut, vt
        lines = [f"u={ut} v={vt}"]
    if has("enhanced"):
        ue, ve = src_px(sizes["enhanced"], ut, vt)
        x = val("enhanced", ue, ve)
        b, g, r = (int(x[0]), int(x[1]), int(x[2]))
        lines.append(f"da chuan hoa BGR {b} {g} {r}")
    zf = None
    for key, name in (("depth", "sau goc"), ("filtered", "sau da loc")):
        if not has(key):
            continue
        ud, vd = src_px(sizes[key], ut, vt)
        x = val(key, ud, vd)
        z = float(x) / 1000.0 if np.asarray(x).dtype == np.uint16 else float(x)
        aligned = not has("color") or sizes[key] == sizes["color"]
        lines.append((f"{name} {z * 1000:.0f} mm" if z > 0 else f"{name}: khong co") +
                     ("" if aligned else " (chua can theo anh mau)"))
        if z > 0 and aligned and (key == "filtered" or zf is None):
            zf = z
    if zf is not None:
        if board_m and np.isfinite(board_m):
            lines.append(f"cao hon mat van {(board_m - zf) * 1000:.0f} mm")
        if K is not None:
            p = deproject(uc, vc, zf, K, D if D is not None else np.zeros(5))
            lines.append(f"he quang hoc x {p[0]*1000:.0f} y {p[1]*1000:.0f} z {p[2]*1000:.0f} mm")
            if T_world_opt is not None:
                w = T_world_opt @ np.append(p, 1.0)
                lines.append(f"he world x {w[0]*1000:.0f} y {w[1]*1000:.0f} z {w[2]*1000:.0f} mm")
    return lines


def draw_probe(img, lines, x, y):
    w = 12 + 8 * max(len(s) for s in lines)
    h = 20 * len(lines) + 8
    x = min(x + 15, 2 * W - w - 2)
    y = min(y + 15, 2 * H - h - 2)
    roi = img[y:y + h, x:x + w]
    img[y:y + h, x:x + w] = (roi * 0.35).astype(np.uint8)
    for i, s in enumerate(lines):
        label(img, s, (x + 6, y + 20 * (i + 1)), 0.5)


# ----------------------------------------------------------------------------- node
class CameraView(Node):
    def __init__(self):
        super().__init__("camera_view")
        self.declare_parameter("color_topic", "/camera/color/image_raw")
        self.declare_parameter("enhanced_topic", "/camera/color_enhanced/image_raw")
        self.declare_parameter("depth_topic", "/camera/depth/image_raw")
        self.declare_parameter("filtered_topic", "/camera/depth_filtered/image_raw")
        self.declare_parameter("info_topic", "/camera/color/camera_info")
        # khung mảng giấy: đọc thẳng tham số ref_roi, ref_roi_size của node color_enhance đang chạy
        self.declare_parameter("enhance_node", "/color_enhance")
        self.declare_parameter("scale", 1.0)
        self.declare_parameter("world_frame", "world")
        self.lock = threading.Lock()
        self.msgs = {}
        self.stamps = {k: [] for k, _ in PANELS}
        self.K = self.D = None
        self.optical_frame = None
        self.cache = {}
        self.ref_roi = None            # (u0, v0, u1, v1, w, h) theo color_enhance
        from rcl_interfaces.srv import GetParameters
        self._GetParameters = GetParameters
        self.param_cli = self.create_client(GetParameters,
                                            self.get_parameter("enhance_node").value.rstrip("/") + "/get_parameters")
        self.create_timer(2.0, self.poll_ref_roi)
        self.obstacles = None          # (thời điểm nhận, dict) từ /obstacles/json
        self.create_subscription(String, "/obstacles/json", self.on_obstacles, 10)
        self.targets = None            # (thời điểm nhận, dict) từ /targets/json
        self.create_subscription(String, "/targets/json", self.on_targets, 10)
        for key, _ in PANELS:
            self.create_subscription(Image, self.get_parameter(f"{key}_topic").value,
                                     lambda m, k=key: self.on_img(k, m), qos_profile_sensor_data)
        self.create_subscription(CameraInfo, self.get_parameter("info_topic").value, self.on_info,
                                 qos_profile_sensor_data)
        self.tf_buffer = None
        try:
            import tf2_ros
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        except Exception:  # noqa: BLE001 - không có tf2 thì bỏ tọa độ world
            pass

    def on_targets(self, msg):
        try:
            self.targets = (time.monotonic(), json.loads(msg.data))
        except ValueError:
            pass

    def on_obstacles(self, msg):
        try:
            self.obstacles = (time.monotonic(), json.loads(msg.data))
        except ValueError:
            pass

    def poll_ref_roi(self):
        if not self.param_cli.service_is_ready():
            self.ref_roi = None
            return
        req = self._GetParameters.Request()
        req.names = ["ref_roi", "ref_roi_size"]
        fut = self.param_cli.call_async(req)

        def done(f):
            try:
                v = f.result().values
                roi = list(v[0].integer_array_value)
                size = list(v[1].integer_array_value) if len(v) > 1 else []
                ok = len(roi) == 4 and roi[2] > roi[0] and roi[3] > roi[1]
                self.ref_roi = (tuple(roi) + (tuple(size) if len(size) == 2 else (0, 0))) if ok else None
            except Exception:  # noqa: BLE001 - node chưa sẵn sàng
                self.ref_roi = None

        fut.add_done_callback(done)

    def on_img(self, key, msg):
        with self.lock:
            self.msgs[key] = msg
            s = self.stamps[key]
            s.append(time.monotonic())
            if len(s) > 60:
                s.pop(0)

    def on_info(self, msg):
        if self.K is None:
            self.K, self.D = camera_info_KD(msg)
            self.optical_frame = msg.header.frame_id or "camera_color_optical_frame"

    def snapshot(self):
        """Ảnh mới nhất của từng luồng. Chỉ giải mã khung mới, và thu về cỡ ô 640x480 ngay khi đọc
        (ảnh 1280x720 giải mã đầy đủ ở 30 Hz cho 4 ô sẽ chiếm cả một nhân CPU)."""
        with self.lock:
            msgs = dict(self.msgs)
        for key, m in msgs.items():
            if self.cache.get(key, (None,))[0] is m:
                continue
            try:
                if key in ("depth", "filtered"):
                    full = depth16_view(m)
                else:
                    full, enc = color_view(m)
                    if enc == "rgb8":
                        full = full[:, :, ::-1]
                h, w = full.shape[:2]
                small = full if (w, h) == (W, H) else cv2.resize(np.ascontiguousarray(full), (W, H),
                                                                  interpolation=cv2.INTER_NEAREST)
                if small.ndim == 2:
                    small = small.astype(np.float32) / 1000.0
                self.cache[key] = (m, small, (w, h), full)
            except Exception:  # noqa: BLE001 - định dạng lạ: bỏ ô đó
                pass
        return {k: v[1] for k, v in self.cache.items()}, {k: v[2] for k, v in self.cache.items()}

    def full_value(self, key, u, v):
        """Giá trị trên ảnh gốc tại (u, v) (đọc thẳng bộ đệm msg, không giải mã cả ảnh)."""
        c = self.cache.get(key)
        if c is None:
            return None
        full = c[3]
        if 0 <= v < full.shape[0] and 0 <= u < full.shape[1]:
            return full[v, u]
        return None

    def fps(self, key):
        with self.lock:
            s = list(self.stamps[key])
        if len(s) < 2 or time.monotonic() - s[-1] > 1.0:
            return 0.0
        return (len(s) - 1) / (s[-1] - s[0])

    def world_T(self):
        if self.tf_buffer is None or self.optical_frame is None:
            return None
        from rclpy.time import Time
        from .geometry import tf_msg_to_T
        try:
            tf = self.tf_buffer.lookup_transform(self.get_parameter("world_frame").value, self.optical_frame,
                                                 Time())
            return tf_msg_to_T(tf.transform)
        except Exception:  # noqa: BLE001 - chưa có TF (chưa hiệu chuẩn Phần B)
            return None


def save_snapshot(frames, composed):
    out = os.path.join(DATA_DIR, f"snap_{datetime.datetime.now():%Y%m%d_%H%M%S}")
    os.makedirs(out, exist_ok=True)
    cv2.imwrite(os.path.join(out, "view.png"), composed)
    for key, img in frames.items():                      # ảnh gốc đủ độ phân giải
        img = np.ascontiguousarray(img)
        if img.ndim == 2:
            mm = img if img.dtype == np.uint16 else np.clip(img * 1000, 0, 65535).astype(np.uint16)
            np.save(os.path.join(out, f"{key}.npy"), mm.astype(np.float32) / 1000.0)
            cv2.imwrite(os.path.join(out, f"{key}.png"), mm)
        else:
            cv2.imwrite(os.path.join(out, f"{key}.png"), img)
    return out


def main(args=None):
    rclpy.init(args=args)
    node = CameraView()
    ex, th = spin_in_thread(node)
    win = "robot7dof camera (q de thoat)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    scale = float(node.get_parameter("scale").value)
    cv2.resizeWindow(win, int(2 * W * scale), int((2 * H + BAR) * scale))
    mouse = {"x": -1, "y": -1}

    def on_mouse(event, x, y, flags, param):
        mouse["x"], mouse["y"] = x, y

    cv2.setMouseCallback(win, on_mouse)
    mode, grid, paused, help_on, show_obs = "height", False, False, True, True
    frames, sizes, T_w, t_tf = {}, {}, None, 0.0
    print(__doc__.split("Phím:")[0].strip().splitlines()[0])
    try:
        while rclpy.ok():
            if not paused:
                frames, sizes = node.snapshot()
            if time.time() - t_tf > 1.0:
                T_w, t_tf = node.world_T(), time.time()
            rr = node.ref_roi
            csz = sizes.get("color") or sizes.get("enhanced")
            # chỉ vẽ khi ref_roi chọn đúng trên ảnh cỡ đang chạy (ref_roi_size [0,0] = không ghi cỡ)
            ref_roi = rr[:4] if rr and (rr[4:] in ((0, 0), tuple(csz or ()))) else None
            img, board = compose(frames, mode, grid, ref_roi, help_on, sizes)
            if show_obs and node.obstacles and time.monotonic() - node.obstacles[0] < 2.0:
                draw_obstacles(img, node.obstacles[1], sizes)
            if show_obs and node.targets and time.monotonic() - node.targets[0] < 1.0:
                draw_targets_view(img, node.targets[1], sizes)
            if rr and ref_roi is None:
                label(img, f"ref_roi cua color_enhance chon tren anh {rr[4]}x{rr[5]}: chay pick_roi chon lai",
                      (W + 10, 50), 0.5, (0, 200, 255))
            elif rr is None and "enhanced" in frames:
                label(img, "color_enhance chua co ref_roi (anh chua chuan hoa)", (W + 10, 50), 0.5, (0, 200, 255))
            status = "  ".join(f"{k} {node.fps(k):4.1f}fps" for k, _ in PANELS)
            status += f"   mat van {board * 1000:.0f} mm" if np.isfinite(board) else ""
            status += "   [DUNG HINH]" if paused else ""
            status_text(img, status)
            x, y = mouse["x"], mouse["y"]
            if 0 <= x < 2 * W and 0 <= y < 2 * H:
                u, v = x % W, y % H
                for dx in (0, W):
                    for dy in (0, H):
                        cv2.drawMarker(img, (u + dx, v + dy), (255, 255, 255), cv2.MARKER_CROSS, 14, 1)
                draw_probe(img, probe(frames, u, v, node.K, node.D, board, T_w, sizes,
                                      lambda k, uu, vv: node.full_value(k, uu, vv)), x, y)
            cv2.imshow(win, img)
            k = cv2.waitKey(30) & 0xFF
            if k in (ord("q"), 27) or cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1:
                break
            if k == ord("s") and frames:
                full = {k: c[3] for k, c in node.cache.items()}
                print(f"đã lưu: {save_snapshot(full, img)}")
            elif k == ord("d"):
                mode = "range" if mode == "height" else "height"
            elif k == ord("p"):
                paused = not paused
            elif k == ord("g"):
                grid = not grid
            elif k == ord("h"):
                help_on = not help_on
            elif k == ord("o"):
                show_obs = not show_obs
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        stop_spin(ex, th)
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
