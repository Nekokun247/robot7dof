"""Node nhận dạng vật gắp bằng YOLO-seg + đo bằng độ sâu (giai đoạn 6, phần YOLO bước 9–10).

    ros2 run robot7dof_vision yolo_detector --ros-args -p model:=$HOME/.ros/robot7dof_vision/yolo/best.pt
    ros2 launch robot7dof_vision camera.launch.py yolo:=true            # model mặc định: xem tham số model

Cần ultralytics + PyTorch có CUDA trong ~/venvs/yolo (tài liệu YOLO bước 3). Node tự tìm môi trường ảo này
(yolo_env.py), không cần activate; môi trường ảo ở chỗ khác: đặt YOLO_VENV=<đường dẫn>.

Vào:  /camera/color_enhanced/image_raw   ảnh màu đã chuẩn hóa (đúng ảnh dùng để chụp tập huấn luyện)
      /camera/depth_filtered/image_raw   độ sâu đã căn theo ảnh màu và đã lọc (16UC1, mm)
      /camera/depth_filtered/camera_info thông số nội của ảnh màu (cùng lưới với ảnh độ sâu đã căn)
Ra:   /targets/json     std_msgs/String {"stamp", "frame_id", "infer_ms", "targets": [{name, conf, ok, graspable,
                        top_center_cam_m, size_mm (dài, rộng, cao), yaw_deg, R_cam, poly_px, ...}]}
      /targets/markers  visualization_msgs/MarkerArray để xem trong RViz
      /targets/debug    bgr8: ảnh màu vẽ viền + số đo (chỉ phát khi có node nhận)
Tất cả trong hệ quang học ảnh màu. Sang hệ world: sau Phần B, dùng TF.
Mặt ván lấy từ ảnh nền (capture_background) nếu có, nếu không thì khớp tại chỗ quanh từng vật.
obstacle_detector đọc /targets/json để không coi vật gắp là vật cản.
"""
import json
import os
import threading
import time
from collections import deque

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from .geometry import R_to_quat
from .obstacles import Background, pixel_rays
from .ros_utils import DATA_DIR, array_to_msg, camera_info_KD, color_view, depth16_view
from .targets import Target, TargetMeasurer, TargetParams, rasterize
from .yolo_env import import_yolo

LATEST_ONLY = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
PALETTE = [(80, 200, 255), (255, 170, 40), (120, 255, 120), (255, 90, 200), (90, 90, 255), (255, 255, 90)]
YOLO_DIR = os.path.join(DATA_DIR, "yolo")


def default_model():
    """~/.ros/robot7dof_vision/yolo/best.engine nếu có (TensorRT, nhanh nhất), không thì best.pt."""
    for f in ("best.engine", "best.pt", "best.onnx"):
        p = os.path.join(YOLO_DIR, f)
        if os.path.isfile(p):
            return p
    return os.path.join(YOLO_DIR, "best.pt")


def stamp_s(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


class YoloDetector(Node):
    def __init__(self):
        super().__init__("yolo_detector")
        self.declare_parameter("model", "")                 # trống = default_model()
        self.declare_parameter("imgsz", 1280)
        self.declare_parameter("conf", 0.5)
        self.declare_parameter("iou", 0.5)
        self.declare_parameter("device", "0")               # "0" = GPU đầu tiên, "cpu" = CPU
        self.declare_parameter("half", True)                # FP16 trên GPU (.pt); .engine đã tự mang
        self.declare_parameter("rate_hz", 15.0)             # trần tần số chạy (0 = nhanh nhất có thể)
        self.declare_parameter("max_dt_s", 0.1)             # lệch thời gian tối đa giữa ảnh màu và độ sâu
        self.declare_parameter("color_topic", "/camera/color_enhanced/image_raw")
        self.declare_parameter("depth_topic", "/camera/depth_filtered/image_raw")
        self.declare_parameter("info_topic", "/camera/depth_filtered/camera_info")
        self.declare_parameter("background_file", "")       # trống = background_<w>x<h>.npz nếu có
        self.declare_parameter("use_background", True)
        for k, v in TargetParams().__dict__.items():
            self.declare_parameter(k, v)

        self.pub_json = self.create_publisher(String, "/targets/json", 10)
        self.pub_mk = self.create_publisher(MarkerArray, "/targets/markers", 10)
        self.pub_dbg = self.create_publisher(Image, "/targets/debug", qos_profile_sensor_data)
        self.lock = threading.Lock()
        self.color = None
        self.depths = deque(maxlen=6)
        self.info = None
        self.new_color = threading.Event()
        self.model = None
        self.measurer = None
        self.stats = {"n": 0, "infer": [], "measure": [], "no_depth": 0}
        self.create_subscription(Image, self.get_parameter("color_topic").value, self.on_color, LATEST_ONLY)
        self.create_subscription(Image, self.get_parameter("depth_topic").value, self.on_depth,
                                 qos_profile_sensor_data)
        self.create_subscription(CameraInfo, self.get_parameter("info_topic").value, self.on_info,
                                 qos_profile_sensor_data)
        self.create_timer(10.0, self.report)
        self.load_model()
        self.running = True
        self.worker = threading.Thread(target=self.loop, daemon=True)
        self.worker.start()

    # ------------------------------------------------------------------ nạp mô hình
    def load_model(self):
        path = self.get_parameter("model").value or default_model()
        if not os.path.isfile(path):
            self.get_logger().error(f"không thấy mô hình {path}: chép best.pt vào {YOLO_DIR}/ hoặc truyền -p model:=...")
            raise SystemExit(1)
        try:
            YOLO = import_yolo()
        except ImportError as e:
            self.get_logger().error(str(e))
            raise SystemExit(1)
        self.model = YOLO(path, task="segment")
        self.model_path = path
        dev = str(self.get_parameter("device").value)
        imgsz = int(self.get_parameter("imgsz").value)
        t0 = time.perf_counter()
        warm = np.zeros((720, 1280, 3), np.uint8)
        self.predict(warm)                                  # lần đầu chậm (nạp CUDA): làm trước
        self.get_logger().info(f"mô hình {path}, lớp {self.model.names}, imgsz {imgsz}, thiết bị {dev}; "
                               f"khởi động {1000 * (time.perf_counter() - t0):.0f} ms")

    def predict(self, bgr):
        dev = str(self.get_parameter("device").value)
        half = bool(self.get_parameter("half").value) and dev != "cpu" and self.model_path.endswith(".pt")
        return self.model.predict(bgr, imgsz=int(self.get_parameter("imgsz").value),
                                  conf=float(self.get_parameter("conf").value),
                                  iou=float(self.get_parameter("iou").value), device=dev, half=half,
                                  retina_masks=True, verbose=False)[0]

    # ------------------------------------------------------------------ nhận ảnh
    def on_color(self, msg):
        with self.lock:
            self.color = msg
        self.new_color.set()

    def on_depth(self, msg):
        with self.lock:
            self.depths.append(msg)

    def on_info(self, msg):
        if self.info is None:
            self.info = msg

    def pair(self, color):
        """Ảnh độ sâu gần thời điểm ảnh màu nhất (trong max_dt_s)."""
        t = stamp_s(color.header)
        with self.lock:
            ds = list(self.depths)
        if not ds:
            return None
        best = min(ds, key=lambda d: abs(stamp_s(d.header) - t))
        if abs(stamp_s(best.header) - t) > float(self.get_parameter("max_dt_s").value):
            return None
        if (best.width, best.height) != (color.width, color.height):
            self.get_logger().error(f"ảnh độ sâu {best.width}x{best.height} khác ảnh màu {color.width}x{color.height}:"
                                    " depth_filter phải căn độ sâu theo ảnh màu", throttle_duration_sec=10.0)
            return None
        return best

    def setup_measurer(self, w, h):
        if self.info is None:
            return False
        K, D = camera_info_KD(self.info)
        if K[0, 0] <= 0:
            self.get_logger().error("camera_info không có thông số nội", throttle_duration_sec=10.0)
            return False
        plane, bgd = None, None
        if bool(self.get_parameter("use_background").value):
            path = self.get_parameter("background_file").value or os.path.join(DATA_DIR, f"background_{w}x{h}.npz")
            if os.path.isfile(path):
                bg = Background.load(path)
                if bg.depth.shape == (h, w) and bg.plane is not None:
                    plane, bgd = bg.plane, bg.depth
                    self.get_logger().info(f"mặt ván lấy từ ảnh nền {path}")
            if plane is None:
                self.get_logger().info("không có ảnh nền hợp lệ: khớp mặt ván tại chỗ quanh từng vật")
        p = TargetParams()
        for k in p.__dict__:
            setattr(p, k, type(getattr(p, k))(self.get_parameter(k).value))
        self.measurer = TargetMeasurer(K, D, pixel_rays((h, w), K, D), plane, p, bgd)
        return True

    # ------------------------------------------------------------------ vòng xử lý
    def loop(self):
        t_last = 0.0
        while self.running and rclpy.ok():
            if not self.new_color.wait(0.5):
                continue
            self.new_color.clear()
            rate = float(self.get_parameter("rate_hz").value)
            if rate > 0 and time.monotonic() - t_last < 1.0 / rate:
                continue
            t_last = time.monotonic()
            with self.lock:
                color = self.color
            try:
                self.process(color)
            except Exception as e:  # noqa: BLE001 - giữ node sống, báo lỗi
                self.get_logger().error(f"lỗi xử lý: {e!r}", throttle_duration_sec=5.0)

    def process(self, cmsg):
        img, enc = color_view(cmsg)
        bgr = np.ascontiguousarray(img[:, :, ::-1]) if enc == "rgb8" else img
        t0 = time.perf_counter()
        r = self.predict(bgr)
        t1 = time.perf_counter()
        dmsg = self.pair(cmsg)
        if self.measurer is None and dmsg is not None:
            self.setup_measurer(cmsg.width, cmsg.height)
        names = r.names
        dets = []
        if r.masks is not None and len(r.masks.xy):
            cls = r.boxes.cls.cpu().numpy().astype(int)
            conf = r.boxes.conf.cpu().numpy()
            dets = [(int(c), names[int(c)], float(s), np.asarray(poly, np.float32))
                    for c, s, poly in zip(cls, conf, r.masks.xy) if len(poly) >= 3]
        targets = []
        if dmsg is None or self.measurer is None:
            self.stats["no_depth"] += 1
            targets = [Target(c, n, s, False, "chưa có ảnh độ sâu khớp thời gian", poly_px=poly.tolist())
                       for c, n, s, poly in dets]
        else:
            depth = depth16_view(dmsg)
            shape = depth.shape
            masks = [rasterize(poly, shape) for *_, poly in dets]
            for i, (c, n, s, poly) in enumerate(dets):
                others = None
                if len(masks) > 1:
                    others = np.zeros(shape, bool)
                    for j, m in enumerate(masks):
                        if j != i:
                            others |= m
                targets.append(self.measurer.measure(c, n, s, poly, depth, others))
        t2 = time.perf_counter()
        targets.sort(key=lambda t: (not t.graspable, -t.conf))
        self.stats["n"] += 1
        self.stats["infer"].append(1000 * (t1 - t0))
        self.stats["measure"].append(1000 * (t2 - t1))
        self.publish(cmsg.header, targets, 1000 * (t1 - t0))
        if self.pub_dbg.get_subscription_count():
            self.pub_dbg.publish(array_to_msg(draw_targets(bgr.copy(), targets), "bgr8", cmsg.header))

    # ------------------------------------------------------------------ phát kết quả
    def publish(self, header, targets, infer_ms):
        out = {"stamp": stamp_s(header), "frame_id": header.frame_id, "infer_ms": round(infer_ms, 1),
               "targets": [dict(id=i, **t.to_dict()) for i, t in enumerate(targets)]}
        self.pub_json.publish(String(data=json.dumps(out, ensure_ascii=False)))
        ma = MarkerArray()
        clr = Marker()
        clr.header, clr.action = header, Marker.DELETEALL
        ma.markers.append(clr)
        for i, t in enumerate(targets):
            if not t.ok:
                continue
            m = Marker()
            m.header, m.ns, m.id = header, "targets", i
            m.type = Marker.CYLINDER if t.round else Marker.CUBE
            m.action = Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in t.center_cam)
            qx, qy, qz, qw = R_to_quat(t.R_cam)
            m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = (
                float(qx), float(qy), float(qz), float(qw))
            m.scale.x, m.scale.y, m.scale.z = (max(float(v) / 1000.0, 0.001) for v in t.size_mm)
            m.color.r, m.color.g, m.color.b, m.color.a = (0.1, 0.9, 0.3, 0.7) if t.graspable else (0.9, 0.8, 0.1, 0.7)
            ma.markers.append(m)
            tx = Marker()
            tx.header, tx.ns, tx.id = header, "target_labels", i
            tx.type, tx.action = Marker.TEXT_VIEW_FACING, Marker.ADD
            tx.pose.position.x, tx.pose.position.y, tx.pose.position.z = (
                float(v) for v in t.top_center_cam - 0.02 * t.R_cam[:, 2])
            tx.scale.z = 0.018
            tx.color.r = tx.color.g = tx.color.b = tx.color.a = 1.0
            tx.text = f"{i} {t.name} {t.conf:.2f}"
            ma.markers.append(tx)
        self.pub_mk.publish(ma)

    def report(self):
        s = self.stats
        if s["n"]:
            self.get_logger().info(f"{s['n']} khung / 10 s ({s['n'] / 10:.1f} fps), YOLO {np.mean(s['infer']):.1f} ms, "
                                   f"đo {np.mean(s['measure']):.1f} ms" +
                                   (f", {s['no_depth']} khung thiếu độ sâu" if s["no_depth"] else ""))
        self.stats = {"n": 0, "infer": [], "measure": [], "no_depth": 0}

    def destroy_node(self):
        self.running = False
        super().destroy_node()


def draw_targets(img, targets, scale=1.0, offset=(0, 0)):
    """Vẽ viền + số đo vật gắp (chữ không dấu: OpenCV không vẽ được tiếng Việt có dấu).
    targets: list Target hoặc dict (từ /targets/json). scale: số hoặc (sx, sy)."""
    ox, oy = offset
    sxy = np.array(scale if np.ndim(scale) else (scale, scale), np.float32)
    small = float(sxy.min()) < 1
    for i, t in enumerate(targets):
        pts = (np.asarray(t.poly_px if hasattr(t, "poly_px") else t["poly_px"], np.float32).reshape(-1, 2) * sxy
               + [ox, oy]).astype(np.int32)
        if len(pts) < 3:
            continue
        d = t.to_dict() if hasattr(t, "to_dict") else t
        c = PALETTE[d["cls"] % len(PALETTE)] if d.get("graspable", False) else (0, 200, 255)
        if not d["ok"]:
            c = (0, 0, 255)
        cv2.polylines(img, [pts], True, c, 2, cv2.LINE_AA)
        txt = f"{i} {d['name']} {d['conf']:.2f}"
        if d["ok"]:
            s = d["size_mm"]
            txt += (f" D{s[0]:.0f} h{s[2]:.0f}" if d.get("round") else
                    f" {s[0]:.0f}x{s[1]:.0f}x{s[2]:.0f} {d['yaw_deg']:+.0f}d")
            if not d.get("graspable"):
                txt += " !kep"
        else:
            txt += " !do"
        x0, y0 = int(pts[:, 0].min()), int(max(pts[:, 1].min() - 6, oy + 14))
        cv2.putText(img, txt, (x0, y0), cv2.FONT_HERSHEY_SIMPLEX, 0.45 if small else 0.55, (0, 0, 0), 3,
                    cv2.LINE_AA)
        cv2.putText(img, txt, (x0, y0), cv2.FONT_HERSHEY_SIMPLEX, 0.45 if small else 0.55, c, 1, cv2.LINE_AA)
    return img


def main(args=None):
    rclpy.init(args=args)
    try:
        n = YoloDetector()
    except SystemExit:
        rclpy.try_shutdown()
        return 1
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    main()
