"""Node phát hiện vật cản (E2–E4): ảnh độ sâu đã lọc + ảnh nền -> danh sách vật cản trong hệ camera.

    ros2 run robot7dof_vision obstacle_detector
    ros2 launch robot7dof_vision camera.launch.py obstacles:=true view:=true

Cần ảnh nền chụp trước bằng capture_background (cùng độ phân giải). Phát:
  /obstacles/json     std_msgs/String: {"stamp", "frame_id", "obstacles": [{id, size_mm, yaw_deg, center_cam_m, ...}]}
                      mỗi vật cản là một khối hộp bao (dài, rộng, cao) xoay theo mặt ván, chứa trọn vật
  /obstacles/markers  visualization_msgs/MarkerArray (khối hộp / trụ + nhãn) để xem trong RViz
  /obstacles/mask     mono8: điểm ứng viên (chỉ phát khi có node nhận)
Tất cả trong hệ quang học ảnh màu (frame_id của ảnh độ sâu). Sang hệ world: sau Phần B, dùng TF.
Chỉ công bố vật thấy liên tục >= confirm khung; giữ thêm hold khung khi tạm mất.
Robot phải ở tư thế đỗ như lúc chụp nền: tay robot đổi chỗ sẽ bị coi là vật cản (loại thân robot cần Phần B).
Vật gắp: khi yolo_detector chạy, vùng các vật nó tìm thấy (/targets/json, mới hơn targets_max_age_s) được bỏ
qua, nên vật gắp không bị coi là vật cản (exclude_targets:=false để tắt).
"""
import json
import os
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from .geometry import R_to_quat
from .obstacles import Background, DetectParams, ObstacleDetector, Tracker
from .ros_utils import DATA_DIR, array_to_msg, depth16_view
from .targets import exclusion_mask

LATEST_ONLY = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)


class ObstacleDetectorNode(Node):
    def __init__(self):
        super().__init__("obstacle_detector")
        cv2.setNumThreads(2)       # không giành hết 12 nhân với depth_filter (node đó mới cần nhiều luồng)
        self.declare_parameter("depth_topic", "/camera/depth_filtered/image_raw")
        self.declare_parameter("background_file", "")      # trống = ~/.ros/robot7dof_vision/background_<w>x<h>.npz
        self.declare_parameter("rate_hz", 10.0)
        self.declare_parameter("workspace_roi", [0, 0, 0, 0])   # u0 v0 u1 v1 trên ảnh; 0 = cả vùng có độ sâu
        self.declare_parameter("confirm", 3)
        self.declare_parameter("hold", 5)
        self.declare_parameter("exclude_targets", True)
        self.declare_parameter("targets_max_age_s", 0.5)
        self.declare_parameter("exclude_dilate_px", 6)
        for k, v in DetectParams().__dict__.items():
            self.declare_parameter(k, v)
        self.pub_json = self.create_publisher(String, "/obstacles/json", 10)
        self.pub_mk = self.create_publisher(MarkerArray, "/obstacles/markers", 10)
        self.pub_mask = self.create_publisher(Image, "/obstacles/mask", qos_profile_sensor_data)
        self.det = None
        self.tracker = Tracker(confirm=int(self.get_parameter("confirm").value),
                               hold=int(self.get_parameter("hold").value))
        self.t_last = 0.0
        self.times = []
        self.n_pub = 0
        self.failed = False
        self.create_subscription(Image, self.get_parameter("depth_topic").value, self.on_depth, LATEST_ONLY)
        self.target_polys, self.t_targets = [], 0.0
        if bool(self.get_parameter("exclude_targets").value):
            self.create_subscription(String, "/targets/json", self.on_targets, 10)
        self.create_timer(10.0, self.report)

    def params(self):
        p = DetectParams()
        for k in p.__dict__:
            setattr(p, k, type(getattr(p, k))(self.get_parameter(k).value))
        return p

    def setup(self, w, h):
        path = self.get_parameter("background_file").value or os.path.join(DATA_DIR, f"background_{w}x{h}.npz")
        if not os.path.isfile(path):
            self.get_logger().error(f"chưa có ảnh nền {path}: chạy capture_background (ván trống, robot ở tư thế đỗ)")
            self.failed = True
            return
        bg = Background.load(path)
        if bg.depth.shape != (h, w):
            self.get_logger().error(f"ảnh nền {bg.depth.shape[1]}x{bg.depth.shape[0]} khác ảnh độ sâu {w}x{h}: "
                                    "chụp lại nền")
            self.failed = True
            return
        roi = [int(v) for v in self.get_parameter("workspace_roi").value]
        if not (len(roi) == 4 and roi[2] > roi[0] and roi[3] > roi[1]) and bg.meta.get("workspace_roi"):
            roi = [int(v) for v in bg.meta["workspace_roi"]]          # vùng khoanh bằng pick_workspace
        ws = None
        if len(roi) == 4 and roi[2] > roi[0] and roi[3] > roi[1]:
            ws = np.zeros((h, w), bool)
            ws[roi[1]:roi[3], roi[0]:roi[2]] = True
        self.det = ObstacleDetector(bg, self.params(), ws)
        refit = " (khớp lại theo cách mới)" if bg.meta.get("plane_refit") else ""
        refit += f"; vùng làm việc {roi}" if ws is not None else "; chưa khoanh vùng làm việc (pick_workspace)"
        self.get_logger().info(f"ảnh nền {path} ({bg.meta.get('time', '?')}); mặt ván cách camera "
                               f"{abs(bg.plane[3]) * 1000:.1f} mm{refit}; ngưỡng cao {self.det.p.min_height_mm} mm, "
                               f"diện tích {self.det.p.min_area_mm2} mm²")

    def on_targets(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        self.target_polys = [t["poly_px"] for t in d.get("targets", []) if len(t.get("poly_px", [])) >= 3]
        self.t_targets = time.monotonic()

    def exclude(self, shape):
        if not self.target_polys or time.monotonic() - self.t_targets > float(
                self.get_parameter("targets_max_age_s").value):
            return None
        return exclusion_mask(self.target_polys, shape, int(self.get_parameter("exclude_dilate_px").value))

    def on_depth(self, msg):
        now = time.monotonic()
        if self.failed or now - self.t_last < 1.0 / float(self.get_parameter("rate_hz").value):
            return
        self.t_last = now
        if self.det is None:
            self.setup(msg.width, msg.height)
            if self.det is None:
                return
        t0 = time.perf_counter()
        obs = self.det.detect(depth16_view(msg), self.exclude((msg.height, msg.width)))
        tracked = self.tracker.update(obs)
        self.times.append((time.perf_counter() - t0) * 1000)
        self.publish(msg.header, tracked)
        if self.pub_mask.get_subscription_count() and self.det.last_mask is not None:
            self.pub_mask.publish(array_to_msg(self.det.last_mask, "mono8", msg.header))

    def publish(self, header, tracked):
        out = {"stamp": header.stamp.sec + header.stamp.nanosec * 1e-9, "frame_id": header.frame_id,
               "obstacles": [dict(id=i, **o.to_dict()) for i, o in tracked]}
        self.pub_json.publish(String(data=json.dumps(out, ensure_ascii=False)))
        ma = MarkerArray()
        clr = Marker()
        clr.header = header
        clr.action = Marker.DELETEALL
        ma.markers.append(clr)
        for i, o in tracked:
            m = Marker()
            m.header, m.ns, m.id = header, "obstacles", i
            m.type = Marker.CUBE
            m.action = Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in o.center_cam)
            qx, qy, qz, qw = R_to_quat(o.R_cam)
            m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = (
                float(qx), float(qy), float(qz), float(qw))
            m.scale.x, m.scale.y, m.scale.z = (max(float(v) / 1000.0, 0.001) for v in o.size_mm)
            r, g, b = (0.9, 0.2, 0.2) if o.touches_edge else (0.95, 0.55, 0.1)
            m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, 0.6
            ma.markers.append(m)
            t = Marker()
            t.header, t.ns, t.id = header, "labels", i
            t.type, t.action = Marker.TEXT_VIEW_FACING, Marker.ADD
            t.pose.position.x, t.pose.position.y, t.pose.position.z = (float(v) for v in
                                                                        o.top_center_cam - 0.02 * o.R_cam[:, 2])
            t.scale.z = 0.02
            t.color.r = t.color.g = t.color.b = t.color.a = 1.0
            t.text = f"{i} " + "x".join(f"{v:.0f}" for v in o.size_mm)
            ma.markers.append(t)
        self.pub_mk.publish(ma)
        self.n_pub = len(tracked)

    def report(self):
        if self.times:
            self.get_logger().info(f"{len(self.times)} lần / 10 s, {np.mean(self.times):.1f} ms TB; "
                                   f"đang có {self.n_pub} vật cản")
            self.times.clear()


def main(args=None):
    rclpy.init(args=args)
    n = ObstacleDetectorNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
