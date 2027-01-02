"""Node phát hiện và theo dõi vật cản (tĩnh, bán tĩnh và động): hệ camera + hệ world + vận tốc 3D.

    ros2 run robot7dof_vision obstacle_detector
    ros2 launch robot7dof_vision camera.launch.py obstacles:=true view:=true

Phát:
  /obstacles/json        std_msgs/String: {"stamp", "frame_id", "world_frame", "predict_s",
                                           "obstacles": [...], "robot_polys_px": [...]}
  /obstacles/markers     visualization_msgs/MarkerArray (cập nhật tăng dần không nháy DELETEALL)
  /obstacles/mask        mono8: điểm ứng viên vật cản (chỉ phát khi có node nhận)
  /obstacles/robot_mask  mono8: mặt nạ loại trừ thân robot 7-DOF (chỉ phát khi có node nhận)

Làn nhanh (camera.launch.py, mặc định khi obstacles:=true): đọc /camera/depth_fast/image_raw = ảnh độ sâu giảm mẫu
k lần của depth_filter_fast (30 khung/s thay cho ~10 của luồng HD). Khi đó:
  - ảnh nền: dùng background_<w>x<h>.npz đúng cỡ nếu có, không thì SUY RA từ ảnh nền HD (background_<k·w>x<k·h>.npz,
    cùng hệ ảnh màu): khối k×k lấy điểm gần nhất (như ảnh vào), độ nhiễu lấy lớn nhất, K co k lần, vùng làm việc co;
  - mọi tham số tính bằng pixel (open_px, close_px, edge_px, trim_px, guard_px, resid_px, exclude_dilate_px,
    robot_dilate_px; diện tích top_min_px, edge_min_hole_px) vẫn nhập theo pixel HD và được tự chia k (k² với diện tích);
  - đa giác vật gắp (/targets/json, pixel HD) được co k lần; JSON ra có "px_scale": k — pixel trong poly_px / foot_px /
    robot_polys_px nhân px_scale để vẽ lên ảnh màu HD.

Ảnh nền tự theo camera (v0.3.1): track_bg:=true -> mỗi giây so mặt ván đang thấy với ảnh nền rồi dịch ảnh nền theo độ trôi độ sâu;
vùng lúc chụp nền bị robot che được vá dần khi robot rời đi và ở đó thấy đúng mặt ván trống (~3 s). Chưa vá thì ở đó KHÔNG phát
hiện được vật cản: log in "vùng mù x %". Chụp gộp hai tư thế robot để hết hẳn: capture_background -p merge:=true.

Vật gắp (v0.3.1): chỉ bỏ qua vật YOLO mà chương trình gắp ĐÃ có trong Planning Scene (vật đang gắp, vật đã thả) hoặc đang cầm, theo
"known" / "held" trong /task/state của pick_place. Vật gắp khác trên ván vẫn là vật cản như mọi vật. Trước đây mọi vật YOLO thấy đều
bị bỏ qua, nên robot không biết để tránh những vật chưa tới lượt gắp. exclude_all_targets:=true = cách cũ.
"""
import json
import math
import os
import time

import cv2
import numpy as np

from . import scheduler_probe
from .depth_budget import obstacle_pressure, ObstacleWorkBudget
import rclpy
from geometry_msgs.msg import Point
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import String, UInt8
from visualization_msgs.msg import Marker, MarkerArray

from .board_ref import offset_to_mm
from .geometry import R_to_quat, R_to_rpy_deg, tf_msg_to_T
from .obstacles import distinct_boxes
from .obstacles import Background, DetectParams, ObstacleDetector, Tracker, background_decimated, scale_px
from .robot_mask import DEFAULT_SKIP_LINKS, RobotMasker
from .ros_utils import DATA_DIR, array_to_msg, depth16_view, depth_bias_signature, protect_startup_profile
from .targets import exclusion_mask

LATEST_ONLY = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)

# Bảng ánh xạ tham số ROS -> thuộc tính của Tracker (tên_param: (tên_thuộc_tính, hàm_ép_kiểu))
_TRACKER_MAP = {
    "match_m": ("match", float),
    "confirm": ("confirm", int),
    "confirm_moving": ("confirm_moving", int),
    "hold": ("hold", int),
    "max_speed_mps": ("max_speed", float),
    "q_acc": ("q2", lambda v: float(v) ** 2),
    "r_pos": ("r_pos", float),
    "v_deadband": ("v_deadband", float),
    "k_vel_sig": ("k_vel_sig", float),
    "move_disp_m": ("move_disp", float),
    "h_median_win": ("h_median_win", lambda v: max(1, int(v))),
    "h_deadband_mm": ("h_deadband_mm", lambda v: max(0.0, float(v))),
    "h_alpha": ("h_alpha", lambda v: float(min(max(float(v), 0.05), 1.0))),
    "occ_frac": ("occ_frac", float),
    "occ_hold_s": ("occ_hold_s", float),
    "occ_hold_moving_s": ("occ_hold_moving_s", float),
    "occ_grow_mm": ("occ_grow_mm", float),
    "occ_absorb_mm": ("occ_absorb_mm", float),
    "free_frac": ("free_frac", float),
    "resid_px": ("resid_px", int),
    "resid_frac": ("resid_frac", float),
    "occ_hold_frac": ("occ_hold_frac", float),
    "contam_frac": ("contam_frac", float),
    "hold_s": ("hold_s", float),
    "free_s": ("free_s", float),
    "empty_frac": ("empty_frac", float),
}


def obstacle_in_world(obs, T_wo, predict_s=0.15):
    """Đổi tâm khối, hướng, vận tốc và vị trí dự đoán của vật cản từ hệ quang học sang hệ world."""
    R_wo, t_wo = T_wo[:3, :3], T_wo[:3, 3]
    center_w = R_wo @ obs.center_cam + t_wo
    R_w = R_wo @ obs.R_cam

    yaw_raw = math.degrees(math.atan2(R_w[1, 0], R_w[0, 0]))
    if yaw_raw >= 90.0 or yaw_raw < -90.0:
        R_w = R_w.copy()
        R_w[:, 0] = -R_w[:, 0]
        R_w[:, 1] = -R_w[:, 1]
        yaw_w = (yaw_raw + 90.0) % 180.0 - 90.0
    else:
        yaw_w = yaw_raw

    vel_w = R_wo @ np.asarray(obs.vel_cam, float) if obs.is_moving else np.zeros(3)
    pred_w = center_w + vel_w * float(predict_s)
    top_w = center_w + R_w[:, 2] * (float(obs.size_mm[2]) / 2000.0)
    rpy_w = R_to_rpy_deg(R_w)
    quat_w = R_to_quat(R_w)
    motion = "entering" if (obs.is_moving and obs.touches_edge) else ("moving" if obs.is_moving else "static")
    return {
        "center_world_m": [round(float(v), 4) for v in center_w],
        "center_world_mm": [round(float(v * 1000.0), 1) for v in center_w],
        "top_center_world_m": [round(float(v), 4) for v in top_w],
        "pred_center_world_m": [round(float(v), 4) for v in pred_w],
        "pred_center_world_mm": [round(float(v * 1000.0), 1) for v in pred_w],
        "vel_world_mps": [round(float(v), 4) for v in vel_w],
        "yaw_world_deg": round(float(yaw_w), 1),
        "rpy_world_deg": [round(float(v), 2) for v in rpy_w],
        "quat_world_xyzw": [round(float(v), 5) for v in quat_w],
        "motion": motion,
    }


def pick_excluded(targets, known, held, near_robot, match_mm=25.0, lift_mm=20.0):
    """Đa giác các vật YOLO cần bỏ qua khi phát hiện vật cản.
    targets: mục "targets" của /targets/json; known: [[x, y, dài, rộng, cao], ...] mm world, các vật đã có trong Planning Scene;
    held: [dài, rộng, cao] của vật đang cầm hoặc None; near_robot(poly) -> bool: đa giác có dính vùng thân robot không."""
    out = []
    for t in targets:
        poly = t.get("poly_px") or []
        c, top = t.get("center_world_mm"), t.get("top_center_world_mm")
        if len(poly) < 3 or not t.get("ok") or not c:
            continue
        if any(math.hypot(c[0] - k[0], c[1] - k[1]) <= match_mm for k in known):
            out.append(poly)
        elif held and top and top[2] > float(held[2]) + lift_mm and near_robot(poly):
            out.append(poly)                     # cao hơn hẳn mặt ván và nằm ở tay robot: chính vật đang cầm
    return out


def _del_marker(header, ns, mid):
    m = Marker()
    m.header, m.ns, m.id = header, ns, int(mid)
    m.action = Marker.DELETE
    return m


from .perf_probe import PerfProbe
from .frame_schedule import CaptureRateGate
from robot7dof_bridge.vision_freshness import (fresh_age, result_capture_stamp, newer_capture,
                                              OBSTACLE_MAX_AGE_S)


class ObstacleDetectorNode(Node):
    def __init__(self):
        super().__init__("obstacle_detector")
        cv2.setNumThreads(2)
        self.declare_parameter("depth_topic", "/camera/depth_filtered/image_raw")
        self.declare_parameter("background_file", "")
        self.declare_parameter("world_frame", "world")
        self.v0411 = self.declare_parameter("vision_v0411", False).value
        self.v0412 = self.declare_parameter("vision_v0412", False).value
        self.v0413 = self.declare_parameter("vision_v0413", False).value
        self.v0414 = self.declare_parameter("vision_v0414", False).value
        self.v0415 = self.declare_parameter("vision_v0415", False).value
        self.v0416 = self.declare_parameter("vision_v0416", False).value
        self.v0417 = self.declare_parameter("vision_v0417", False).value
        self.v0418 = self.declare_parameter("vision_v0418", False).value
        self.v0419 = self.declare_parameter("vision_v0419", False).value
        self.v0420 = self.declare_parameter("vision_v0420", False).value
        self.v0421 = self.declare_parameter("vision_v0421", False).value
        self.v0422 = self.declare_parameter("vision_v0422", False).value
        if self.v0422 and not self.v0421:
            raise ValueError("vision_v0422 requires vision_v0421")
        if self.v0421 and not self.v0420:
            raise ValueError("vision_v0421 requires vision_v0420")
        if self.v0420 and not self.v0419:
            raise ValueError("vision_v0420 requires vision_v0419")
        if self.v0419 and not self.v0418:
            raise ValueError("vision_v0419 requires vision_v0418")
        if self.v0418 and not self.v0417:
            raise ValueError("vision_v0418 requires vision_v0417")
        if self.v0417 and not self.v0416:
            raise ValueError("vision_v0417 requires vision_v0416")
        if self.v0416 and not self.v0415:
            raise ValueError("vision_v0416 requires vision_v0415")
        if self.v0415 and not self.v0414:
            raise ValueError("vision_v0415 requires vision_v0414")
        if self.v0414 and not self.v0413:
            raise ValueError("vision_v0414 requires vision_v0413")
        if self.v0413 and not self.v0412:
            raise ValueError("vision_v0413 requires vision_v0412")
        if self.v0412 and not self.v0411:
            raise ValueError("vision_v0412 requires vision_v0411")
        v0410 = self.declare_parameter("vision_v0410", False).value
        self.declare_parameter("rate_hz", 25.0)
        self.declare_parameter("workspace_roi", [0, 0, 0, 0])
        # Tham số theo dõi, vật cản động (IAE CV-KF) & ổn định hình học
        self.declare_parameter("confirm", 3)
        self.declare_parameter("confirm_moving", 2)
        self.declare_parameter("hold", 5)
        self.declare_parameter("match_m", 0.03)
        self.declare_parameter("max_speed_mps", 2.0)
        self.declare_parameter("q_acc", 0.8)
        self.declare_parameter("r_pos", 0.003)
        self.declare_parameter("v_deadband", 0.03)
        self.declare_parameter("k_vel_sig", 1.5)
        self.declare_parameter("move_disp_m", 0.012)
        self.declare_parameter("h_median_win", 3)
        self.declare_parameter("h_deadband_mm", 2.5)
        self.declare_parameter("h_alpha", 0.30)
        self.declare_parameter("predict_s", 0.15)
        # Vật cản bị thân robot che: giữ lại (không coi là đã biến mất)
        self.declare_parameter("occ_frac", 0.03)
        self.declare_parameter("occ_hold_s", 60.0)
        self.declare_parameter("occ_hold_moving_s", 5.0)      # vật đang chạy chui dưới tay robot
        self.declare_parameter("occ_grow_mm", 15.0)
        self.declare_parameter("occ_absorb_mm", 20.0)
        self.declare_parameter("free_frac", 0.01)
        self.declare_parameter("resid_px", 25)
        self.declare_parameter("resid_frac", 0.6)
        self.declare_parameter("occ_hold_frac", 0.5)
        self.declare_parameter("contam_frac", 0.02)
        self.declare_parameter("hold_s", 0.3)
        self.declare_parameter("free_s", 0.2)
        self.declare_parameter("empty_frac", 0.15)
        # Ảnh nền tự theo camera
        self.declare_parameter("track_bg", True)
        self.declare_parameter("heal_checks", 10)          # số lần (cách 0.33 s) thấy mặt ván trống thì vá vùng mù; 0 = tắt
        # Loại trừ vật gắp từ YOLO
        self.declare_parameter("exclude_targets", True)
        self.declare_parameter("targets_max_age_s", 0.5)
        self.declare_parameter("capture_max_age_s", OBSTACLE_MAX_AGE_S)
        self.declare_parameter("exclude_dilate_px", 6)
        self.declare_parameter("exclude_all_targets", False)   # true = cách cũ: bỏ qua MỌI vật YOLO thấy
        self.declare_parameter("known_max_age_s", 1.5)
        # Loại trừ thân cánh tay robot 7-DOF (bù trễ TF + tiên đoán cạnh dẫn + đệm gọn)
        self.declare_parameter("exclude_robot", True)
        self.declare_parameter("robot_description_topic", "/robot_description")
        self.declare_parameter("robot_package", "robot7dof_description")
        self.declare_parameter("robot_skip_links", sorted(DEFAULT_SKIP_LINKS))
        self.declare_parameter("robot_pad_mm", 12.0)
        self.declare_parameter("robot_dilate_px", 4)
        self.declare_parameter("robot_front_clear", True)
        self.declare_parameter("robot_z_front_margin_mm", 40.0)
        self.declare_parameter("robot_mask_trail", 1)
        self.declare_parameter("robot_tf_offset_s", 0.035)
        self.declare_parameter("robot_lead_s", 0.04)
        self.declare_parameter("robot_max_lead_mm", 35.0)
        self.declare_parameter("robot_tf_max_age_s", 2.0)
        self.declare_parameter("robot_tf_hold_s", 0.3)     # khâu mất TF trong chốc lát: dùng tư thế gần nhất
        self.declare_parameter("robot_tf_grace_s", 1.0)    # thiếu khâu ngắn hơn mức này thì KHÔNG hủy các xác nhận đã có
        self._det_defaults = DetectParams().__dict__
        for k, v in self._det_defaults.items():
            self.declare_parameter(k, v)

        p = lambda k: self.get_parameter(k).value  # noqa: E731
        self.world_frame = str(p("world_frame")).lstrip("/")
        self.rate_hz = float(p("rate_hz"))
        self.predict_s = float(p("predict_s"))
        self.targets_max_age_s = float(p("targets_max_age_s"))
        self.capture_max_age_s = float(p("capture_max_age_s"))
        self.exclude_dilate_px = int(p("exclude_dilate_px"))
        self.exclude_robot = bool(p("exclude_robot"))
        self.robot_package = str(p("robot_package"))
        self.robot_skip_links = tuple(str(x) for x in p("robot_skip_links"))
        self.robot_pad_m = float(p("robot_pad_mm")) / 1000.0
        self.robot_dilate_px = int(p("robot_dilate_px"))
        self.robot_front_clear = bool(p("robot_front_clear"))
        self.robot_z_front_margin_m = float(p("robot_z_front_margin_mm")) / 1000.0
        self.robot_mask_trail = int(p("robot_mask_trail"))
        self.robot_tf_offset_s = float(p("robot_tf_offset_s"))
        self.robot_lead_s = max(0.0, float(p("robot_lead_s")))
        self.robot_max_lead_m = max(0.0, float(p("robot_max_lead_mm")) / 1000.0)
        self.robot_tf_max_age_s = float(p("robot_tf_max_age_s"))
        self.robot_tf_hold_s = max(0.0, float(p("robot_tf_hold_s")))
        self.robot_tf_grace_s = max(0.0, float(p("robot_tf_grace_s")))
        self.track_bg = bool(p("track_bg"))
        self.heal_checks = int(p("heal_checks"))
        self.exclude_all = bool(p("exclude_all_targets"))
        self.known_max_age_s = float(p("known_max_age_s"))
        protect_startup_profile(self)
        self.add_post_set_parameters_callback(self._after_set)

        self.perf = PerfProbe(self)
        self.perf.compact_frames = self.v0416
        self._work_budget = ObstacleWorkBudget()
        self._pressure_sent_at = -float("inf")
        self._pressure_sent_level = 0
        if self.v0416:
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                             lifespan=Duration(seconds=.12))
            self.pub_pressure = self.create_publisher(UInt8, "/vision/obstacle_pressure", qos)
        self.pub_json = self.create_publisher(String, "/obstacles/json", 10)
        self.pub_mk = self.create_publisher(MarkerArray, "/obstacles/markers", 10)
        if self.v0418:
            self.pub_evidence = self.create_publisher(String, "/obstacles/evidence", qos_profile_sensor_data)
        self.pub_mask = self.create_publisher(Image, "/obstacles/mask", qos_profile_sensor_data)
        self.pub_robot_mask = self.create_publisher(Image, "/obstacles/robot_mask", qos_profile_sensor_data)
        self.det = None
        self.robot_masker = None
        self._urdf_xml = None
        self._robot_source = ""
        self._robot_tf_ok = 0
        self._robot_complete = False   # TF đủ MỌI khâu có hình: mới dùng mặt nạ để xác nhận/giữ vật bị che
        self._robot_polys = []
        self._tf_cache = {}            # khâu -> (T, mốc ảnh) lần tra được gần nhất
        self._t_incomplete = None      # mốc ảnh bắt đầu thiếu khâu; -inf = chưa từng đủ
        self._ever_complete = False

        self.perf.metadata.update(vision_v0422=self.v0422, vision_v0421=self.v0421, vision_v0420=self.v0420, vision_v0419=self.v0419, vision_v0418=self.v0418, vision_v0417=self.v0417, vision_v0416=self.v0416, vision_v0415=self.v0415, vision_v0414=self.v0414, vision_v0413=self.v0413, vision_v0412=self.v0412, vision_v0411=self.v0411, vision_v0410=v0410, local_dilation=v0410)
        self.tracker = Tracker(
            local_dilation=v0410, reassociate=self.v0414, robust=self.v0415, efficient=self.v0416, coherent=self.v0417, reliable=self.v0418, recovery=self.v0419, guarded=self.v0420, adaptive=self.v0421, lifecycle=self.v0422,
            match_m=float(p("match_m")),
            confirm=int(p("confirm")),
            confirm_moving=int(p("confirm_moving")),
            hold=int(p("hold")),
            default_dt=1.0 / max(self.rate_hz, 1.0),
            max_speed_mps=float(p("max_speed_mps")),
            q_acc=float(p("q_acc")),
            r_pos=float(p("r_pos")),
            v_deadband=float(p("v_deadband")),
            k_vel_sig=float(p("k_vel_sig")),
            move_disp_m=float(p("move_disp_m")),
            h_median_win=int(p("h_median_win")),
            h_deadband_mm=float(p("h_deadband_mm")),
            h_alpha=float(p("h_alpha")),
            occ_frac=float(p("occ_frac")),
            occ_hold_s=float(p("occ_hold_s")),
            occ_hold_moving_s=float(p("occ_hold_moving_s")),
            occ_grow_mm=float(p("occ_grow_mm")),
            occ_absorb_mm=float(p("occ_absorb_mm")),
            free_frac=float(p("free_frac")),
            resid_px=int(p("resid_px")),
            resid_frac=float(p("resid_frac")),
            occ_hold_frac=float(p("occ_hold_frac")),
            contam_frac=float(p("contam_frac")),
            hold_s=float(p("hold_s")),
            free_s=float(p("free_s")),
            empty_frac=float(p("empty_frac")),
        )
        self._rate_gate = CaptureRateGate()
        self._use_msg_stamp = None
        self.times = []
        self.n_pub = 0
        self.n_mov = 0
        self.n_occ = 0
        self.failed = False
        self.k = 1                      # hệ số giảm mẫu của ảnh vào so với ảnh nền HD (làn nhanh)
        self._pub_mk_ids = set()
        self._pub_vel_ids = set()

        self.tf_buffer = None
        self._T_wo = None
        self._t_tf = 0.0
        self._tf_src = ""
        try:
            import tf2_ros
            self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=5.0))
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        except Exception:  # noqa: BLE001
            self.get_logger().warn("không nạp được tf2_ros: chỉ phát tọa độ trong hệ camera và tắt lọc robot")

        self.targets, self.t_targets = [], 0.0
        self._target_capture_stamp = None
        self._target_last_stamp = None
        self.known, self.held, self.t_known = [], None, 0.0

        self.create_subscription(Image, str(p("depth_topic")), self.on_depth, LATEST_ONLY)
        if bool(p("exclude_targets")):
            self.create_subscription(String, "/targets/json", self.on_targets, 10)
            self.create_subscription(String, "/task/state", self.on_task, 10)
        self.create_subscription(String, str(p("robot_description_topic")), self.on_robot_description, LATCHED)
        self.create_timer(10.0, self.report)

    def _after_set(self, params):
        rebuild_edge = False
        rebuild_robot = False
        for prm in params:
            nm, val = prm.name, prm.value
            if nm == "rate_hz":
                self.rate_hz = float(val)
                self.tracker.default_dt = 1.0 / max(self.rate_hz, 1.0)
            elif nm == "predict_s":
                self.predict_s = float(val)
            elif nm == "capture_max_age_s":
                self.capture_max_age_s = float(val)
            elif nm == "targets_max_age_s":
                self.targets_max_age_s = float(val)
            elif nm == "exclude_dilate_px":
                self.exclude_dilate_px = int(val)
            elif nm == "exclude_all_targets":
                self.exclude_all = bool(val)
            elif nm == "known_max_age_s":
                self.known_max_age_s = float(val)
            elif nm == "track_bg":
                self.track_bg = bool(val)
            elif nm == "heal_checks":
                self.heal_checks = int(val)
            elif nm == "robot_tf_hold_s":
                self.robot_tf_hold_s = max(0.0, float(val))
            elif nm == "robot_tf_grace_s":
                self.robot_tf_grace_s = max(0.0, float(val))
            elif nm == "world_frame":
                self.world_frame = str(val).lstrip("/")
                self._T_wo = None
            elif nm == "exclude_robot":
                self.exclude_robot = bool(val)
                if not self.exclude_robot and self.robot_masker is not None:
                    self.robot_masker.reset()
                    self._robot_polys = []
            elif nm == "robot_pad_mm":
                self.robot_pad_m = max(0.0, float(val)) / 1000.0
                if self.robot_masker is not None:
                    self.robot_masker.set_pad(self.robot_pad_m)
            elif nm == "robot_dilate_px":
                self.robot_dilate_px = max(0, int(val))
                if self.robot_masker is not None:
                    self.robot_masker.dilate_px = self._robot_dilate()
            elif nm == "robot_front_clear":
                self.robot_front_clear = bool(val)
                if self.robot_masker is not None:
                    self.robot_masker.front_clear = self.robot_front_clear
            elif nm == "robot_z_front_margin_mm":
                self.robot_z_front_margin_m = max(0.0, float(val)) / 1000.0
                if self.robot_masker is not None:
                    self.robot_masker.z_front_margin_m = self.robot_z_front_margin_m
            elif nm == "robot_mask_trail":
                self.robot_mask_trail = max(0, int(val))
                if self.robot_masker is not None:
                    self.robot_masker.set_trail(self.robot_mask_trail)
            elif nm == "robot_tf_offset_s":
                self.robot_tf_offset_s = float(val)
            elif nm == "robot_lead_s":
                self.robot_lead_s = max(0.0, float(val))
                if self.robot_masker is not None:
                    self.robot_masker.lead_s = self.robot_lead_s
            elif nm == "robot_max_lead_mm":
                self.robot_max_lead_m = max(0.0, float(val)) / 1000.0
                if self.robot_masker is not None:
                    self.robot_masker.max_lead_m = self.robot_max_lead_m
            elif nm == "robot_tf_max_age_s":
                self.robot_tf_max_age_s = max(0.1, float(val))
            elif nm == "robot_skip_links":
                self.robot_skip_links = tuple(str(x) for x in val)
                rebuild_robot = True
            elif nm in _TRACKER_MAP:
                attr, cast = _TRACKER_MAP[nm]
                setattr(self.tracker, attr, cast(self._px(nm, val)))
            elif nm in self._det_defaults and self.det is not None:
                setattr(self.det.p, nm, type(getattr(self.det.p, nm))(self._px(nm, val)))
                if nm in ("edge_px", "edge_min_hole_px"):
                    rebuild_edge = True
        if rebuild_edge and self.det is not None:
            self.det._build_edge_zone()
        if rebuild_robot and self.det is not None:
            self._init_robot_masker()

    def _px(self, name, v):
        """Tham số pixel (nhập theo pixel HD) -> pixel của ảnh đang xử lý (obstacles.scale_px)."""
        return scale_px(name, v, self.k)

    def params(self):
        p = DetectParams()
        for k in p.__dict__:
            setattr(p, k, type(getattr(p, k))(self._px(k, self.get_parameter(k).value)))
        return p

    def on_robot_description(self, msg):
        if msg.data and msg.data != self._urdf_xml:
            self._urdf_xml = msg.data
            if self.det is not None:
                self._init_robot_masker()

    def _init_robot_masker(self):
        """Khởi tạo bộ chiếu mặt nạ thân robot từ /robot_description (ưu tiên) hoặc từ gói robot7dof_description."""
        if self.det is None:
            return
        kw = dict(
            pad_m=self.robot_pad_m,
            dilate_px=self._robot_dilate(),
            front_clear=self.robot_front_clear,
            z_front_margin_m=self.robot_z_front_margin_m,
            trail_frames=self.robot_mask_trail,
            lead_s=self.robot_lead_s,
            max_lead_m=self.robot_max_lead_m,
        )
        rm = None
        src = ""
        if self._urdf_xml:
            try:
                rm = RobotMasker.from_urdf(
                    self._urdf_xml, self.det.bg.K, self.det.bg.D,
                    skip_links=self.robot_skip_links, **kw,
                )
                src = "/robot_description"
            except Exception as e:  # noqa: BLE001
                self.get_logger().warn(f"không phân tích được /robot_description ({e}); chuyển sang nạp STL trực tiếp")
        if rm is None or not rm.geometries:
            rm = RobotMasker.from_package(
                self.det.bg.K, self.det.bg.D, package=self.robot_package, **kw,
            )
            src = f"package://{self.robot_package}/meshes/collision"

        if rm.geometries:
            self.robot_masker = rm
            self._robot_source = src
            n_parts = sum(len(g.part_spans) if g.part_spans else 1 for g in rm.geometries)
            self.get_logger().info(
                f"lọc thân robot: nạp {len(rm.geometries)} khối ({len(rm.link_names)} khâu, {n_parts} bao lồi con) "
                f"từ {src} [đệm 3D {self.robot_pad_m * 1000:.0f} mm, nở {self.robot_dilate_px} px, "
                f"vết {self.robot_mask_trail} khung, bù TF {self.robot_tf_offset_s * 1000:.0f} ms, "
                f"tiên đoán {self.robot_lead_s * 1000:.0f} ms]"
            )
        else:
            self.robot_masker = None
            self.get_logger().warn(
                f"không tìm thấy lưới STL collision của robot ({self.robot_package}): tạm chưa lọc thân robot"
            )

    def _lookup_robot_transforms(self, header):
        """Tra cứu T_{cam <- link} đồng nhất mốc thời gian, có bù trễ TF (robot_tf_offset_s)."""
        if self.tf_buffer is None or self.robot_masker is None:
            return {}, None
        cam_frame = (header.frame_id or "").lstrip("/")
        links = self.robot_masker.link_names
        if not cam_frame or not links:
            return {}, None

        msg_ns = header.stamp.sec * 1_000_000_000 + header.stamp.nanosec
        msg_stamp = msg_ns * 1e-9
        # Dùng khâu cổ tay (link6) làm chuẩn dò TF động để không bị ảnh hưởng nếu khớp tay kẹp tạm đứng yên
        probe_link = "link6" if "link6" in links else links[-1]

        query_t = Time()
        if msg_ns > 0:
            off_ns = int(round(self.robot_tf_offset_s * 1e9))
            target_ns = max(1, msg_ns + off_ns)
            t_target = Time(nanoseconds=target_ns)
            if self.tf_buffer.can_transform(cam_frame, probe_link, t_target):
                query_t = t_target

        out = {}
        tf_stamp_used = None
        for link in links:
            try:
                tf = self.tf_buffer.lookup_transform(cam_frame, link, query_t)
            except Exception:  # noqa: BLE001
                continue
            tf_stamp = tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9
            if tf_stamp > 0.0 and msg_stamp > 0.0 and (msg_stamp - tf_stamp) > self.robot_tf_max_age_s:
                continue
            out[link] = tf_msg_to_T(tf.transform)
            if link == probe_link and tf_stamp > 0.0:
                tf_stamp_used = tf_stamp
        # Khâu hụt TF trong chốc lát: dùng tư thế tra được gần nhất, để mặt nạ không thủng và không coi là "thiếu khâu"
        for link, T in out.items():
            self._tf_cache[link] = (T, msg_stamp)
        if out and len(out) < len(links):
            for link in links:
                c = self._tf_cache.get(link)
                if link not in out and c is not None and 0.0 <= msg_stamp - c[1] <= self.robot_tf_hold_s:
                    out[link] = c[0]
        return out, tf_stamp_used

    def lookup_world_T(self, source_frame):
        src = (source_frame or "").lstrip("/")
        if self.tf_buffer is None or not self.world_frame or not src:
            return None
        now = time.monotonic()
        if self._T_wo is not None and self._tf_src == src and (now - self._t_tf) < 2.0:
            return self._T_wo
        try:
            tf = self.tf_buffer.lookup_transform(self.world_frame, src, Time())
            self._T_wo = tf_msg_to_T(tf.transform)
            self._tf_src = src
            self._t_tf = now
        except Exception:  # noqa: BLE001
            if self._T_wo is None:
                self.get_logger().warn(
                    f"chưa có TF {self.world_frame} <- {src} (chạy camera_tf.launch.py): "
                    "tạm phát chỉ hệ camera", throttle_duration_sec=5.0,
                )
        return self._T_wo

    def _robot_dilate(self):
        return 0 if self.robot_dilate_px <= 0 else max(1, int(round(self.robot_dilate_px / self.k)))

    def _load_background(self, w, h):
        """Ảnh nền đúng cỡ (w, h); không có thì suy ra từ ảnh nền lớn hơn đúng k lần (làn nhanh). -> (bg, path, k)."""
        path = self.get_parameter("background_file").value or os.path.join(DATA_DIR, f"background_{w}x{h}.npz")
        cands = [path]
        if not self.get_parameter("background_file").value:
            cands += [os.path.join(DATA_DIR, f"background_{w * k}x{h * k}.npz") for k in (2, 3, 4)]
        for c in cands:
            if not os.path.isfile(c):
                continue
            bg = Background.load(c)
            H, W = bg.depth.shape
            if (H, W) == (h, w):
                return bg, c, 1
            k = W // w
            if k >= 2 and W == k * w and H == k * h:
                return background_decimated(bg, k), f"{c} (giảm mẫu {k} lần)", k
        return None, path, 1

    def setup(self, w, h):
        bg, path, k = self._load_background(w, h)
        if bg is None:
            self.get_logger().error(f"chưa có ảnh nền {path}: chạy capture_background (ván trống, robot ở tư thế đỗ)")
            self.failed = True
            return
        self.k = k
        self.tracker.resid_px = self._px("resid_px", self.get_parameter("resid_px").value)
        self.tracker.ring_px = max(1, int(round(12 / k)))             # viền mất độ sâu quanh vật: ~12 px ở ảnh HD
        if bg.depth.shape != (h, w):
            self.get_logger().error(f"ảnh nền {bg.depth.shape[1]}x{bg.depth.shape[0]} khác ảnh độ sâu {w}x{h}: "
                                    "chụp lại nền")
            self.failed = True
            return
        roi = [int(v) // k for v in self.get_parameter("workspace_roi").value]     # nhập theo pixel HD
        if not (len(roi) == 4 and roi[2] > roi[0] and roi[3] > roi[1]) and bg.meta.get("workspace_roi"):
            roi = [int(v) for v in bg.meta["workspace_roi"]]                       # đã co trong background_decimated
        ws = None
        if len(roi) == 4 and roi[2] > roi[0] and roi[3] > roi[1]:
            ws = np.zeros((h, w), bool)
            ws[roi[1]:roi[3], roi[0]:roi[2]] = True
        sig = bg.meta.get("depth_bias")
        if sig is not None and sig != depth_bias_signature():
            self.get_logger().warning("bản đồ hiệu chỉnh độ sâu (depth_flatfield) đã đổi sau khi chụp ảnh nền: hãy chụp lại nền")
        self.det = ObstacleDetector(bg, self.params(), ws, compact=self.v0416, reliable=self.v0418)
        self.tracker.set_camera(bg.K, bg.D, (self.det.e1, self.det.e2, self.det.n))
        refit = " (khớp lại theo cách mới)" if bg.meta.get("plane_refit") else ""
        refit += f"; vùng làm việc {roi}" if ws is not None else "; chưa khoanh vùng làm việc (pick_workspace)"
        self.get_logger().info(
            f"ảnh nền {path} ({bg.meta.get('time', '?')}); mặt ván cách camera "
            f"{abs(bg.plane[3]) * 1000:.1f} mm{refit}; ngưỡng cao {self.det.p.min_height_mm} mm, "
            f"diện tích {self.det.p.min_area_mm2} mm², rộng tối thiểu {self.det.p.min_width_mm} mm"
        )
        self._init_robot_masker()

    def on_targets(self, msg):
        try:
            d = json.loads(msg.data)
            stamp = result_capture_stamp(d)
            newest = float(d.get("stamp", 0.0))
            now_ros = self.get_clock().now().nanoseconds * 1e-9
            if (fresh_age(stamp, now_ros, self.targets_max_age_s) is None
                    or fresh_age(newest, now_ros, self.targets_max_age_s) is None
                    or not newer_capture(newest, self._target_last_stamp, now_ros)):
                self.perf.count("target_mask_stale_skip")
                return
            self.targets = [t for t in d.get("targets", []) if isinstance(t, dict)
                            and t.get("observed", True) and t.get("ok")]
            self._target_capture_stamp = stamp
            self._target_last_stamp = newest
            self.t_targets = time.monotonic()
        except (ValueError, TypeError, AttributeError, OverflowError):
            return

    def on_task(self, msg):
        """/task/state của pick_place: vật đã có trong Planning Scene và vật đang cầm."""
        try:
            d = json.loads(msg.data)
            known = [[float(v) for v in k[:5]] for k in (d.get("known") or []) if len(k) >= 5]
            held = d.get("held")
            held = [float(v) for v in held[:3]] if held and len(held) >= 3 else None
        except (ValueError, TypeError, AttributeError, KeyError):
            return
        if "known" in d or "held" in d:
            self.known, self.held, self.t_known = known, held, time.monotonic()

    def exclude_targets_mask(self, shape, robot_mask):
        """Mặt nạ các vật gắp cần bỏ qua (xem đầu file), hoặc None."""
        now = time.monotonic()
        if (not self.targets or now - self.t_targets > self.targets_max_age_s
                or fresh_age(self._target_capture_stamp, self.get_clock().now().nanoseconds * 1e-9,
                             self.targets_max_age_s) is None):
            return None
        k = self.k
        if self.exclude_all:
            polys = [t["poly_px"] for t in self.targets if len(t.get("poly_px") or []) >= 3]
        else:
            if now - self.t_known > self.known_max_age_s or not (self.known or self.held):
                return None
            near = [None]

            def near_robot(poly):
                if robot_mask is None:
                    return False
                if near[0] is None:
                    r = max(1, int(round(25 / k)))
                    near[0] = cv2.dilate(robot_mask.view(np.uint8), np.ones((2 * r + 1,) * 2, np.uint8))
                q = np.rint(np.asarray(poly, np.float32) / k).astype(int)
                q[:, 0] = np.clip(q[:, 0], 0, shape[1] - 1)
                q[:, 1] = np.clip(q[:, 1], 0, shape[0] - 1)
                return float(np.mean(near[0][q[:, 1], q[:, 0]] > 0)) >= 0.2

            polys = pick_excluded(self.targets, self.known, self.held, near_robot)
        if not polys:
            return None
        if k > 1:
            polys = [[[u / k, v / k] for u, v in pl] for pl in polys]
        dil = self.exclude_dilate_px if k <= 1 else max(1, int(round(self.exclude_dilate_px / k)))
        return exclusion_mask(polys, shape, dil)

    def exclude_robot_mask(self, header, depth16, fallback_stamp):
        if not self.exclude_robot or self.robot_masker is None:
            self._robot_tf_ok = 0
            self._robot_polys = []
            self._set_complete(False, fallback_stamp)
            return None
        tfs, tf_stamp = self._lookup_robot_transforms(header)
        self._robot_tf_ok = len(tfs)
        if not tfs:
            self.robot_masker.reset()
            self._robot_polys = []
            self._set_complete(False, fallback_stamp)
            self.get_logger().info(
                "chưa có TF các khâu robot (chạy robot.launch.py để kích hoạt tự động lọc thân robot)",
                throttle_duration_sec=10.0,
            )
            return None
        stamp_use = tf_stamp if tf_stamp is not None else fallback_stamp
        mask, polys = self.robot_masker.mask(depth16.shape, tfs, depth16=depth16, stamp=stamp_use)
        self._robot_polys = polys
        self._set_complete(len(tfs) >= len(self.robot_masker.link_names), fallback_stamp)
        return mask

    def _set_complete(self, complete, t_now):
        """Mặt nạ chỉ đủ tin để xác nhận/giữ vật bị che khi có TF của mọi khâu. Lần đầu đủ khâu, hoặc sau khi thiếu lâu
        (> robot_tf_grace_s), hủy các xác nhận đã làm với mặt nạ thiếu. Thiếu ngắn thì giữ nguyên xác nhận: trước v0.3.1 chỉ cần
        hụt TF một khung là mọi vật đang bị robot che bị xóa khỏi Planning Scene."""
        if complete:
            if not self._robot_complete:
                gap = float("inf") if self._t_incomplete is None or not self._ever_complete else t_now - self._t_incomplete
                if gap > self.robot_tf_grace_s or gap < 0.0:
                    self.tracker.reset_free()
                    self.get_logger().info("mặt nạ robot đủ khâu: bắt đầu giữ vật cản bị robot che (hủy xác nhận cũ)")
            self._t_incomplete = None
            self._ever_complete = True
        elif self._robot_complete or self._t_incomplete is None:
            self._t_incomplete = t_now
            if self._robot_complete:
                self.get_logger().warn("mặt nạ robot thiếu khâu: tạm ngừng giữ vật cản bị robot che",
                                       throttle_duration_sec=5.0)
        self._robot_complete = complete

    def notify_pressure(self, header, compute, *, reserve=0.):
        if not getattr(self, "v0416", False):
            return
        stamp = header.stamp.sec + header.stamp.nanosec * 1e-9
        age = self.get_clock().now().nanoseconds * 1e-9 - stamp
        level = obstacle_pressure(age + reserve if stamp > 0 and age >= 0 else 0., compute)
        now = time.monotonic()
        if level and (level > self._pressure_sent_level or now - self._pressure_sent_at >= .075):
            try:
                self.pub_pressure.publish(UInt8(data=level))
            except Exception:
                self.perf.count("pressure_publish_error")
                return
            self._pressure_sent_at, self._pressure_sent_level = now, level
            self.perf.count(f"pressure_sent_{level}")

    def _deadline_admit(self, header, *, tail=False):
        if not getattr(self, "v0417", False):
            return True
        stamp = header.stamp.sec + header.stamp.nanosec * 1e-9
        age = fresh_age(stamp, self.get_clock().now().nanoseconds * 1e-9,
                        self.capture_max_age_s)
        reserve_before = self._work_budget.reserve(tail)
        admitted = self._work_budget.admit(age, self.capture_max_age_s, time.monotonic(), tail=tail)
        if self._work_budget.reserve(tail) < reserve_before:
            self.perf.count("obstacle_tail_reserve_recovery" if tail else "obstacle_full_reserve_recovery")
        if admitted:
            # Feed back the expected completion age before expensive work.
            # The measured-age checks and publication deadline remain in force.
            if getattr(self, "v0421", False) and age + self._work_budget.reserve(tail) >= .150:
                self.notify_pressure(header, 0., reserve=self._work_budget.reserve(tail))
            return True
        reason = "obstacle_track_budget_skip" if tail else "obstacle_input_budget_skip"
        self.perf.count(reason)
        self.perf.decision(header, reason, age_ms=age*1000 if age is not None else None,
                           reserve_ms=self._work_budget.reserve(tail)*1000)
        self.notify_pressure(header, 0.)
        return False

    def on_depth(self, msg):
        self.perf.count("input")
        now = time.monotonic()
        if self.failed:
            self.perf.count("failed_skip")
            return
        msg_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if fresh_age(msg_stamp, self.get_clock().now().nanoseconds * 1e-9, self.capture_max_age_s) is None:
            self.perf.count("stale_input_skip")
            if getattr(self, "v0417", False):
                self.perf.decision(msg.header, "stale_input_skip")
            self.notify_pressure(msg.header, 0.)
            return
        reason = self._rate_gate.check(msg_stamp, now, self.rate_hz)
        if reason:
            self.perf.count(reason)
            return
        if self._use_msg_stamp is None:
            self._use_msg_stamp = msg_stamp > 0.0
        elif not self._use_msg_stamp and msg_stamp > 0.0 and not self.tracker.tracks:
            self._use_msg_stamp = True
            self.tracker._last_t = None

        if self._use_msg_stamp:
            if msg_stamp <= 0.0:
                return
            t_track = msg_stamp
        else:
            t_track = now

        if self.det is None:
            self.setup(msg.width, msg.height)
            if self.det is None:
                return

        self.notify_pressure(msg.header, 0.)
        if not self._deadline_admit(msg.header):
            return
        t0 = time.perf_counter()
        probe = scheduler_probe.start(self.v0414 and self.perf.enabled())
        d16 = depth16_view(msg)
        ex_rob = self.exclude_robot_mask(msg.header, d16, t_track)
        ex_tgt = self.exclude_targets_mask((msg.height, msg.width), ex_rob)
        mask_done = time.perf_counter()
        if self.pub_robot_mask.get_subscription_count():
            rm_u8 = (
                ex_rob.view(np.uint8) * np.uint8(255)
                if ex_rob is not None else np.zeros((msg.height, msg.width), np.uint8)
            )
            self.pub_robot_mask.publish(array_to_msg(rm_u8, "mono8", msg.header))

        if ex_tgt is not None and ex_rob is not None:
            ex = np.logical_or(ex_rob, ex_tgt)          # KHÔNG ghi đè ex_rob: tracker cần riêng mặt nạ robot
        else:
            ex = ex_rob if ex_rob is not None else ex_tgt

        if self.track_bg and self.det.track_background(d16, t_track, ex, heal_n=self.heal_checks):
            self.tracker.set_camera(self.det.bg.K, self.det.bg.D, (self.det.e1, self.det.e2, self.det.n))
        detect_start = time.perf_counter()
        obs = self.det.detect(d16, ex, project=False)
        detect_done = time.perf_counter()
        # Warn before tracking/publishing can further delay feedback.
        # Reuse the existing bounded, severity-aware pressure publisher.
        if getattr(self, "v0419", False) and detect_done - t0 >= .033:
            self.notify_pressure(msg.header, detect_done - t0)
        # Never update tracker/hold state with a frame that cannot plausibly
        # complete before the capture deadline. No empty result is synthesized.
        if not self._deadline_admit(msg.header, tail=True):
            return
        # mặt nạ thiếu khâu vẫn dùng để loại điểm, nhưng KHÔNG dùng để xác nhận/giữ vật bị che
        tracked = self.tracker.update(obs, stamp=t_track, occlusion=ex_rob if self._robot_complete else None,
                                      empty_fn=lambda sl: self.det.empty_patch(d16, sl))
        if self.v0413:
            tracked = distinct_boxes(tracked, self.tracker.tracks, self.perf.count,
                                     self.tracker.K, self.tracker.D, compact=self.v0414)
        self.times.append((time.perf_counter() - t0) * 1000.0)
        track_done = time.perf_counter()
        # A dropped measurement is not an empty scene. Do not publish an
        # empty valid JSON message or refresh the consumer's freshness clock.
        published = self.publish(msg.header, tracked)
        if getattr(self, "v0417", False):
            done = self._result_publish_time if published else time.perf_counter()
            self._work_budget.observe(done-t0, done-detect_done)
        if not published:
            self.perf.count("stale_output_skip")
            if getattr(self, "v0417", False):
                self.perf.decision(msg.header, "stale_output_skip")
            self.notify_pressure(msg.header, time.perf_counter() - t0)
            return
        self.notify_pressure(msg.header, time.perf_counter() - t0)
        if self.pub_mask.get_subscription_count() and self.det.last_mask is not None:
            self.pub_mask.publish(array_to_msg(self.det.last_mask, "mono8", msg.header))
        if getattr(self, "v0418", False) and self.pub_evidence.get_subscription_count():
            # Optional rosbag stream. Preserve capture identity across all masks
            # and separate tracker state from the actual published subset.
            stamp = msg.header.stamp
            payload = dict(capture_ns=int(stamp.sec)*1000000000 + int(stamp.nanosec),
                           frame_id=msg.header.frame_id, robot_complete=bool(self._robot_complete),
                           **self.tracker.evidence(obs, tracked, t_track))
            self.pub_evidence.publish(String(data=json.dumps(payload, separators=(",", ":"))))
        end = time.perf_counter()
        evidence = scheduler_probe.finish(probe, "obstacle")
        if self.v0412 and self.perf.enabled():
            # Join by capture_ns in the benchmark. Never alter scene geometry.
            ids = {i for i, _ in tracked}
            evidence["held_ids"] = [t["id"] for t in self.tracker.tracks
                                    if t["miss"] and t["id"] in ids][:32]
        if self.v0414:
            evidence["association_repairs"] = self.tracker.repairs
            evidence["static_id_restores"] = self.tracker.restored
        if self.v0415:
            evidence.update(edge_velocity_updates=self.tracker.edge_updates,
                            shape_conflicts=self.tracker.shape_conflicts)
        if getattr(self, "v0422", False):
            evidence.update(tentative_suppressed=self.tracker.tentative_suppressed,
                            clear_expired=self.tracker.clear_expired)
        if getattr(self, "v0421", False):
            evidence["interior_velocity_updates"] = self.tracker.interior_updates
        if self.v0416:
            evidence["edge_shape_updates"] = self.tracker.edge_shape_updates
        if getattr(self, "v0417", False):
            evidence.update(edge_coherent_updates=self.tracker.edge_coherent_updates,
                            obstacle_reserve_ms=self._work_budget.reserve()*1000)
        self.perf.frame(msg.header, **evidence, mask_ms=(mask_done-t0)*1000, background_ms=(detect_start-mask_done)*1000,
                        detect_ms=(detect_done-detect_start)*1000, track_ms=(track_done-detect_done)*1000,
                        publish_ms=(end-track_done)*1000, total_ms=(end-t0)*1000,
                        robot_tf_complete=bool(self._robot_complete), raw_obstacles=len(obs), tracked=len(tracked))

    def _publish_markers(self, header, tracked):
        ma = MarkerArray()
        cur_ids, cur_vel_ids = set(), set()
        for i, o in tracked:
            cur_ids.add(i)
            m = Marker()
            m.header, m.ns, m.id = header, "obstacles", i
            m.type, m.action = Marker.CUBE, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in o.center_cam)
            qx, qy, qz, qw = R_to_quat(o.R_cam)
            m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = (
                float(qx), float(qy), float(qz), float(qw),
            )
            m.scale.x, m.scale.y, m.scale.z = (max(float(v) / 1000.0, 0.001) for v in o.size_mm)
            r, g, b = (0.95, 0.15, 0.55) if o.is_moving else ((0.9, 0.2, 0.2) if o.touches_edge else (0.95, 0.55, 0.1))
            m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, 0.6
            ma.markers.append(m)

            spd = float(np.linalg.norm(o.vel_cam)) if o.is_moving else 0.0
            t = Marker()
            t.header, t.ns, t.id = header, "labels", i
            t.type, t.action = Marker.TEXT_VIEW_FACING, Marker.ADD
            top_c = o.center_cam + o.R_cam[:, 2] * (float(o.size_mm[2]) / 2000.0 + 0.025)
            t.pose.position.x, t.pose.position.y, t.pose.position.z = (float(v) for v in top_c)
            t.scale.z = 0.02
            t.color.r = t.color.g = t.color.b = t.color.a = 1.0
            v_txt = f" {spd:.2f}m/s" if o.is_moving else ""
            t.text = f"{i} " + "x".join(f"{v:.0f}" for v in o.size_mm) + v_txt
            ma.markers.append(t)

            if o.is_moving and spd > 0.01:
                cur_vel_ids.add(i)
                arr = Marker()
                arr.header, arr.ns, arr.id = header, "velocities", i
                arr.type, arr.action = Marker.ARROW, Marker.ADD
                p0 = o.top_center_cam + 0.01 * o.R_cam[:, 2]
                p1 = p0 + np.asarray(o.vel_cam, float) * 0.3
                arr.points = [
                    Point(x=float(p0[0]), y=float(p0[1]), z=float(p0[2])),
                    Point(x=float(p1[0]), y=float(p1[1]), z=float(p1[2])),
                ]
                arr.scale.x, arr.scale.y, arr.scale.z = 0.008, 0.016, 0.02
                arr.color.r, arr.color.g, arr.color.b, arr.color.a = 0.1, 0.9, 1.0, 0.95
                ma.markers.append(arr)

        for gone_id in (self._pub_mk_ids - cur_ids):
            ma.markers.append(_del_marker(header, "obstacles", gone_id))
            ma.markers.append(_del_marker(header, "labels", gone_id))
        for gone_vid in (self._pub_vel_ids - cur_vel_ids):
            ma.markers.append(_del_marker(header, "velocities", gone_vid))
        if ma.markers:
            self.pub_mk.publish(ma)
        self._pub_mk_ids = cur_ids
        self._pub_vel_ids = cur_vel_ids

    def publish(self, header, tracked):
        T_wo = self.lookup_world_T(header.frame_id)
        items = []
        n_mov = n_occ = 0
        for i, o in tracked:
            if o.is_moving:
                n_mov += 1
            if o.occluded:
                n_occ += 1
            d = dict(id=i, **o.to_dict())
            if T_wo is not None:
                d.update(obstacle_in_world(o, T_wo, self.predict_s))
            items.append(d)
        out = {
            "stamp": header.stamp.sec + header.stamp.nanosec * 1e-9,
            "frame_id": header.frame_id,
            "world_frame": self.world_frame if T_wo is not None else "",
            "predict_s": self.predict_s,
            "obstacles": items,
            "robot_polys_px": self._robot_polys,
            "px_scale": self.k,
        }
        payload = String(data=json.dumps(out, ensure_ascii=False, separators=(",", ":")))
        if fresh_age(out["stamp"], self.get_clock().now().nanoseconds * 1e-9,
                     self.capture_max_age_s) is None:
            return False
        self.pub_json.publish(payload)
        if getattr(self, "v0417", False):
            self._result_publish_time = time.perf_counter()
        if self.v0411:
            published = {i for i, _ in tracked}
            for tr in self.tracker.tracks:
                if tr["id"] in published and tr["miss"] > 0:
                    self.perf.count("held_track_samples")

        if self.pub_mk.get_subscription_count():
            self._publish_markers(header, tracked)
        else:
            self._pub_mk_ids.clear()
            self._pub_vel_ids.clear()

        self.n_pub = len(tracked)
        self.n_mov = n_mov
        self.n_occ = n_occ
        return True

    def report(self):
        if self.times:
            tf_state = f"TF {self.world_frame} OK" if self._T_wo is not None else "chưa có TF world"
            if not self.exclude_robot:
                rob_state = "lọc robot: TẮT"
            elif self.robot_masker is None:
                rob_state = "lọc robot: thiếu STL"
            elif self._robot_tf_ok:
                rob_state = f"lọc robot: {self._robot_tf_ok}/{len(self.robot_masker.link_names)} khâu"
            else:
                rob_state = "lọc robot: chờ TF"
            mov = f", {self.n_mov} đang chuyển động" if self.n_mov else ""
            if self.n_occ:
                mov += f", {self.n_occ} bị robot che (đang giữ)"
            bg = ""
            if self.track_bg and self.det is not None:
                if self.det.shift:
                    z = abs(self.det.d0) * 1000.0
                    bg = f"; ảnh nền dịch {offset_to_mm(self.det.shift, z):+.1f} mm"
                if self.det.workspace is not None:
                    bp = self.det.blind_pct()
                    if bp >= 0.5:
                        bg += f"; vùng mù {bp:.1f} % (chưa thấy mặt ván ở đó lần nào)"
            self.get_logger().info(
                f"{len(self.times)} lần / 10 s, {np.mean(self.times):.1f} ms TB; "
                f"đang có {self.n_pub} vật cản{mov} ({tf_state}; {rob_state}{bg})"
            )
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

