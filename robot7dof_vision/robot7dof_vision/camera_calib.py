"""Hiệu chuẩn camera -> world bằng bảng ArUco đặt phẳng trên ván.

    ros2 run robot7dof_vision camera_calib --ros-args -p config:=<calib.yaml>

Mỗi khung ảnh: phát hiện marker -> solvePnP -> T_opt_board. Sau N khung lấy trung bình,
ghép với vị trí bảng trong world (đo bằng thước, khai trong calib.yaml) để có
T_world_cameralink, ghi ra ~/.ros/robot7dof_vision/camera_world.yaml.
"""
import datetime
import math
import os
import sys
import threading

import numpy as np
import yaml

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener

from .aruco_compat import MarkerDetector
from .board import load_config
from .geometry import (R_to_quat, R_to_rpy_deg, inv_T, make_T, mean_pose, rpy_deg_to_R,
                       transform_points)
from .ros_utils import (stop_spin, DATA_DIR, camera_info_KD, depth_msg_to_m, image_to_numpy, lookup_T,
                        stamp_s)
from .vision_core import depth_at, estimate_board_pose

DEFAULT_CFG = ""


def board_in_world(cfg):
    p = cfg.get("placement", {})
    R = rpy_deg_to_R(float(p.get("roll_deg", 0.0)), float(p.get("pitch_deg", 0.0)),
                     float(p.get("yaw_deg", 0.0)))
    t = np.array([float(p.get("x_mm", 0.0)), float(p.get("y_mm", 0.0)),
                  float(p.get("z_mm", 0.0))]) / 1000.0
    return make_T(R, t)


class CameraCalib(Node):
    def __init__(self):
        super().__init__("camera_calib")
        self.declare_parameter("config", DEFAULT_CFG)
        self.declare_parameter("frames", 30)
        self.declare_parameter("min_markers", 4)
        self.declare_parameter("output", os.path.join(DATA_DIR, "camera_world.yaml"))
        self.declare_parameter("timeout_s", 60.0)
        cfg_path = self.get_parameter("config").value
        if not cfg_path:
            from ament_index_python.packages import get_package_share_directory
            cfg_path = os.path.join(get_package_share_directory("robot7dof_vision"),
                                    "config", "calib.yaml")
        self.cfg_path = cfg_path
        self.cfg, self.board, _ = load_config(cfg_path)
        fr = self.cfg.get("frames", {})
        tp = self.cfg.get("topics", {})
        self.world = fr.get("world", "world")
        self.link = fr.get("camera_link", "camera_link")
        self.optical = fr.get("color_optical", "camera_color_optical_frame")
        self.n_target = int(self.get_parameter("frames").value)
        self.min_markers = int(self.get_parameter("min_markers").value)

        self.det = MarkerDetector(self.board.dictionary)
        self.K = self.D = None
        self.info_frame = None
        self.depth = None  # (stamp, frame_id, array m)
        self.samples = []   # dict(T, rms, n, depth_res)
        self.lock = threading.Lock()
        self.done = threading.Event()
        self.n_seen = 0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(CameraInfo, tp.get("color_info", "/camera/color/camera_info"),
                                 self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, tp.get("depth", "/camera/depth_filtered/image_raw"),
                                 self.on_depth, qos_profile_sensor_data)
        self.create_subscription(Image, tp.get("color", "/camera/color/image_raw"),
                                 self.on_color, qos_profile_sensor_data)
        self.get_logger().info(
            f"cấu hình: {cfg_path}\n  bảng {self.board.cols}x{self.board.rows}, "
            f"marker {self.board.sx:.2f}x{self.board.sy:.2f} mm, "
            f"gap {self.board.gx:.2f}x{self.board.gy:.2f} mm "
            f"(pitch {self.board.pitch_x:.2f}x{self.board.pitch_y:.2f} mm), "
            f"{self.board.dictionary}; cần {self.n_target} khung")

    def on_info(self, msg):
        if self.K is None:
            self.K, self.D = camera_info_KD(msg)
            self.info_frame = msg.header.frame_id
            self.get_logger().info(
                f"camera_info: {msg.width}x{msg.height}, fx={self.K[0, 0]:.1f} fy={self.K[1, 1]:.1f} "
                f"cx={self.K[0, 2]:.1f} cy={self.K[1, 2]:.1f}, méo {msg.distortion_model} "
                f"{np.round(self.D, 4).tolist()}, frame {msg.header.frame_id}")
            if not np.any(self.K):
                self.get_logger().error("camera_info toàn số 0: driver chưa đọc được thông số nội")

    def on_depth(self, msg):
        try:
            self.depth = (stamp_s(msg), msg.header.frame_id, depth_msg_to_m(msg))
        except ValueError as e:
            self.get_logger().warn(str(e), throttle_duration_sec=5.0)

    def on_color(self, msg):
        if self.K is None or self.done.is_set():
            return
        img = image_to_numpy(msg)
        det = self.det.detect(img)
        self.n_seen += 1
        res = estimate_board_pose(det, self.board, self.K, self.D, self.min_markers)
        if res is None:
            found = [i for i in det if i in self.board.ids]
            self.get_logger().warn(
                f"khung {self.n_seen}: thấy {len(found)} marker của bảng {sorted(found)}, cần ≥ "
                f"{self.min_markers}", throttle_duration_sec=2.0)
            return
        res["depth"] = self.depth_check(res, det, msg)
        with self.lock:
            self.samples.append(res)
            n = len(self.samples)
        if n % 5 == 0 or n == 1:
            self.get_logger().info(f"{n}/{self.n_target} khung: {res['n']} marker, "
                                   f"sai số chiếu lại {res['rms']:.3f} px")
        if n >= self.n_target:
            self.done.set()

    def depth_check(self, res, det, color_msg):
        """So độ sâu đo được tại tâm marker với khoảng cách suy ra từ PnP (cùng khung)."""
        if self.depth is None:
            return None
        t_d, frame_d, dm = self.depth
        if abs(t_d - stamp_s(color_msg)) > 0.1:
            return None
        if frame_d != color_msg.header.frame_id or dm.shape[:2] != (color_msg.height, color_msg.width):
            return {"skip": f"ảnh độ sâu ({frame_d}, {dm.shape[1]}x{dm.shape[0]}) chưa căn theo ảnh "
                            f"màu ({color_msg.header.frame_id}, {color_msg.width}x{color_msg.height})"}
        out = []
        for i in res["ids"]:
            c_px = det[i].mean(axis=0)
            c_b = self.board.corners_mm(i).mean(axis=0) / 1000.0
            z_pred = transform_points(res["T"], c_b)[0, 2]
            z_meas = depth_at(dm, c_px[0], c_px[1], win=3)
            if math.isfinite(z_meas):
                out.append(z_meas - z_pred)
        return {"diff": out}

    # ------------------------------------------------------------------ kết quả
    def finish(self):
        with self.lock:
            S = list(self.samples)
        if not S:
            self.get_logger().error("không có khung nào hợp lệ")
            return False
        T_ob, std_t, std_r = mean_pose([s["T"] for s in S])
        rms = float(np.mean([s["rms"] for s in S]))
        nmk = float(np.mean([s["n"] for s in S]))

        T_wb = board_in_world(self.cfg)
        T_wo = T_wb @ inv_T(T_ob)                  # world <- optical
        T_ol = lookup_T(self.tf_buffer, self.optical, self.link, timeout_s=3.0)
        if T_ol is None:
            self.get_logger().warn(
                f"không tra được TF {self.optical} <- {self.link} (driver chưa phát TF?). "
                f"Ghi biến đổi world -> {self.optical} trực tiếp.")
            child, T_wc = self.optical, T_wo
        else:
            child, T_wc = self.link, T_wo @ T_ol

        cam_pos_mm = T_wo[:3, 3] * 1000
        view = T_wo[:3, :3] @ np.array([0, 0, 1.0])
        tilt = math.degrees(math.acos(max(-1, min(1, -view[2]))))

        diffs = [d for s in S if s.get("depth") and "diff" in s["depth"] for d in s["depth"]["diff"]]
        skip = next((s["depth"]["skip"] for s in S if s.get("depth") and "skip" in s["depth"]), None)
        dstat = None
        if diffs:
            a = np.array(diffs) * 1000
            dstat = {"mean_mm": round(float(a.mean()), 2), "std_mm": round(float(a.std()), 2),
                     "n": int(a.size)}

        q = R_to_quat(T_wc[:3, :3])
        rpy = R_to_rpy_deg(T_wc[:3, :3])
        out = {
            "camera_world": {
                "parent": self.world, "child": child,
                "xyz_m": [round(float(v), 6) for v in T_wc[:3, 3]],
                "quat_xyzw": [round(float(v), 8) for v in q],
                "rpy_deg": [round(float(v), 4) for v in rpy],
            },
            "stats": {
                "date": datetime.datetime.now().isoformat(timespec="seconds"),
                "frames": len(S), "markers_mean": round(nmk, 1),
                "reproj_rms_px": round(rms, 4), "trans_std_mm": round(std_t * 1000, 3),
                "rot_std_deg": round(std_r, 4),
                "optical_in_world_mm": [round(float(v), 1) for v in cam_pos_mm],
                "optical_tilt_deg": round(tilt, 2),
                "depth_minus_pnp": dstat,
            },
            "board": {**self.board.__dict__}, "placement": self.cfg.get("placement", {}),
            "config": self.cfg_path,
        }
        path = self.get_parameter("output").value
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w", encoding="utf-8") as f:
            yaml.safe_dump(out, f, allow_unicode=True, sort_keys=False)

        ok = lambda c: "✓" if c else "✗"
        lines = [
            "",
            "================ KẾT QUẢ HIỆU CHUẨN CAMERA -> WORLD ================",
            f"khung dùng: {len(S)} (đã xem {self.n_seen}), trung bình {nmk:.1f} marker/khung",
            f"{ok(rms < 1.0)} sai số chiếu lại      {rms:.3f} px      (đạt < 1.0)",
            f"{ok(std_t * 1000 < 1.0)} dao động vị trí      {std_t * 1000:.3f} mm     (đạt < 1.0)",
            f"{ok(std_r < 0.1)} dao động góc         {std_r:.4f} °     (đạt < 0.1)",
            f"  tâm quang học trong world: x={cam_pos_mm[0]:.1f} y={cam_pos_mm[1]:.1f} "
            f"z={cam_pos_mm[2]:.1f} mm",
            f"  trục nhìn lệch phương thẳng đứng: {tilt:.2f} °",
        ]
        if dstat:
            lines.append(f"{ok(abs(dstat['mean_mm']) < 5)} độ sâu − PnP tại tâm marker: "
                         f"{dstat['mean_mm']:+.2f} ± {dstat['std_mm']:.2f} mm (n={dstat['n']}, đạt |TB| < 5)")
        elif skip:
            lines.append(f"  (bỏ kiểm tra độ sâu: {skip}; kiểm tra align:=sw/hw và topics.depth)")
        else:
            lines.append("  (bỏ kiểm tra độ sâu: không có ảnh độ sâu cùng lúc)")
        lines += [
            f"TF tĩnh: {self.world} -> {child}",
            f"  xyz (m)   = {out['camera_world']['xyz_m']}",
            f"  quat xyzw = {out['camera_world']['quat_xyzw']}",
            f"  rpy (°)   = {out['camera_world']['rpy_deg']}",
            f"đã ghi: {path}",
            "Chạy TF tĩnh: ros2 launch robot7dof_vision camera_tf.launch.py",
            "====================================================================",
        ]
        print("\n".join(lines), flush=True)
        return True


def main(args=None):
    rclpy.init(args=args)
    node = CameraCalib()
    from .ros_utils import spin_in_thread
    ex, th = spin_in_thread(node)
    timeout = float(node.get_parameter("timeout_s").value)
    finished = node.done.wait(timeout)
    if not finished:
        with node.lock:
            n = len(node.samples)
        node.get_logger().warn(f"hết {timeout:.0f} s mới có {n}/{node.n_target} khung")
        if node.K is None:
            node.get_logger().error("chưa nhận được camera_info: kiểm tra topic trong calib.yaml")
    ok = node.finish()
    stop_spin(ex, th)
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()