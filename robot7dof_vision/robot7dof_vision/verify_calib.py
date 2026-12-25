"""Kiểm chứng hiệu chuẩn camera -> world bằng các marker rời (mặc định id 40–43, 40 mm).

    ros2 run robot7dof_vision verify_calib --ros-args -p mode:=camera|ruler|approach|j1|align|measure

  camera  : chỉ in tọa độ tâm marker trong world theo 2 cách (PnP và ảnh độ sâu).
  ruler   : so với tọa độ đo bằng thước khai trong calib.yaml (verify.ruler_xy_mm).
  approach: đặt một vật đứng ngay tâm marker, nhập chiều cao; robot TỰ TỚI, hạ kẹp mở xuống quanh vật ở đúng chỗ camera báo rồi
            đứng yên (không kẹp); bạn đo khe hở hai bên. Đo sai số camera - robot. Cần robot.launch.py đang chạy.
  j1      : như approach nhưng chỉ đo độ rơ J1: cùng một vật, vào đích xen kẽ hai chiều của J1. Không phụ thuộc camera.
  align   : bạn đưa mũi nhọn ở đầu kẹp tới ngay trên tâm từng marker rồi Enter; công cụ đọc
            TF world -> tool (động học thuận của robot thật) và tính sai số.
  measure : công cụ in điểm đích; bạn cho robot tới đó bằng lệnh di chuyển của mình, đo lệch
            bằng thước rồi nhập dx dy (mm).
Cần TF world -> camera đang chạy (camera_tf.launch.py).
"""
import csv
import datetime
import math
import os
import sys
import threading
import time

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener

from .aruco_compat import MarkerDetector
from .board import load_config
from .geometry import transform_points
from .ros_utils import (stop_spin, DATA_DIR, camera_info_KD, depth_msg_to_m, image_to_numpy, lookup_T,
                        spin_in_thread, stamp_s)
from .vision_core import (deproject, depth_at, estimate_marker_center, quad_center,
                          ray_plane_world)


class VerifyCalib(Node):
    def __init__(self):
        super().__init__("verify_calib")
        self.declare_parameter("config", "")
        self.declare_parameter("frames", 20)
        self.declare_parameter("mode", "camera")
        self.declare_parameter("tip_offset_mm", 0.0)
        self.declare_parameter("hover_mm", 10.0)
        self.declare_parameter("j1_takeup_deg", 1.5)          # mode approach: quay lấy rơ J1 trước khi hạ (độ, dấu = chiều; 0: tắt)
        self.declare_parameter("object_width_mm", 28.0)       # mode approach: bề rộng vật (mặc định khi hỏi)
        cfg_path = self.get_parameter("config").value
        if not cfg_path:
            from ament_index_python.packages import get_package_share_directory
            cfg_path = os.path.join(get_package_share_directory("robot7dof_vision"),
                                    "config", "calib.yaml")
        self.cfg, _, self.verify = load_config(cfg_path)
        fr = self.cfg.get("frames", {})
        tp = self.cfg.get("topics", {})
        self.world = fr.get("world", "world")
        self.tool = fr.get("tool", "tool_link")
        self.n_target = int(self.get_parameter("frames").value)
        self.det = MarkerDetector(self.verify.dictionary)
        self.K = self.D = None
        self.depth = None
        self.z_plane = float(self.cfg.get("placement", {}).get("z_mm", 0.0)) / 1000.0
        self.obs = {i: self._empty() for i in self.verify.ids}
        self.n_frames = 0
        self.collect = threading.Event()
        self.lock = threading.Lock()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(CameraInfo, tp.get("color_info", "/camera/color/camera_info"),
                                 self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, tp.get("depth", "/camera/depth/image_raw"),
                                 self.on_depth, qos_profile_sensor_data)
        self.create_subscription(Image, tp.get("color", "/camera/color/image_raw"),
                                 self.on_color, qos_profile_sensor_data)

    def release_camera(self):
        for s in list(self.subscriptions):
            if s.topic_name.startswith("/camera"):
                self.destroy_subscription(s)

    @staticmethod
    def _empty():
        return {"ray": [], "pnp": [], "depth": [], "rms": []}

    def on_info(self, msg):
        if self.K is None:
            self.K, self.D = camera_info_KD(msg)

    def on_depth(self, msg):
        try:
            self.depth = (stamp_s(msg), msg.header.frame_id, depth_msg_to_m(msg))
        except ValueError:
            pass

    def on_color(self, msg):
        if self.K is None or not self.collect.is_set():
            return
        T_wo = lookup_T(self.tf_buffer, self.world, msg.header.frame_id, timeout_s=0.5)
        if T_wo is None:
            self.get_logger().warn(f"chưa có TF {self.world} <- {msg.header.frame_id}: "
                                   "đã chạy camera_tf.launch.py chưa?", throttle_duration_sec=2.0)
            return
        img = image_to_numpy(msg)
        det = self.det.detect(img)
        dm = None
        if self.depth is not None:
            t_d, f_d, arr = self.depth
            if (abs(t_d - stamp_s(msg)) < 0.1 and f_d == msg.header.frame_id
                    and arr.shape[:2] == (msg.height, msg.width)):
                dm = arr
        with self.lock:
            for i in self.verify.ids:
                if i not in det:
                    continue
                r = estimate_marker_center(det[i], self.verify.marker_mm / 1000.0, self.K, self.D)
                if r is None:
                    continue
                c_opt, rms = r
                u, v = quad_center(det[i])
                ray = ray_plane_world(u, v, self.K, self.D, T_wo, self.z_plane)
                if ray is None:
                    continue
                self.obs[i]["ray"].append(ray)
                self.obs[i]["pnp"].append(transform_points(T_wo, c_opt)[0])
                self.obs[i]["rms"].append(rms)
                if dm is not None:
                    z = depth_at(dm, u, v, win=3)
                    if math.isfinite(z):
                        self.obs[i]["depth"].append(transform_points(T_wo, deproject(u, v, z, self.K, self.D))[0])
            self.n_frames += 1
            if self.n_frames >= self.n_target:
                self.collect.clear()

    def measure(self):
        with self.lock:
            for i in self.obs:
                self.obs[i] = self._empty()
            self.n_frames = 0
        self.collect.set()
        t_end = time.time() + 30
        while self.collect.is_set() and time.time() < t_end:
            time.sleep(0.05)
        self.collect.clear()
        res = {}
        with self.lock:
            for i, o in self.obs.items():
                if not o["ray"]:
                    continue
                ray = np.array(o["ray"]) * 1000
                med = np.median(ray, axis=0)
                res[i] = {
                    "cam": med,                                   # tia ∩ mặt ván: ước lượng chính
                    "pnp": np.median(np.array(o["pnp"]), axis=0) * 1000,
                    "depth": np.median(np.array(o["depth"]), axis=0) * 1000 if o["depth"] else None,
                    "n": len(o["ray"]), "rms": float(np.mean(o["rms"])),
                    "spread": float(np.max(np.linalg.norm(ray - med, axis=1))),
                }
        return res


def fmt(p):
    return "      —          " if p is None else f"{p[0]:7.1f} {p[1]:7.1f} {p[2]:6.1f}"


def save_csv(rows, header):
    os.makedirs(DATA_DIR, exist_ok=True)
    path = os.path.join(DATA_DIR, f"verify_{datetime.datetime.now():%Y%m%d_%H%M%S}.csv")
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)
    return path


def summary(name, errs):
    if not errs:
        return
    a = np.array(errs)
    print(f"{name}: RMS {math.sqrt(np.mean(a ** 2)):.2f} mm, lớn nhất {a.max():.2f} mm, n={a.size}")


def main(args=None):
    # Không để rclpy bắt Ctrl+C: nó đóng ROS trước, mode approach không còn gửi được lệnh dừng robot
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = VerifyCalib()
    ex, th = spin_in_thread(node)
    mode = node.get_parameter("mode").value
    try:
        if not _wait_info(node):
            return 1
        print(f"đo {node.n_target} khung ...", flush=True)
        res = node.measure()
        if not res:
            print("không thấy marker kiểm chứng nào (id "
                  f"{node.verify.ids}, {node.verify.dictionary})")
            return 1
        print("\nTâm marker trong world (mm)   tia ∩ mặt ván (x y z)     ảnh độ sâu (x y z)    "
              "|tia−sâu|  z PnP đơn  chiếu lại  dao động")
        rows = []
        for i, r in sorted(res.items()):
            d = r["depth"]
            dd = float(np.linalg.norm(r["cam"] - d)) if d is not None else float("nan")
            print(f"  id {i:3d}  (n={r['n']:3d})      {fmt(r['cam'])}   {fmt(d)}   {dd:6.1f}   "
                  f"{r['pnp'][2]:7.1f}   {r['rms']:5.2f} px  {r['spread']:4.1f} mm")
            rows.append([i, *np.round(r["cam"], 2), *(np.round(d, 2) if d is not None else ["", "", ""]),
                         round(dd, 2), round(float(r["pnp"][2]), 2)])
        print("  tia ∩ mặt ván: dùng hiệu chuẩn + pixel tâm marker, z cố định = placement.z_mm (ước lượng "
              "chính).\n  ảnh độ sâu: z phải gần placement.z_mm; |tia−sâu| lớn = ảnh độ sâu lệch/chưa căn. "
              "z PnP đơn chỉ để tham khảo (marker nhỏ, sai vài mm là bình thường).")
        hdr = ["id", "cam_x", "cam_y", "cam_z", "depth_x", "depth_y", "depth_z", "cam_depth_mm", "pnp_z"]

        if mode == "ruler":
            ref = {int(k): v for k, v in (node.cfg.get("verify", {}).get("ruler_xy_mm") or {}).items()}
            errs = []
            print("\nSo với thước (verify.ruler_xy_mm):")
            for i, r in sorted(res.items()):
                if i not in ref:
                    continue
                e = r["cam"][:2] - np.array(ref[i], dtype=float)
                errs.append(float(np.linalg.norm(e)))
                print(f"  id {i}: thước ({ref[i][0]:.1f}, {ref[i][1]:.1f})  camera ({r['cam'][0]:.1f}, "
                      f"{r['cam'][1]:.1f})  lệch dx={e[0]:+.1f} dy={e[1]:+.1f}  |e|={errs[-1]:.1f} mm")
                rows.append([f"ruler{i}", *ref[i], "", *np.round(e, 2), "", round(errs[-1], 2)])
            summary("Sai số camera so với thước (XY)", errs)
            if not ref:
                print("  chưa khai verify.ruler_xy_mm trong calib.yaml")

        elif mode in ("approach", "grip", "j1"):              # "grip": tên cũ, nay cũng không kẹp
            try:
                from robot7dof_bridge import calib_approach
            except ImportError as e:
                print(f"mode approach cần gói robot7dof_bridge đã build và source ({e})")
                return 1
            stop_spin(ex, th)                                  # đo camera đã xong: thôi nhận ảnh, nhường CPU cho điều khiển robot
            node.release_camera()
            got = calib_approach.run({i: (float(r["cam"][0]), float(r["cam"][1])) for i, r in res.items()},
                                 width=float(node.get_parameter("object_width_mm").value),
                                 j1_takeup=float(node.get_parameter("j1_takeup_deg").value), j1_test=mode == "j1")
            if mode == "j1":
                for g in got:
                    for n, (sgn, d) in enumerate(g.j1.rows, 1):
                        rows.append([f"j1_{g.id}_{n}{'+' if sgn > 0 else '-'}", *(["", "", round(d, 2), ""] if g.j1.axis == 0 else
                                                                                   ["", "", "", round(d, 2)]), "", "", ""])
                got = []
            for g in got:
                tcp = [round(g.tcp[k], 2) if k in g.tcp else "" for k in (0, 1)]
                e = [round(float(v), 2) if math.isfinite(v) else "" for v in g.err]
                full = np.all(np.isfinite(g.err))
                off = [round(g.shift[k], 2) if k in g.shift else "" for k in (0, 1)]
                rows.append([f"approach{g.id}", *tcp, *off, *e, round(float(np.linalg.norm(g.err)), 2) if full else ""])
            if got:
                print("\nSai số robot − camera tại tâm marker (mm):")
                for g in got:
                    print(f"  id {g.id}: " + "  ".join(f"d{n} = {v:+.1f}" if math.isfinite(v) else f"d{n} = —"
                                                       for n, v in zip("xy", g.err)))
                summary("Sai số camera so với robot (XY)",
                        [float(np.linalg.norm(g.err)) for g in got if np.all(np.isfinite(g.err))])
                m, rest = calib_approach.common_offset([g.err for g in got])
                if m is not None:
                    print(f"  lệch chung: dx = {m[0]:+.1f}  dy = {m[1]:+.1f} mm; trừ lệch chung còn RMS {rest:.1f} mm")
                    if rest <= 0.7 and float(np.linalg.norm(m)) > 1.0:
                        print(f"  các marker lệch giống nhau: bù được bằng  ros2 run robot7dof_vision shift_calib {m[0]:.1f} {m[1]:.1f}")

        elif mode in ("align", "measure"):
            hover = float(node.get_parameter("hover_mm").value)
            tip = float(node.get_parameter("tip_offset_mm").value)
            errs = []
            for i, r in sorted(res.items()):
                tgt = r["cam"] + np.array([0, 0, hover])
                print(f"\n--- marker id {i}: tâm camera ({r['cam'][0]:.1f}, {r['cam'][1]:.1f}, "
                      f"{r['cam'][2]:.1f}) mm")
                if mode == "measure":
                    print(f"    mũi nhọn cần tới ({tgt[0]:.1f}, {tgt[1]:.1f}, {tgt[2]:.1f}) mm -> cho "
                          f"{node.tool} tới ({tgt[0]:.1f}, {tgt[1]:.1f}, {tgt[2] + tip:.1f}) mm, tay kẹp "
                          "hướng thẳng xuống (rpy 180 0 0).")
                    s = input("    đo lệch mũi nhọn so với tâm marker theo trục world, nhập 'dx dy' (mm), "
                              "Enter trống = bỏ qua: ").strip()
                    if not s:
                        continue
                    dx, dy = (float(v) for v in s.replace(",", " ").split()[:2])
                    e = math.hypot(dx, dy)
                    errs.append(e)
                    rows.append([f"meas{i}", *np.round(tgt, 2), dx, dy, "", round(e, 2)])
                    print(f"    |e| = {e:.1f} mm")
                else:
                    s = input("    đưa mũi nhọn tới NGAY TRÊN tâm marker (cách giấy vài mm) rồi Enter, "
                              "'s' = bỏ qua: ").strip().lower()
                    if s == "s":
                        continue
                    T = lookup_T(node.tf_buffer, node.world, node.tool, timeout_s=2.0)
                    if T is None:
                        print(f"    không đọc được TF {node.world} -> {node.tool}")
                        continue
                    p = transform_points(T, [0, 0, tip / 1000.0])[0] * 1000
                    e = p[:2] - r["cam"][:2]
                    errs.append(float(np.linalg.norm(e)))
                    rows.append([f"align{i}", *np.round(p, 2), *np.round(e, 2), round(p[2] - r["cam"][2], 2),
                                 round(errs[-1], 2)])
                    print(f"    mũi nhọn (FK) ({p[0]:.1f}, {p[1]:.1f}, {p[2]:.1f}) mm -> lệch dx={e[0]:+.1f} "
                          f"dy={e[1]:+.1f} |e|={errs[-1]:.1f} mm, cao hơn tâm marker {p[2] - r['cam'][2]:.1f} mm")
            summary("Sai số camera so với robot (XY)", errs)

        print(f"\nđã ghi: {save_csv(rows, hdr)}")
        return 0
    except (KeyboardInterrupt, EOFError):
        print("\nđã huỷ")
        return 1
    finally:
        stop_spin(ex, th)
        node.destroy_node()
        rclpy.try_shutdown()


def _wait_info(node):
    t_end = time.time() + 10
    while node.K is None and time.time() < t_end:
        time.sleep(0.1)
    if node.K is None:
        print("chưa nhận được camera_info sau 10 s: camera đã chạy chưa?")
        return False
    return True


if __name__ == "__main__":
    sys.exit(main())
