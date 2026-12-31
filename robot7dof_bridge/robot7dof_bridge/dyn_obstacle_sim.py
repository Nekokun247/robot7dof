"""Giai đoạn 3 — vật cản ĐỘNG mô phỏng: phát /obstacles/json đúng định dạng của robot7dof_vision/obstacle_detector,
để thử bộ điều khiển trực tuyến, tầng giám sát SSM và vision_scene_sync khi chưa có camera / người thật.

    ros2 run robot7dof_bridge dyn_obstacle_sim --scenario cross --speed 0.2
    ros2 run robot7dof_bridge dyn_obstacle_sim --scenario charge --target elbow --speed 0.2 --trigger /tmp/go
    ros2 run robot7dof_bridge dyn_obstacle_sim --scenario list

Kịch bản (toạ độ world, mm; đế robot ở (70, 250, 0)):
  cross    khối đi NGANG qua vùng làm việc (song song trục y) qua điểm --via, rồi ra khỏi vùng.
  stopmid  như cross nhưng DỪNG giữa đường --hold giây (chắn đường robot), rồi đi tiếp (--back: rút lại phía đã vào).
  charge   khối lao THẲNG vào một khâu của robot (--target elbow | wrist | tool, đo lúc kích hoạt từ /joint_states),
           xuất phát cách --dist mm theo hướng --dir, dừng cách tâm khâu --stop-at mm, giữ --hold giây rồi rút ra.
  hand     tay người: đi vào TỪ MÉP ẢNH (motion = "entering", touches_edge) tới --via, giữ --hold giây rồi rút ra;
           tầng SSM coi là người (K = 2 m/s, ISO 13855) ⇒ dừng bảo vệ, tự chạy lại khi tay đã rút.
Trên mô hình thật vật chỉ vào được từ bên PHẢI (y < 0, --dir 90) hoặc bên TRÁI (y > 500, --dir -90): phía sau là đế robot,
phía trước là cột nhôm của khung camera ở (590, 250). Các ca dựng sẵn: test/exp_dynamic.sh.
Đo cảm biến như camera thật: --rate (Hz), --latency (s) giữa lúc đo và lúc phát, nhiễu vị trí --noise-mm; vận tốc do đúng bộ bám của
obstacle_detector ước lượng (robot7dof_vision/obstacles.Tracker). Trước 31/12/2026, hoặc với --crude, hoặc khi thiếu gói đó: sai phân có lọc thô, ở 30 Hz
rung khoảng 0.04 m/s mỗi trục, dự đoán 2.6 s lệch cả chục cm nên robot đổi hướng né liên tục. Ghi trạng thái THẬT (không nhiễu, không trễ) vào --log CSV để đánh giá.

--gz: đồng thời đặt một khối thật trong Gazebo (robot7dof_gazebo, world workcell) và dời nó theo kịch bản, để camera ảo
thấy vật cản; thêm --no-json để KHÔNG phát /obstacles/json (lúc đó obstacle_detector của robot7dof_vision phát, tức
thử cả chuỗi nhận thức camera -> bộ điều khiển).
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from robot7dof_bridge import kin
from robot7dof_bridge.arm_const import BASE_XYZ_M

BASE = np.array(BASE_XYZ_M) * 1000.0         # mm, world -> base_link
SCEN = {
    "cross": "khối đi ngang qua vùng làm việc qua --via (mặc định giữa chỗ gắp và chỗ thả), ra khỏi vùng",
    "stopmid": "như cross, dừng giữa đường --hold giây rồi đi tiếp",
    "charge": "lao thẳng vào khâu robot (--target elbow|wrist|tool), dừng cách --stop-at mm, giữ rồi rút",
    "hand": "tay người đi vào từ mép ảnh tới --via, giữ rồi rút (motion=entering): SSM coi là người, dừng bảo vệ",
}
FRAME_OF = {"elbow": 4, "wrist": 6, "tool": 8}


class Path:
    """Chuyển động thẳng từng đoạn: [(t_bắt_đầu, p0, p1, v)] (mm, mm/s). center(t), vel(t)."""

    def __init__(self):
        self.seg = []

    def add_move(self, p0, p1, v, t0):
        p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
        T = float(np.linalg.norm(p1 - p0)) / max(v, 1e-6)
        self.seg.append((t0, t0 + T, p0, p1))
        return t0 + T

    def add_hold(self, p, T, t0):
        p = np.asarray(p, float)
        self.seg.append((t0, t0 + T, p, p))
        return t0 + T

    def state(self, t):
        if not self.seg:
            return None, None
        if t < self.seg[0][0]:
            return self.seg[0][2].copy(), np.zeros(3)
        for a, b, p0, p1 in self.seg:
            if a <= t <= b:
                u = (t - a) / max(b - a, 1e-9)
                return p0 + u * (p1 - p0), (p1 - p0) / max(b - a, 1e-9)
        return self.seg[-1][3].copy(), np.zeros(3)

    @property
    def t_end(self):
        return self.seg[-1][1] if self.seg else 0.0


class GzMover:
    """Khối tĩnh trong Gazebo, dời bằng dịch vụ /world/<w>/set_pose (gọi không chờ, bỏ lượt khi lần trước chưa xong)."""

    def __init__(self, node, world, name, size_mm, pos_mm):
        from robot7dof_gazebo.shapes import model_sdf
        from ros_gz_interfaces.msg import Entity, EntityFactory
        from ros_gz_interfaces.srv import DeleteEntity, SetEntityPose, SpawnEntity
        self.node, self.name, self.Entity = node, name, Entity
        w = f"/world/{world}"
        self.SetEntityPose, self.DeleteEntity = SetEntityPose, DeleteEntity
        self.pose_cli = node.create_client(SetEntityPose, f"{w}/set_pose")
        self.del_cli = node.create_client(DeleteEntity, f"{w}/remove")
        cli = node.create_client(SpawnEntity, f"{w}/create")
        if not cli.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(f"không thấy {w}/create (chạy gazebo.launch.py trước)")
        req = SpawnEntity.Request()
        req.entity_factory = EntityFactory(name=name, sdf=model_sdf(name, "box", size_mm, pos_mm, 0.0, True,
                                                                    (0.9, 0.3, 0.1, 1)),
                                           allow_renaming=False, pose=self._pose(pos_mm))
        cli.call_async(req)
        self._fut = None

    @staticmethod
    def _pose(pos_mm):
        from geometry_msgs.msg import Pose
        p = Pose()
        p.position.x, p.position.y, p.position.z = (float(v) / 1000.0 for v in pos_mm)
        p.orientation.w = 1.0
        return p

    def move(self, pos_mm):
        if self._fut is not None and not self._fut.done():
            return
        req = self.SetEntityPose.Request()
        req.entity = self.Entity(name=self.name, type=self.Entity.MODEL)
        req.pose = self._pose(pos_mm)
        self._fut = self.pose_cli.call_async(req)

    def remove(self):
        req = self.DeleteEntity.Request()
        req.entity = self.Entity(name=self.name, type=self.Entity.MODEL)
        self.del_cli.call_async(req)


class RealTracker:
    """Bộ bám của obstacle_detector: update(tâm m, cạnh mm, t) -> (tâm m, vận tốc m/s, độ lệch chuẩn m/s, đang chạy)."""

    def __init__(self, rate):
        from robot7dof_vision.obstacles import Obstacle, Tracker
        self.Obstacle, self.tr = Obstacle, Tracker(match_m=0.03, confirm=3, confirm_moving=2, hold=5, default_dt=1.0 / rate)

    def update(self, c, size, t):
        """None: chưa đủ khung để tin là có vật."""
        o = self.Obstacle(c, c + [0, 0, size[2] / 2000.0], tuple(float(x) for x in size), 0.0, np.eye(3), 4000, False, None)
        got = [x for _, x in self.tr.update([o], t)]
        return (got[0].center_cam, got[0].vel_cam, got[0].vel_std_mps, bool(got[0].is_moving)) if got else None


class DynObstacleSim(Node):
    def __init__(self, a):
        super().__init__("dyn_obstacle_sim")
        self.a = a
        self.pub = self.create_publisher(String, a.topic, 10)
        self.pub_m = self.create_publisher(MarkerArray, "/dyn_obstacles/markers", 10)
        self.q = None
        self.create_subscription(JointState, "/joint_states", self._js, 10)
        self.rng = np.random.default_rng(a.seed)
        self.size = np.array(a.size, float)
        self.path = None
        self.t0 = None
        self.t_gone = None                      # lúc vật ra khỏi vùng
        self.queue = []                         # (t_phát, bản tin) để mô phỏng trễ
        self.prev_meas = None
        self.v_est = np.zeros(3)
        try:
            self.trk = None if a.crude else RealTracker(a.rate)
        except Exception as e:                       # noqa: BLE001 - chưa cài gói thị giác
            self.trk = None
            print(f"(không dùng được bộ bám của robot7dof_vision: {e}; ước lượng vận tốc thô)", flush=True)
        self.log = open(a.log, "w") if a.log else None
        if self.log:
            self.log.write("t,x_mm,y_mm,z_mm,vx_mps,vy_mps,vz_mps,lx_mm,ly_mm,lz_mm\n")
        self.gz = None
        if a.gz:                                     # khối thật trong Gazebo (đặt ngoài vùng làm việc tới khi bắt đầu)
            self.gz = GzMover(self, a.gz_world, f"dynobs_{a.oid}", self.size, [900.0, 900.0, self.size[2] / 2])
        self.timer = self.create_timer(1.0 / a.rate, self._tick)
        self.get_logger().info(f"vật cản động mô phỏng: {a.scenario} {SCEN.get(a.scenario, '')}, "
                               f"{a.speed:.2f} m/s, {a.rate:.0f} Hz, trễ {a.latency * 1000:.0f} ms, "
                               f"nhiễu {a.noise_mm} mm" + (f", chờ file {a.trigger}" if a.trigger else ""))
        print("sẵn sàng", flush=True)

    def _js(self, m):
        idx = {k: i for i, k in enumerate(m.name)}
        if all(f"joint{i}" in idx for i in range(1, 8)):
            self.q = np.array([m.position[idx[f"joint{i}"]] for i in range(1, 8)])

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _build(self, t0):
        a, v = self.a, self.a.speed * 1000.0
        P = Path()
        h = self.size[2] / 2.0 + a.z0
        if a.scenario in ("cross", "stopmid", "hand"):
            via = np.array([a.via[0], a.via[1], h])
            d = np.array([math.cos(math.radians(a.dir_deg)), math.sin(math.radians(a.dir_deg)), 0.0])
            p0, p2 = via - d * a.dist, via + d * a.dist
            t = t0
            if a.scenario == "stopmid":
                t = P.add_move(p0, via, v, t)
                t = P.add_hold(via, a.hold, t)
                P.add_move(via, p0 if a.back else p2, v, t)
            elif a.scenario == "hand":                  # tay người: thò vào tới --via, giữ --hold giây, rút ra
                t = P.add_move(p0, via, v, t)
                t = P.add_hold(via, a.hold, t)
                P.add_move(via, p0, v, t)
            else:
                P.add_move(p0, p2, v, t)
        elif a.scenario == "charge":
            if self.q is None:
                return None
            F = kin.fk_frames(self.q)
            c = F[FRAME_OF[a.target]][:3, 3] * 1000.0 + BASE
            d = np.array([math.cos(math.radians(a.dir_deg)), math.sin(math.radians(a.dir_deg)), a.dir_z])
            d /= np.linalg.norm(d)
            p0, p1 = c + d * a.dist, c + d * a.stop_at
            self.get_logger().info(f"lao vào {a.target} tại ({c[0]:.0f}, {c[1]:.0f}, {c[2]:.0f}) mm từ hướng "
                                   f"{np.round(d, 2).tolist()}")
            t = P.add_move(p0, p1, v, t0)
            t = P.add_hold(p1, a.hold, t)
            P.add_move(p1, p0, v, t)
        else:
            raise ValueError(a.scenario)
        return P

    def _obs_dict(self, c, vel, vstd, moving):
        a = self.a
        edge = a.scenario == "hand"
        motion = "entering" if (edge and moving) else ("moving" if moving else "static")
        # camera nhìn từ trên xuống: chỉ biết mặt trên, coi vật là cột đặc tới mặt ván (như obstacle_detector), kể cả khi vật lơ lửng
        top = float(c[2]) + self.size[2] / 2.0
        size, c = [self.size[0], self.size[1], top], [c[0], c[1], top / 2.0]
        return {"id": a.oid, "center_world_mm": [round(float(x), 1) for x in c],
                "size_mm": [round(float(x), 1) for x in size], "yaw_world_deg": 0.0,
                "vel_world_mps": [round(float(x), 4) for x in vel], "vel_std_mps": round(float(vstd), 4),
                "is_moving": bool(moving), "motion": motion, "touches_edge": edge, "occluded": False}

    def _tick(self):
        a = self.a
        t = self.now()
        if self.t_gone is not None:                  # vật đã ra khỏi vùng: camera vẫn phát ảnh trống, vision_scene_sync mới xoá khối
            if not a.no_json:
                self.pub.publish(String(data=json.dumps({"stamp": t, "world_frame": "world", "obstacles": []})))
            if t - self.t_gone > a.empty:
                raise SystemExit
            return
        if self.path is None:
            if a.trigger and not os.path.exists(a.trigger):
                return
            if a.trigger:
                try:
                    os.remove(a.trigger)
                except OSError:
                    pass
            self.path = self._build(t + a.delay)
            if self.path is None:
                return
            self.t0 = t
            self.get_logger().info(f"bắt đầu, kết thúc sau {self.path.t_end - t:.1f} s")
            print(f"bắt đầu {time.time():.3f}", flush=True)
        c, v = self.path.state(t)
        if self.gz is not None:
            self.gz.move(c)
        if self.log:
            self.log.write(f"{time.time():.4f},{c[0]:.2f},{c[1]:.2f},{c[2]:.2f},{v[0] / 1000:.4f},{v[1] / 1000:.4f},"
                           f"{v[2] / 1000:.4f},{self.size[0]:.1f},{self.size[1]:.1f},{self.size[2]:.1f}\n")
        # đo như camera: nhiễu vị trí, vận tốc từ sai phân có lọc
        meas = c + self.rng.normal(0.0, a.noise_mm, 3)
        if self.prev_meas is not None:
            dt = t - self.prev_meas[0]
            if dt > 1e-4:
                raw = (meas - self.prev_meas[1]) / dt / 1000.0
                self.v_est = 0.6 * self.v_est + 0.4 * raw
        self.prev_meas = (t, meas)
        speed = float(np.linalg.norm(self.v_est))
        moving = speed >= 0.03 or float(np.linalg.norm(v)) > 1e-6
        vstd = max(0.01, a.noise_mm / 1000.0 * a.rate * 0.5)       # độ lệch chuẩn vận tốc sai phân có lọc
        obs = [self._obs_dict(meas, self.v_est if moving else np.zeros(3), vstd, moving)]
        if self.trk is not None:
            r = self.trk.update(meas / 1000.0, self.size, t)
            obs = [] if r is None else [self._obs_dict(1000.0 * r[0], r[1] if r[3] else np.zeros(3), r[2], r[3])]
        out = {"stamp": t, "frame_id": "sim", "world_frame": "world", "predict_s": 0.0,
               "obstacles": obs,
               "robot_polys_px": []}
        if not a.no_json:
            self.queue.append((t + a.latency, json.dumps(out)))
        while self.queue and self.queue[0][0] <= t + 1e-4:
            self.pub.publish(String(data=self.queue.pop(0)[1]))
        self._markers(c)
        if t > self.path.t_end + a.linger and not a.loop:
            self.get_logger().info("kịch bản xong")
            print("xong", flush=True)
            self.t_gone = t
            if self.log:
                self.log.close()
                self.log = None
            self.pub_m.publish(MarkerArray(markers=[Marker(ns="dyn_obstacle", id=0, action=Marker.DELETE)]))
            if self.gz is not None:
                self.gz.remove()
            return
        if a.loop and t > self.path.t_end + a.linger:
            self.path = self._build(t + a.delay)

    def _markers(self, c):
        m = Marker()
        m.header.frame_id = "world"
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = "dyn_obstacle", 0, Marker.CUBE, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = [float(x) / 1000.0 for x in c]
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = [float(x) / 1000.0 for x in self.size]
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.3, 0.1, 0.8
        self.pub_m.publish(MarkerArray(markers=[m]))


def parser():
    ap = argparse.ArgumentParser(description="vật cản động mô phỏng (/obstacles/json)")
    ap.add_argument("--scenario", default="cross", help="cross | stopmid | charge | hand | list")
    ap.add_argument("--speed", type=float, default=0.2, help="m/s")
    ap.add_argument("--size", type=float, nargs=3, default=[60.0, 60.0, 200.0], help="mm")
    ap.add_argument("--z0", type=float, default=0.0, help="mm: độ cao đáy khối (0 = đặt trên ván)")
    ap.add_argument("--via", type=float, nargs=2, default=[400.0, 250.0], help="mm, world: điểm khối đi qua")
    ap.add_argument("--dir", dest="dir_deg", type=float, default=90.0, help="độ: hướng chuyển động (cross) / hướng xuất phát (charge)")
    ap.add_argument("--dir-z", type=float, default=0.0, help="charge: thành phần z của hướng xuất phát")
    ap.add_argument("--dist", type=float, default=350.0, help="mm: nửa quãng đi (cross) / khoảng xuất phát (charge)")
    ap.add_argument("--target", default="elbow", choices=list(FRAME_OF))
    ap.add_argument("--stop-at", type=float, default=90.0, help="mm: charge dừng cách tâm khâu")
    ap.add_argument("--hold", type=float, default=2.0, help="s")
    ap.add_argument("--delay", type=float, default=0.0, help="s sau khi kích hoạt")
    ap.add_argument("--linger", type=float, default=0.5, help="s phát tiếp sau khi xong")
    ap.add_argument("--back", action="store_true", help="stopmid: sau khi dừng thì rút lại phía đã vào")
    ap.add_argument("--empty", type=float, default=5.0, help="s phát tiếp ảnh trống sau khi vật ra khỏi vùng")
    ap.add_argument("--rate", type=float, default=30.0, help="Hz (camera)")
    ap.add_argument("--latency", type=float, default=0.06, help="s: trễ đo -> phát (camera + xử lý)")
    ap.add_argument("--noise-mm", type=float, default=2.0)
    ap.add_argument("--crude", action="store_true", help="ước lượng vận tốc thô như trước 31/12/2026")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--oid", default="900")
    ap.add_argument("--topic", default="/obstacles/json")
    ap.add_argument("--trigger", default=None, help="chỉ bắt đầu khi file này xuất hiện")
    ap.add_argument("--log", default=None, help="CSV trạng thái thật để đánh giá")
    ap.add_argument("--loop", action="store_true")
    ap.add_argument("--gz", action="store_true", help="đặt và dời một khối thật trong Gazebo (camera ảo thấy được)")
    ap.add_argument("--gz-world", default="workcell")
    ap.add_argument("--no-json", action="store_true", help="không phát /obstacles/json (để obstacle_detector phát)")
    return ap


def main(argv=None):
    argv = rclpy.utilities.remove_ros_args(sys.argv if argv is None else argv)[1:]
    a = parser().parse_args(argv)
    if a.scenario == "list":
        for k, v in SCEN.items():
            print(f"{k}: {v}")
        return
    if a.scenario not in SCEN:
        print("kịch bản:", ", ".join(SCEN))
        return 2
    rclpy.init()
    n = DynObstacleSim(a)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        if n.log:
            n.log.close()
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
