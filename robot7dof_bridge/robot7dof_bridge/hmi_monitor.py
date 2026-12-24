"""Số liệu giám sát cho bản sao số Unity.

1. /robot/clearance (std_msgs/String JSON, rate_hz): khoảng cách robot – vật cản gần nhất, lấy số NHỎ HƠN của hai nguồn:
     a. dịch vụ /scene_tools/compute_distances: FCL của MoveIt trên lưới thật, cùng Planning Scene mà bộ lập đường dùng;
     b. vật cản ĐỘNG trong /obstacles/json: mô hình cầu của robot (safety.robot_spheres), như tầng giám sát trong bridge.
        Cần vì mô phỏng vật cản động không đưa vật vào Planning Scene.
   {"near": true, "d_mm": 57.3, "range_mm": 300, "body": "link5", "other": "wall", "moving": false, "vision": "ok",
    "p": [x, y, z], "q": [x, y, z], "frame": "world"}
     p, q: điểm gần nhất trên robot và trên vật (m). near = false (d_mm = -1): không có gì trong range_mm.
     (Không dùng null: JsonUtility của Unity đọc null thành 0, tức "đang chạm".)
     vision: "ok" | "stale" (đã có luồng vật cản từ camera nhưng nay mất, hoặc Planning Scene không nhận) | "off" (chưa từng có).
     KHÔNG phát gì khi thiếu góc khớp mới hoặc dịch vụ không trả lời -> phía nhận phải coi im lặng là "không biết", không phải "an toàn".
   Vật được phép chạm: trong lúc gắp thả lấy đúng danh sách "excl" của /task/state (vật đang gắp + bóng mờ cam_obs_* của nó),
   nên vật ĐÃ thả vẫn được tính là vật cản. Ngoài lúc gắp thả: bỏ theo tên (target_prefixes, target_ids).

2. /twin/ping -> /twin/pong: trả nguyên chuỗi nhận được + "|<giờ máy ROS>", để Unity đo độ trễ khứ hồi và độ lệch đồng hồ.

3. /task/state: chương trình gắp thả tắt giữa chừng (Ctrl+C, lỗi) thường không kịp gửi tin kết thúc. Khi topic không còn ai phát mà
   trạng thái cuối vẫn là đang chạy, node này gửi thay một tin FAIL với các số đo cuối cùng.

Chỉ để HIỂN THỊ. Tránh va chạm vẫn do MoveIt, CBF-QP và servo_guard; node này không ra lệnh cho robot.
Khoảng cách chỉ tính khi có node đang nghe, nên không tốn CPU lúc không mở Unity.
"""
import json
import math
import time

import numpy as np

from robot7dof_bridge import kin
from robot7dof_bridge.dyn_obstacles import ObstacleStore, parse_obstacles_json
from robot7dof_bridge.safety import box_distance, robot_spheres

ARM = [f"joint{i}" for i in range(1, 8)]


def is_target(oid: str, prefixes, exact) -> bool:
    """Vật gắp / khay: robot phải chạm vào nên không tính là vật cản."""
    s = oid.lower()
    return s in exact or any(s.startswith(p) for p in prefixes)


def closest(rs, prefixes, exact, frame_links=("cam_",)):
    """Cặp gần nhất: (d, khâu, vật, điểm trên khâu, điểm trên vật) hoặc None. Bỏ cặp khâu–khâu, trừ cặp với khung camera
    (khung nằm trong URDF nên MoveIt báo như một khâu, nhưng với robot nó là vật cản)."""
    best = None
    for b, o, okc, d, p, q in zip(rs.body, rs.other, rs.other_chain, rs.distance, rs.point, rs.other_point):
        if okc < 0:
            if is_target(o, prefixes, exact):
                continue
        else:
            bf, of = b.startswith(frame_links), o.startswith(frame_links)
            if bf == of:
                continue
            if bf:
                b, o, p, q = o, b, q, p
        if best is None or d < best[0]:
            best = (d, b, o, (p.x, p.y, p.z), (q.x, q.y, q.z))
    return best


def base_transform(xyz, yaw_deg):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    T = np.eye(4)
    T[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
    T[:3, 3] = xyz
    return T


def closest_moving(q, obstacles, t, T_wb, range_m, ignore=()):
    """Vật cản ĐỘNG gần nhất, cùng dạng kết quả với closest(). t: giờ ROS (s), vật được dự đoán tới t như trong servo_guard."""
    obs = [o for o in obstacles if o.moving and o.oid not in ignore and f"cam_obs_{o.oid}" not in ignore]
    if not obs:
        return None
    C, r, ks = robot_spheres(kin.fk_frames(np.asarray(q, float)))
    C = C @ T_wb[:3, :3].T + T_wb[:3, 3]
    best = None
    for ob in obs:
        d, n = box_distance(C, ob.center_at(t), ob.size / 2.0 + ob.pad_at(t), ob.R())
        gaps = d - r
        if ob.motion not in ("entering", "human"):               # như servo_guard: trụ khâu 1 chỉ xoay tại chỗ, không tiến về vật được
            gaps = np.where(ks >= 2, gaps, np.inf)
        i = int(np.argmin(gaps))
        gap = float(gaps[i])
        if gap <= range_m and (best is None or gap < best[0]):
            best = (gap, f"link{ks[i]}", ob.oid, tuple(C[i] - r[i] * n[i]), tuple(C[i] - d[i] * n[i]))
    return best


def message(best, range_m: float, frame: str, moving: bool = False, vision: str = "off") -> dict:
    out = {"near": False, "d_mm": -1.0, "range_mm": round(1000 * range_m), "body": "", "other": "", "moving": False, "vision": vision,
           "p": [0.0] * 3, "q": [0.0] * 3, "frame": frame}
    if best is not None:
        d, b, o, p, q = best
        out.update(near=True, d_mm=round(1000 * max(d, 0.0), 1), body=b, other=o, moving=bool(moving),
                   p=[round(float(v), 4) for v in p], q=[round(float(v), 4) for v in q])
    return out


class Task:
    """Danh sách vật được phép chạm của bước gắp thả đang chạy."""

    def __init__(self, stale_s: float = 1.0):
        self.stale_s, self.t, self.run, self.excl = stale_s, -1e9, False, ()
        self.last = None

    def update(self, text, now):
        try:
            d = json.loads(text)
            excl = tuple(str(x) for x in d.get("excl", []))
            self.t, self.run, self.excl, self.last = now, d.get("state") == "RUN", excl, d
        except (ValueError, AttributeError, TypeError):
            pass

    def orphan(self, now, other_publishers: int):
        """Tin FAIL thay cho chương trình đã tắt giữa chừng, hoặc None."""
        if self.last is None or self.last.get("state") not in ("RUN", "DETECT") or other_publishers > 0 or now - self.t < self.stale_s:
            return None
        return {**self.last, "state": "FAIL", "why": "chương trình gắp thả đã kết thúc giữa chừng", "remain": 0.0, "excl": []}

    def active(self, now):
        return self.run and now - self.t < self.stale_s


class Vision:
    """Luồng vật cản từ camera có đang tươi không (/vision_scene_sync/status)."""

    def __init__(self, stale_s: float = 1.5):
        self.stale_s, self.t_ok, self.seen_ok, self.ok = stale_s, -1e9, False, False

    def update(self, text, now):
        try:
            self.ok = bool(json.loads(text).get("ok"))
        except (ValueError, AttributeError):
            return
        if self.ok:
            self.t_ok, self.seen_ok = now, True

    def state(self, now):
        if not self.seen_ok:
            return "off"
        return "ok" if now - self.t_ok < self.stale_s else "stale"


def main():
    import rclpy
    from rclpy.node import Node
    from robot7dof_scene_tools.srv import ComputeDistances
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String

    class HmiMonitor(Node):
        def __init__(self):
            super().__init__("hmi_monitor")
            dp = self.declare_parameter
            self.range_m = float(dp("range_m", 0.30).value)
            rate = min(20.0, max(0.5, float(dp("rate_hz", 5.0).value)))
            self.prefixes = tuple(x.lower() for x in dp("target_prefixes", ["yolo_", "cube", "block", "target", "pick", "tray", "khay", "drop"]).value)
            self.exact = {x.lower() for x in dp("target_ids", ["can", "tall"]).value}
            self.T_wb = base_transform(list(dp("base_xyz_m", [0.07, 0.25, 0.0]).value), float(dp("base_yaw_deg", 0.0).value))   # như bridge.yaml
            self.q, self.t_q = None, 0.0
            self.fut, self.t_call, self.warned = None, 0.0, 0.0
            self.call_q, self.call_excl = None, None
            self.task, self.vision, self.store = Task(), Vision(), ObstacleStore(stale_s=0.5)
            self.create_subscription(JointState, "/joint_states", self.on_js, 5)
            self.create_subscription(String, "/task/state", lambda m: self.task.update(m.data, time.monotonic()), 5)
            self.create_subscription(String, "/vision_scene_sync/status", lambda m: self.vision.update(m.data, time.monotonic()), 5)
            self.create_subscription(String, str(dp("obstacles_topic", "/obstacles/json").value), self.on_obs, 5)
            self.pub = self.create_publisher(String, "/robot/clearance", 2)
            self.pub_task = self.create_publisher(String, "/task/state", 5)
            self.pub_pong = self.create_publisher(String, "/twin/pong", 5)
            self.create_subscription(String, "/twin/ping", self.on_ping, 5)
            self.cli = self.create_client(ComputeDistances, "/scene_tools/compute_distances")
            self.create_timer(1.0 / rate, self.tick)

        def ros_s(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def on_ping(self, m):
            self.pub_pong.publish(String(data=f"{m.data[:64]}|{time.time():.3f}"))

        def on_js(self, m):
            i = {n: k for k, n in enumerate(m.name)}
            if all(j in i for j in ARM):
                self.q, self.t_q = [float(m.position[i[j]]) for j in ARM], time.monotonic()

        def on_obs(self, m):
            try:
                t = self.ros_s()
                self.store.update(parse_obstacles_json(json.loads(m.data), t), t)
            except (ValueError, AttributeError, TypeError):
                pass

        def warn(self, text):
            if time.monotonic() - self.warned > 10.0:
                self.warned = time.monotonic()
                self.get_logger().warn(text)

        def tick(self):
            now = time.monotonic()
            gone = self.task.orphan(now, self.count_publishers("/task/state") - 1)      # trừ chính node này
            if gone is not None:
                self.task.last = None
                self.pub_task.publish(String(data=json.dumps(gone, ensure_ascii=False)))
            if self.fut is not None:
                if now - self.t_call < 1.0:
                    return                                       # lần trước chưa xong: không xếp hàng thêm
                self.cli.remove_pending_request(self.fut)
                self.fut = None
                self.warn("scene_tools không trả lời trong 1 s")
            if self.pub.get_subscription_count() == 0 or self.q is None or now - self.t_q > 0.5:
                return
            if not self.cli.service_is_ready():
                self.warn("chưa có /scene_tools/compute_distances: không có số khoảng cách")
                return
            rq = ComputeDistances.Request()
            rq.positions, rq.max_distance, rq.include_self = self.q, self.range_m, True
            self.call_excl = list(self.task.excl) if self.task.active(now) else None
            if self.call_excl:
                rq.ignore = self.call_excl
            self.t_call, self.call_q = now, self.q
            self.fut = self.cli.call_async(rq)
            self.fut.add_done_callback(self.on_done)

        def on_done(self, fut):
            if fut is not self.fut:
                return                                           # đã hết giờ, bỏ kết quả cũ
            self.fut = None
            try:
                rs = fut.result()
            except Exception as e:                               # noqa: BLE001
                self.warn(f"lỗi gọi scene_tools: {e}")
                return
            if rs is None or not rs.frame:
                self.warn("scene_tools báo lỗi (số góc khớp?)")
                return
            best = closest(rs, *((self.prefixes, self.exact) if self.call_excl is None else ((), ())))
            moving, t = False, self.ros_s()
            if not self.store.stale(t):
                mv = closest_moving(self.call_q, self.store.snapshot()[0], t, self.T_wb, self.range_m, self.call_excl or ())
                if mv is not None and (best is None or mv[0] < best[0]):
                    best, moving = mv, True
            self.pub.publish(String(data=json.dumps(message(best, self.range_m, rs.frame, moving, self.vision.state(time.monotonic())))))

    rclpy.init()
    n = HmiMonitor()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
