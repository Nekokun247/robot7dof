"""Số liệu giám sát cho bản sao số Unity.

1. /robot/clearance (std_msgs/String JSON, rate_hz): khoảng cách robot – vật cản gần nhất, lấy số NHỎ HƠN của hai nguồn:
     a. dịch vụ /scene_tools/compute_distances: FCL của MoveIt trên lưới thật, cùng Planning Scene mà bộ lập đường dùng;
     b. vật cản ĐỘNG trong /obstacles/json: mô hình cầu của robot (safety.robot_spheres), như tầng giám sát trong bridge.
        Cần vì mô phỏng vật cản động không đưa vật vào Planning Scene.
   {"near": true, "d_mm": 57.3, "range_mm": 300, "body": "link5", "other": "wall", "moving": false, "vision": "ok",
    "warn_mm": 25, "danger_mm": 10, "p": [x, y, z], "q": [x, y, z], "frame": "world"}
     p, q: điểm gần nhất trên robot và trên vật (m). near = false (d_mm = -1): không có gì trong range_mm.
     (Không dùng null: JsonUtility của Unity đọc null thành 0, tức "đang chạm".)
     vision: "ok" | "stale" (đã có luồng vật cản từ camera nhưng nay mất, hoặc Planning Scene không nhận) | "off" (chưa từng có).
     warn_mm, danger_mm: ngưỡng hiển thị ứng với vật đang báo, lấy từ chính các tham số điều khiển (xem thresholds()).
     KHÔNG phát gì khi thiếu góc khớp mới hoặc dịch vụ không trả lời -> phía nhận phải coi im lặng là "không biết", không phải "an toàn".
   Vật được phép chạm: trong lúc gắp thả lấy đúng danh sách "excl" của /task/state (vật đang gắp + bóng mờ cam_obs_* của nó),
   nên vật ĐÃ thả vẫn được tính là vật cản. Ngoài lúc gắp thả: bỏ theo tên (target_prefixes, target_ids).

2. /task/state: chương trình gắp thả tắt giữa chừng (Ctrl+C, lỗi) thường không kịp gửi tin kết thúc. Khi topic không còn ai phát mà
   trạng thái cuối vẫn là đang chạy, node này gửi thay một tin FAIL với các số đo cuối cùng.

3. /twin/state (JSON, 10 Hz): sai lệch lệnh – đo, mức của tầng an toàn, vật cản đang chuyển động (twin_state.py).

Chỉ để HIỂN THỊ. Tránh va chạm vẫn do MoveIt, CBF-QP và servo_guard; node này không ra lệnh cho robot.
Khoảng cách chỉ tính khi có node đang nghe, nên không tốn CPU lúc không mở Unity.
"""
import json
import math
import time

import numpy as np

from robot7dof_bridge import kin
from robot7dof_bridge.cbf_qp import CBFParams
from robot7dof_bridge.dyn_obstacles import ObstacleStore, parse_obstacles_json
from robot7dof_bridge.hmi_reason import code_of
from robot7dof_bridge import twin_state
from robot7dof_bridge.safety import SSMConfig, box_distance, protective_distance, robot_spheres, stop_distance

ARM = [f"joint{i}" for i in range(1, 8)]
TARGET_PREFIXES, TARGET_IDS = ["yolo_", "cube", "block", "target", "pick", "tray", "khay", "drop"], ["can", "tall"]
RANGE_M = 0.30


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


def thresholds(cbf: CBFParams, ssm: SSMConfig) -> dict:
    """Ngưỡng hiển thị (cảnh báo, nguy hiểm) theo m, suy từ các tham số mà bộ điều khiển đang dùng, không đặt tay.
      vật tĩnh: nguy hiểm = khoảng an toàn d_s của CBF-QP (bộ lập đường không bao giờ cố ý đi gần hơn);
                cảnh báo  = d_s + bất định vị trí vật Z_d + bất định vị trí robot Z_r (sai số có thể ăn hết d_s).
      vật động: cảnh báo  = khoảng cách bảo vệ S_p của SSM khi robot ở tốc độ giảm v_reduced, vật đứng yên;
                nguy hiểm = quãng dừng ở tốc độ đó + Z_d + Z_r (đã quá muộn để kịp phản ứng rồi mới dừng)."""
    z = ssm.Z_d + ssm.Z_r
    return {False: (cbf.d_safe + z, cbf.d_safe),
            True: (protective_distance(0.0, ssm.v_reduced, ssm), stop_distance(ssm.v_reduced, ssm) + z)}


def limits(reaction_s: float | None = None) -> dict:
    """thresholds() với thời gian phản ứng như servo_guard: mức sàn T_r, camera chậm hơn thì lấy số đo từ luồng camera.
    Nếu chỉ dùng mức sàn, màn hình còn báo an toàn trong khi robot đã giảm tốc vì vật động."""
    ssm = SSMConfig()
    ssm.T_r = max(ssm.T_r, reaction_s or 0.0)
    return thresholds(CBFParams(), ssm)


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


def message(best, range_m: float, frame: str, moving: bool = False, vision: str = "off", reaction_s: float | None = None) -> dict:
    out = {"near": False, "d_mm": -1.0, "range_mm": round(1000 * range_m), "body": "", "other": "", "moving": False, "vision": vision,
           "p": [0.0] * 3, "q": [0.0] * 3, "frame": frame}
    warn, danger = limits(reaction_s)[bool(moving)]
    out.update(warn_mm=round(1000 * warn), danger_mm=round(1000 * danger))
    if best is not None:
        d, b, o, p, q = best
        out.update(near=True, d_mm=round(1000 * max(d, 0.0), 1), body=b, other=o, moving=bool(moving),
                   p=[round(float(v), 4) for v in p], q=[round(float(v), 4) for v in q])
    return out


class Task:
    """Danh sách vật được phép chạm của bước gắp thả đang chạy.

    Lúc gắn / tháo vật, danh sách đổi trước khi scene_tools nhận được cảnh mới khoảng 50 ms: danh sách mới (cube:base_link) đi với cảnh
    cũ (cube còn nằm trên bàn) cho ra "0 mm, nguy hiểm" giả. Vì vậy danh sách vừa hết hạn còn được giữ thêm GRACE_S."""

    GRACE_S = 0.5

    def __init__(self, stale_s: float = 1.0):
        self.old, self.t_old = (), -1e9
        self.stale_s, self.t, self.run, self.excl = stale_s, -1e9, False, ()
        self.last = None

    def update(self, text, now):
        try:
            d = json.loads(text)
            excl = tuple(str(x) for x in d.get("excl", []))
            if excl != self.excl:
                self.old, self.t_old = self.excl, now
            self.t, self.run, self.excl, self.last = now, d.get("state") == "RUN", excl, d
        except (ValueError, AttributeError, TypeError):
            pass

    def orphan(self, now, other_publishers: int):
        """Tin FAIL thay cho chương trình đã tắt giữa chừng, hoặc None."""
        if self.last is None or self.last.get("state") not in ("RUN", "DETECT") or other_publishers > 0 or now - self.t < self.stale_s:
            return None
        why = "chương trình gắp thả đã kết thúc giữa chừng"
        return {**self.last, "state": "FAIL", "why": why, "code": code_of(why), "remain": 0.0, "excl": [], "known": [], "held": None}

    def allowed(self, now):
        """Danh sách dùng để tính khoảng cách lúc này."""
        return self.excl + tuple(x for x in self.old if x not in self.excl) if now - self.t_old < self.GRACE_S else self.excl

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
    from nav_msgs.msg import Path
    from rclpy.node import Node
    from robot7dof_scene_tools.srv import ComputeDistances
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String

    class HmiMonitor(Node):
        def __init__(self):
            super().__init__("hmi_monitor")
            dp = self.declare_parameter
            self.range_m = float(dp("range_m", RANGE_M).value)
            rate = min(20.0, max(0.5, float(dp("rate_hz", 5.0).value)))
            self.prefixes = tuple(x.lower() for x in dp("target_prefixes", TARGET_PREFIXES).value)
            self.exact = {x.lower() for x in dp("target_ids", TARGET_IDS).value}
            self.T_wb = base_transform(list(dp("base_xyz_m", [0.07, 0.25, 0.0]).value), float(dp("base_yaw_deg", 0.0).value))   # như bridge.yaml
            self.q, self.t_q = None, 0.0
            self.fut, self.t_call, self.warned = None, 0.0, 0.0
            self.call_q, self.call_excl = None, None
            self.cycle_s = -1.0
            self.task, self.vision, self.store = Task(), Vision(), ObstacleStore(stale_s=0.5)
            self.create_subscription(JointState, "/joint_states", self.on_js, 5)
            self.create_subscription(String, "/task/state", lambda m: self.task.update(m.data, time.monotonic()), 5)
            self.create_subscription(String, "/vision_scene_sync/status", lambda m: self.vision.update(m.data, time.monotonic()), 5)
            self.create_subscription(String, str(dp("obstacles_topic", "/obstacles/json").value), self.on_obs, 5)
            self.pub = self.create_publisher(String, "/robot/clearance", 2)
            self.pub_task = self.create_publisher(String, "/task/state", 5)
            self.cli = self.create_client(ComputeDistances, "/scene_tools/compute_distances")
            self.create_timer(1.0 / rate, self.tick)
            # số liệu theo dõi của bản sao số: sai lệch lệnh – đo, mức an toàn, vật cản động
            self.track, self.online_cmd, self.safety = twin_state.Tracking(), twin_state.OnlineCommand(), twin_state.Safety()
            self.create_subscription(JointState, "/robot_bridge/desired_joint_states", self.on_desired, 20)
            self.create_subscription(String, "/robot/servo_state", self.on_servo, 50)
            self.create_subscription(String, "/robot/traj_scale", lambda m: self.on_dict(m, self.safety.on_scale), 10)
            self.create_subscription(String, "/robot/info", lambda m: self.on_dict(m, self.on_info), 5)
            self.create_subscription(Path, "/planned_tcp_path", lambda _m: self.safety.on_new_path(), 5)
            self.pub_twin = self.create_publisher(String, "/twin/state", 2)
            self.create_timer(0.1, self.tick_twin)

        def ros_s(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def on_js(self, m):
            i = {n: k for k, n in enumerate(m.name)}
            if all(j in i for j in ARM):
                self.q, self.t_q = [float(m.position[i[j]]) for j in ARM], time.monotonic()
                self.track.measured(self.stamp_s(m), self.q)

        def stamp_s(self, m):
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            return t if t > 0.0 else self.ros_s()

        def on_desired(self, m):
            i = {n: k for k, n in enumerate(m.name)}
            if all(j in i for j in ARM):
                self.track.commanded(self.stamp_s(m), [float(m.position[i[j]]) for j in ARM])

        @staticmethod
        def on_dict(m, fn):
            try:
                d = json.loads(m.data)
            except ValueError:
                return
            if isinstance(d, dict):
                fn(d)

        def on_servo(self, m):
            def use(d):
                self.safety.on_servo(d, self.ros_s())
                c = self.online_cmd.push(d)
                if c is not None:
                    self.track.commanded(*c)
            self.on_dict(m, use)

        def on_info(self, d):
            self.safety.on_info(d.get("state"))
            if d.get("held") or d.get("state") in ("HOMING", "PARKING", "NOT_HOMED", "NO_TELEMETRY", "NO_DRIVER"):
                self.track.cancel()

        def tick_twin(self):
            el = float((self.task.last or {}).get("elapsed", 0.0)) if self.task.active(time.monotonic()) else -1.0
            if el >= 0.0 and not 0.0 <= self.cycle_s <= el:      # chu trình mới: đếm lại sai lệch lớn nhất
                self.track.reset_peak()
            self.cycle_s = el
            if self.pub_twin.get_subscription_count() == 0:
                return
            t = self.ros_s()
            obs = [] if self.store.stale(t) else twin_state.moving(self.store.snapshot()[0], t)
            self.pub_twin.publish(String(data=json.dumps(dict(track=self.track.state(t), safety=self.safety.state(t), obs=obs))))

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
            self.call_excl = list(self.task.allowed(now)) if self.task.active(now) else None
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
            self.pub.publish(String(data=json.dumps(message(best, self.range_m, rs.frame, moving, self.vision.state(time.monotonic()),
                                                          self.store.reaction_s()))))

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
