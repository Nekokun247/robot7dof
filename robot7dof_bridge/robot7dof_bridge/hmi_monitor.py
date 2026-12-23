"""Khoảng cách robot – vật cản cho màn hình giám sát (bản sao số Unity).

Vào: /joint_states, dịch vụ /scene_tools/compute_distances (FCL của MoveIt trên lưới thật, cùng Planning Scene mà bộ lập đường dùng).
Ra:  /robot/clearance (std_msgs/String JSON, rate_hz):
       {"near": true, "d_mm": 57.3, "range_mm": 300, "body": "link5", "other": "wall", "p": [x, y, z], "q": [x, y, z], "frame": "world"}
     p, q: điểm gần nhất trên robot và trên vật (m). near = false (d_mm = -1): không có gì trong range_mm.
     (Không dùng null: JsonUtility của Unity đọc null thành 0, tức "đang chạm".)
     KHÔNG phát gì khi thiếu góc khớp mới hoặc dịch vụ không trả lời -> phía nhận phải coi im lặng là "không biết", không phải "an toàn".

Chỉ để HIỂN THỊ. Tránh va chạm vẫn do MoveIt, CBF-QP và servo_guard; node này không ra lệnh cho robot.
Chỉ tính khi có node đang nghe, nên không tốn CPU lúc không mở Unity.
"""
import json
import time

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


def message(best, range_m: float, frame: str) -> dict:
    out = {"near": False, "d_mm": -1.0, "range_mm": round(1000 * range_m), "body": "", "other": "", "p": [0.0] * 3, "q": [0.0] * 3, "frame": frame}
    if best is not None:
        d, b, o, p, q = best
        out.update(near=True, d_mm=round(1000 * max(d, 0.0), 1), body=b, other=o, p=[round(v, 4) for v in p], q=[round(v, 4) for v in q])
    return out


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
            self.q, self.t_q = None, 0.0
            self.fut, self.t_call, self.warned = None, 0.0, 0.0
            self.create_subscription(JointState, "/joint_states", self.on_js, 5)
            self.pub = self.create_publisher(String, "/robot/clearance", 2)
            self.cli = self.create_client(ComputeDistances, "/scene_tools/compute_distances")
            self.create_timer(1.0 / rate, self.tick)

        def on_js(self, m):
            i = {n: k for k, n in enumerate(m.name)}
            if all(j in i for j in ARM):
                self.q, self.t_q = [float(m.position[i[j]]) for j in ARM], time.monotonic()

        def warn(self, text):
            if time.monotonic() - self.warned > 10.0:
                self.warned = time.monotonic()
                self.get_logger().warn(text)

        def tick(self):
            now = time.monotonic()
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
            self.t_call = now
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
            self.pub.publish(String(data=json.dumps(message(closest(rs, self.prefixes, self.exact), self.range_m, rs.frame))))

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
