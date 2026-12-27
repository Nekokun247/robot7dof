#!/usr/bin/env python3
"""stop_online - tự gọi /robot/stop đúng lúc robot đang CHUYỂN ĐỘNG TRỰC TUYẾN, rồi đo robot dừng thế nào và có đứng yên không.

  ros2 run robot7dof_bridge stop_online             # STOP ở đoạn trực tuyến đầu tiên, sau khi chạy được 0.5 s; theo dõi 10 s
  ros2 run robot7dof_bridge stop_online --seg 2     # ở đoạn thứ hai
  ros2 run robot7dof_bridge stop_online --any       # quỹ đạo nạp trước cũng được

Mở trước, rồi chạy pick_place --online --online-always ở terminal khác. Dòng cuối là ĐẠT / KHÔNG ĐẠT."""
import argparse
import sys
import time

FAST_DPS = 3.0               # nhanh hơn mức này mới coi là đang chuyển động
STILL_DEG = 0.15             # khớp xê dịch ít hơn mức này trong STILL_S thì coi là đã đứng
STILL_S = 0.3
SOFT_DPS2 = 250.0            # v0.34: hãm gắt hơn mức này là chưa êm (hãm êm của firmware: 120, J5-J6 180; dừng tức thì: > 500)
DRIFT_DEG = 0.3              # sau khi đã đứng mà còn xê dịch hơn mức này: KHÔNG ĐẠT


class StopTrigger:
    """Chọn lúc STOP: True đúng một lần, khi đoạn thứ seg đã chạy liên tục after giây."""

    def __init__(self, seg, after):
        self.seg, self.after, self.since, self.k, self.counted = seg, after, None, 0, False

    def feed(self, t, moving):
        if not moving:
            self.since, self.counted = None, False
            return False
        self.since = t if self.since is None else self.since
        if self.counted or t - self.since < self.after:
            return False
        self.counted, self.k = True, self.k + 1
        return self.k == self.seg


class StopJudge:
    """Đánh giá từ các mẫu góc J1..J6 (°). Không phụ thuộc ROS."""

    def __init__(self):
        self.q_stop = self.t_stop = self.t_still = self.q_still = None
        self.hist, self.travel, self.drift = [], 0.0, 0.0
        self.pre, self.v0, self.trav = [], [0.0] * 6, [0.0] * 6

    def stop(self, t, q):
        self.t_stop, self.q_stop, self.hist = t, list(q[:6]), []
        if len(self.pre) >= 2 and self.pre[-1][0] > self.pre[0][0]:
            (t0, a), (t1, b) = self.pre[0], self.pre[-1]
            self.v0 = [(y - x) / (t1 - t0) for x, y in zip(a, b)]

    def decel(self):
        """Gia tốc hãm tương đương v²/(2·quãng đi thêm) của khớp chạy nhanh nhất lúc STOP, °/s². Quãng đi thêm có cả phần robot đi trong
        lúc lệnh trên đường tới (~20 ms) nên số này hơi thấp hơn thật. None: robot chạy quá chậm để tính."""
        j = max(range(6), key=lambda k: abs(self.v0[k]))
        v, s = abs(self.v0[j]), self.trav[j]
        return None if v < 5.0 or s < 0.02 else (v * v / (2 * s), j, v)

    def feed(self, t, q):
        q = list(q[:6])
        if self.t_stop is None:
            self.pre = [p for p in self.pre if t - p[0] <= 0.1] + [(t, q)]
            return
        if self.t_still is not None:
            self.drift = max(self.drift, max(abs(a - b) for a, b in zip(q, self.q_still)))
            return
        self.trav = [max(s, abs(a - b)) for s, a, b in zip(self.trav, q, self.q_stop)]
        self.travel = max(self.trav)
        self.hist = [h for h in self.hist if t - h[0] <= STILL_S] + [(t, q)]
        span = max(max(h[1][j] for h in self.hist) - min(h[1][j] for h in self.hist) for j in range(6))
        if t - self.t_stop > STILL_S and t - self.hist[0][0] > 0.8 * STILL_S and span < STILL_DEG:
            self.t_still, self.q_still = self.hist[0][0], q

    def verdict(self, watched_s):
        if self.t_still is None:
            return False, f"robot CHƯA dừng sau {watched_s:.0f} s"
        txt = f"dừng sau {max(0.0, self.t_still - self.t_stop):.2f} s, đi thêm {self.travel:.2f}°, xê dịch sau đó {self.drift:.2f}° trong {watched_s:.0f} s"
        d = self.decel()
        if d is not None:
            txt += f"; hãm ~{d[0]:.0f} °/s² (J{d[1] + 1} đang {d[2]:.0f} °/s): {'êm' if d[0] <= SOFT_DPS2 else 'GẮT'}"
        return self.drift <= DRIFT_DEG, txt


def main():
    ap = argparse.ArgumentParser(prog="stop_online", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seg", type=int, default=1, help="STOP ở đoạn chuyển động thứ mấy")
    ap.add_argument("--after", type=float, default=0.5, help="robot chạy liên tục chừng này giây thì STOP (đoạn ngắn hơn không tính)")
    ap.add_argument("--watch", type=float, default=10.0, help="theo dõi sau STOP bao lâu (s)")
    ap.add_argument("--any", action="store_true", help="không đòi chế độ trực tuyến")
    import rclpy
    from sensor_msgs.msg import JointState
    from std_srvs.srv import Trigger
    a = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    rclpy.init()
    node = rclpy.create_node("stop_online")
    st = dict(q=None, go=False, cmd=0.0, n=0)
    judge, trig = StopJudge(), StopTrigger(a.seg, a.after)

    def on_cmd(_):
        st["cmd"] = time.perf_counter()

    def on_js(m):
        now = time.perf_counter()
        st["q"] = [x * 57.29578 for x in list(m.position)[:6]]
        fast = max((abs(v) for v in list(m.velocity)[:6]), default=0.0) * 57.29578 > FAST_DPS
        online = a.any or now - st["cmd"] < 0.1
        st["go"] = trig.feed(now, fast and online) or st["go"]
        st["n"] += 1
        judge.feed(now, st["q"])
    node.create_subscription(JointState, "/joint_states", on_js, 10)
    node.create_subscription(JointState, "/robot/servo_cmd", on_cmd, 10)
    cli = node.create_client(Trigger, "/robot/stop")
    ok, txt = False, "chưa thử"
    try:
        if not cli.wait_for_service(timeout_sec=5.0):
            print("không thấy /robot/stop: launch đã chạy chưa?")
            return 1
        print(f"đợi robot chạy {'' if a.any else 'TRỰC TUYẾN'}, đoạn thứ {a.seg} (mở pick_place ở terminal khác) ...", flush=True)
        while not st["go"]:
            rclpy.spin_once(node, timeout_sec=0.05)
        t0 = time.perf_counter()
        judge.stop(t0, st["q"])
        fut = cli.call_async(Trigger.Request())
        print(f"{time.strftime('%H:%M:%S')} đang chạy{'' if a.any else ' trực tuyến'}: gửi STOP", flush=True)
        n0, t_rep = st["n"], None
        while time.perf_counter() - t0 < a.watch:
            rclpy.spin_once(node, timeout_sec=0.05)
            if t_rep is None and fut.done():
                t_rep = time.perf_counter() - t0
        r = fut.result() if fut.done() else None
        ok, txt = judge.verdict(a.watch)
        if r is None or not r.success:
            ok, txt = False, f"/robot/stop: {r.message if r else 'không trả lời'}; {txt}"
        else:
            txt += f"; MCU xác nhận sau {t_rep * 1000:.0f} ms, {st['n'] - n0} mẫu"
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    print(f"{'ĐẠT' if ok else 'KHÔNG ĐẠT'}: {txt}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
