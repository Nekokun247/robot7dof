"""Thử lệnh dừng /robot/halt mà tầng giám sát vật cản bán tĩnh dùng: cho MỘT khớp chạy chậm, gọi /robot/halt giữa
đường, ghi /joint_states, đo quãng trôi sau lệnh dừng và thời gian tới khi đứng yên. Chạy được cả trên robot ảo lẫn
robot thật (bridge phải đang chạy và robot đã homing).

  ros2 run robot7dof_bridge stop_test                       # J1 quay +20° trong 4 s, dừng ở giây 2 (nhanh nhất)
  ros2 run robot7dof_bridge stop_test --joint 2 --deg -15 --dur 3 --at 1.0
  ros2 run robot7dof_bridge stop_test --repeat 3            # lặp 3 lần (đi rồi về), in thống kê

Kết quả cần xem:
  trôi sau lệnh dừng (°)   góc khớp đi thêm từ lúc gọi dừng tới khi đứng yên. Đổi ra mm ở đầu công cụ bằng
                           tầm với hiện tại; con số này cộng vào biên an toàn khi vật cản xuất hiện sát tay.
  thời gian dừng (ms)      từ lúc gọi dịch vụ tới khi vận tốc đọc về < 0.5 °/s.
  giữ vị trí               sau khi dừng 1 s, góc không trôi thêm (> 0.2° là bất thường: mất bước / tuột).
Ở chế độ stream, vị trí đọc về có thể cũ tới ~200 ms (firmware giảm tần số đọc driver), nên thời gian dừng đo được là
CẬN TRÊN.
"""
import argparse
import math
import threading
import time

import numpy as np

from robot7dof_bridge import kin

JOINTS = [f"joint{i}" for i in range(1, 8)]


def analyse(ts, qs, t_call, j, still_dps=0.5, hold_s=1.0):
    """ts (s), qs (N×7 rad), t_call: thời điểm gọi dừng, j: chỉ số khớp. Trả về dict số liệu (độ, ms)."""
    ts, qs = np.asarray(ts, float), np.asarray(qs, float)
    qj = np.degrees(qs[:, j])
    i0 = int(np.searchsorted(ts, t_call))
    if i0 >= len(ts) - 2:
        raise RuntimeError("không có dữ liệu sau lệnh dừng")
    v = np.gradient(qj, ts)
    still = None
    for i in range(i0, len(ts)):
        # đứng yên: mọi mẫu trong 0.2 s kế tiếp có |v| < still_dps
        win = (ts >= ts[i]) & (ts <= ts[i] + 0.2)
        if win.sum() >= 2 and np.all(np.abs(v[win]) < still_dps):
            still = i
            break
    if still is None:
        return {"stopped": False}
    drift = float(qj[still] - qj[i0])
    after = (ts >= ts[still]) & (ts <= ts[still] + hold_s)
    hold = float(np.ptp(qj[after])) if after.sum() >= 2 else float("nan")
    v_tool, s_tool, a_tool = tool_stop(ts, qs, i0, still)
    return {"v_tool": v_tool, "s_tool_mm": 1000.0 * s_tool, "a_tool": a_tool,
            "stopped": True, "t_stop_ms": 1000.0 * (ts[still] - t_call), "drift_deg": drift,
            "hold_deg": hold, "v_at_call_dps": float(v[i0])}


def tool_stop(ts, qs, i0, still, v_min=0.05):
    """Đầu công cụ lúc gọi dừng: (v m/s, quãng đi thêm m, gia tốc hãm tương đương v²/2s m/s²). Quãng tính cả phần robot còn đi trong lúc
    lệnh trên đường tới, nên gia tốc này là cận dưới: dùng cho ssm_a_stop thì thiên về an toàn. Chạy chậm hơn v_min: gia tốc = nan."""
    p = np.array([kin.fk(q)[:3, 3] for q in qs])
    k = max(int(np.searchsorted(ts, ts[i0] - 0.1)), 0)              # vận tốc trung bình 0.1 s trước lệnh dừng
    v = float(np.linalg.norm(p[i0] - p[k]) / (ts[i0] - ts[k])) if i0 > k else 0.0
    s = float(np.linalg.norm(np.diff(p[i0:still + 1], axis=0), axis=1).sum())
    return v, s, (v * v / (2.0 * s) if v >= v_min and s > 1e-4 else float("nan"))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--joint", type=int, default=1, help="khớp 1..6 (J7 là servo, không dùng)")
    ap.add_argument("--deg", type=float, default=20.0, help="quãng quay (độ)")
    ap.add_argument("--dur", type=float, default=4.0, help="thời gian quỹ đạo (s)")
    ap.add_argument("--at", type=float, default=None, help="gọi dừng sau ngần này giây (mặc định: giữa quỹ đạo, "
                    "lúc vận tốc lớn nhất)")
    ap.add_argument("--repeat", type=int, default=1)
    a = ap.parse_args()
    if not 1 <= a.joint <= 6:
        ap.error("--joint 1..6")
    if a.at is None:
        a.at = a.dur / 2

    import rclpy
    from builtin_interfaces.msg import Duration
    from moveit_msgs.action import ExecuteTrajectory
    from rclpy.action import ActionClient
    from rclpy.executors import SingleThreadedExecutor
    from sensor_msgs.msg import JointState
    from std_srvs.srv import Trigger
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

    rclpy.init()
    node = rclpy.create_node("stop_test")
    rec, lock = [], threading.Lock()
    q_now = {}

    def cb(m):
        idx = {n: i for i, n in enumerate(m.name)}
        if all(jn in idx for jn in JOINTS):
            q = [m.position[idx[jn]] for jn in JOINTS]
            with lock:
                rec.append((time.time(), q))
                q_now["q"] = q

    node.create_subscription(JointState, "/joint_states", cb, 50)
    exe = ActionClient(node, ExecuteTrajectory, "execute_trajectory")
    stop = node.create_client(Trigger, "/robot/halt")
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    if not exe.wait_for_server(timeout_sec=10.0) or not stop.wait_for_service(timeout_sec=10.0):
        print("lỗi: không thấy execute_trajectory (move_group) hoặc /robot/halt (bridge)")
        return 1
    t_w = time.time() + 5.0
    while "q" not in q_now and time.time() < t_w:
        time.sleep(0.05)
    if "q" not in q_now:
        print("lỗi: không có /joint_states")
        return 1

    def wait(fut, timeout=30.0):
        t_end = time.time() + timeout
        while not fut.done() and time.time() < t_end:
            time.sleep(0.005)
        return fut.result() if fut.done() else None

    j = a.joint - 1
    results = []
    for r in range(a.repeat):
        with lock:
            q0 = np.array(q_now["q"])
        sign = 1.0 if r % 2 == 0 else -1.0                   # lặp: đi rồi về
        q1 = q0.copy()
        q1[j] = np.clip(q0[j] + sign * math.radians(a.deg), kin.Q_MIN[j] + 0.02, kin.Q_MAX[j] - 0.02)
        jt = JointTrajectory()
        jt.joint_names = JOINTS
        n = 40
        for i in range(n + 1):                                # min-jerk một khớp
            s = i / n
            s5 = 10 * s**3 - 15 * s**4 + 6 * s**5
            p = JointTrajectoryPoint()
            p.positions = list(map(float, q0 + s5 * (q1 - q0)))
            t = a.dur * s
            p.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
            jt.points.append(p)
        g = ExecuteTrajectory.Goal()
        g.trajectory.joint_trajectory = jt
        with lock:
            rec.clear()
        gh = wait(exe.send_goal_async(g))
        if gh is None or not gh.accepted:
            print("lỗi: quỹ đạo bị từ chối")
            return 1
        t_send = time.time()
        time.sleep(a.at)
        t_call = time.time()
        res = wait(stop.call_async(Trigger.Request()), 5.0)
        t_ret = time.time()
        gh.cancel_goal_async()
        time.sleep(2.5)
        with lock:
            data = list(rec)
        ts = [d[0] for d in data]
        qs = [d[1] for d in data]
        m = analyse(ts, qs, t_call, j)
        m["t_service_ms"] = 1000.0 * (t_ret - t_call)
        results.append(m)
        if not m["stopped"]:
            print(f"lần {r + 1}: KHÔNG đứng yên trong 2.5 s sau lệnh dừng (dịch vụ trả: {res})")
            continue
        print(f"lần {r + 1}: J{a.joint} đang quay {m['v_at_call_dps']:+.1f} °/s lúc gọi dừng ({t_call - t_send:.2f} s sau "
              f"khi bắt đầu); dịch vụ trả lời sau {m['t_service_ms']:.0f} ms; đứng yên sau {m['t_stop_ms']:.0f} ms; "
              f"trôi thêm {m['drift_deg']:+.2f}°; trong 1 s sau đó lệch {m['hold_deg']:.2f}°")
        print(f"        đầu công cụ {m['v_tool']:.3f} m/s, đi thêm {m['s_tool_mm']:.1f} mm -> a_dừng = "
              + (f"{m['a_tool']:.2f} m/s²" if m["a_tool"] == m["a_tool"] else ("không tính được: chạy quá chậm, tăng --deg hoặc giảm --dur" if m["v_tool"] < 0.05 else
                                                                               "không tính được: đứng ngay lập tức (robot ảo không có quán tính)")))
        time.sleep(0.5)
    ok = [m for m in results if m["stopped"]]
    if len(ok) > 1:
        print(f"\ntổng hợp {len(ok)} lần: đứng yên sau {np.mean([m['t_stop_ms'] for m in ok]):.0f} ms (tb), "
              f"trôi lớn nhất {max(abs(m['drift_deg']) for m in ok):.2f}°, giữ vị trí lệch lớn nhất "
              f"{max(m['hold_deg'] for m in ok):.2f}°")
    acc = [m["a_tool"] for m in ok if m["a_tool"] == m["a_tool"]]
    if acc:
        print(f"a_dừng nhỏ nhất {min(acc):.2f} m/s² ({len(acc)} lần): giá trị dùng cho ssm_a_stop trong bridge.yaml không được lớn hơn số này")
    ex.shutdown()
    th.join(timeout=2.0)                        # luồng còn chạy lúc Python đóng thì in "terminate called without an active exception"
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
