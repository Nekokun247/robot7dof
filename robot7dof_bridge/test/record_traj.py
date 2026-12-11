"""Ghi /joint_states (7 khớp tay) kèm giờ hệ thống vào file CSV, tới khi file STOP xuất hiện.
Dùng trong test/run_traj.sh và test/exp_semistatic.sh (REC=1) để vẽ quỹ đạo bằng test/plot_traj.py.
  python3 test/record_traj.py out.csv /tmp/stop_rec
Cột: t (giây, epoch), q1..q7 (rad).
"""
import os
import sys
import time

import rclpy
from sensor_msgs.msg import JointState

ARM = [f"joint{i}" for i in range(1, 8)]


def main():
    out, stop = sys.argv[1], sys.argv[2]
    rclpy.init()
    n = rclpy.create_node("traj_recorder")
    f = open(out, "w")
    f.write("t," + ",".join(f"q{i}" for i in range(1, 8)) + "\n")
    last = [None]

    def cb(m):
        idx = {k: i for i, k in enumerate(m.name)}
        if not all(j in idx for j in ARM):
            return
        q = [m.position[idx[j]] for j in ARM]
        t = time.time()
        # bỏ mẫu trùng khi tay đứng yên (giữ 1 mẫu mỗi 0.5 s) cho file gọn
        if last[0] is not None and max(abs(a - b) for a, b in zip(q, last[0][1])) < 1e-5 and t - last[0][0] < 0.5:
            return
        last[0] = (t, q)
        f.write(f"{t:.3f}," + ",".join(f"{v:.5f}" for v in q) + "\n")

    n.create_subscription(JointState, "/joint_states", cb, 100)
    print("đang ghi", out, flush=True)
    while not os.path.exists(stop):
        rclpy.spin_once(n, timeout_sec=0.05)
    os.remove(stop)
    f.close()
    print("xong", out, flush=True)


if __name__ == "__main__":
    main()
