"""Hỏng hóc giữa chừng: MoveIt treo lúc robot đang chạy quỹ đạo nạp trước. Quỹ đạo nằm trong MCU nên robot vẫn chạy; phần mềm phải tự dừng nó.

    python3 test/exp_fault.py [--step "[7]"] [--hang 6]        (cần robot.launch.py sim:=true đang chạy, KHÔNG dùng trên robot thật)

Chạy pick_place cảnh D01, chờ bước --step bắt đầu chạy có giám sát, đóng băng tiến trình move_group (SIGSTOP) --hang giây rồi thả ra (SIGCONT).
ĐẠT: robot đứng yên trong <= 2.0 s kể từ lúc MoveIt treo (hạn chờ 1 s + hãm), và sau khi MoveIt sống lại chu trình vẫn chạy xong."""
import argparse
import os
import signal
import subprocess
import sys
import threading
import time

import numpy as np
import rclpy
from sensor_msgs.msg import JointState

ARM = [f"joint{i}" for i in range(1, 8)]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--step", default="[7]")
    ap.add_argument("--hang", type=float, default=6.0)
    ap.add_argument("--delay", type=float, default=0.8)
    ap.add_argument("--online", action="store_true", help="chế độ lai: MoveIt trễ 0.3 s thì robot đứng lại trên đường trước khi bỏ quỹ đạo")
    ap.add_argument("--log", default="/tmp/exp_fault.log")
    a = ap.parse_args()
    pids = subprocess.run(["pgrep", "-f", "moveit_ros_move_group/move_group"], capture_output=True, text=True).stdout.split()
    if not pids:
        sys.exit("không thấy move_group")
    rclpy.init()
    n, rec = rclpy.create_node("exp_fault"), []

    def js(m):
        d = dict(zip(m.name, m.position))
        if all(j in d for j in ARM):
            rec.append((time.time(), np.degrees([d[j] for j in ARM[:6]])))
    n.create_subscription(JointState, "/joint_states", js, 50)
    threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()
    env = dict(os.environ, PYTHONUNBUFFERED="1")
    p = subprocess.Popen(["ros2", "run", "robot7dof_bridge", "pick_place", "--scene", "D01_ban_tinh", "--vision-gate", "off", *(["--online"] if a.online else [])], stdout=subprocess.PIPE,
                         stderr=subprocess.STDOUT, text=True, env=env)
    seen, t_hang, out = False, None, open(a.log, "w", encoding="utf-8")

    def thaw():
        for x in pids:
            os.kill(int(x), signal.SIGCONT)
    try:
        for line in p.stdout:
            out.write(f"{time.time():.3f} {line}")
            out.flush()
            seen = seen or line.startswith(a.step)
            if seen and t_hang is None and "có giám sát" in line:
                time.sleep(a.delay)
                t_hang = time.time()
                for x in pids:
                    os.kill(int(x), signal.SIGSTOP)
                threading.Timer(a.hang, thaw).start()
    finally:
        thaw()
    code = p.wait()
    if t_hang is None:
        sys.exit("bước đã chọn không có đoạn nào chạy có giám sát")
    R = [(t, q) for t, q in rec if t_hang - 0.3 <= t <= t_hang + a.hang]
    v = np.array([np.max(np.abs(R[i + 3][1] - R[i][1])) / (R[i + 3][0] - R[i][0]) for i in range(len(R) - 3)])
    t = np.array([R[i + 3][0] - t_hang for i in range(len(R) - 3)])
    move = np.flatnonzero(v > 0.5)
    t_stop = float(t[move[-1]]) if len(move) else 0.0
    q0 = min(R, key=lambda r: abs(r[0] - t_hang))[1]
    ok = t_stop <= 2.0 and code == 0
    print(f"{'ĐẠT' if ok else 'HỎNG'}: MoveIt treo {a.hang:.0f} s ở bước {a.step}: robot còn chuyển động {t_stop:.2f} s "
          f"(khớp đi thêm tối đa {np.max(np.abs(R[-1][1] - q0)):.0f}°), chu trình {'xong' if code == 0 else 'không xong (mã %d)' % code}")
    return 0 if ok else 1


if __name__ == "__main__":
    rc = main()
    sys.stdout.flush()
    os._exit(rc)                                             # luồng rclpy.spin còn chạy: thoát thẳng
