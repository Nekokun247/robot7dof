"""Thêm một vật cản 'intruder' vào Planning Scene ĐÚNG LÚC, rồi đo robot đã đi sát nó tới đâu.
Khởi động sẵn (nối ROS, chờ dịch vụ), chờ file kích hoạt TRIG xuất hiện mới gửi vật cản (một lệnh `scene add` mới mất
~2–3 s để khởi động nên không canh giờ được). Sau đó ghi /joint_states tới khi file TRIG.end xuất hiện, rồi kiểm mọi
tư thế đã đi qua (sau lúc vật cản xuất hiện) với cảnh hiện tại: khoảng cách nhỏ nhất tới intruder và có va chạm không.
Dùng trong test/exp_semistatic.sh:
  python3 test/inject_obstacle.py /tmp/go_intruder box 150 30 180 400 -70 90
  python3 test/inject_obstacle.py /tmp/go_intruder elbow 300 15 -14 78   # cột cao 300, r 15, đặt theo KHUỶU TAY
  python3 test/inject_obstacle.py /tmp/go_intruder ahead 40 40 30 0.6    # hộp 40x40 đứng CHẮN đường: ở 60 % đường đầu tay sắp đi, cao hơn đầu tay 30 mm
Kiểu "ahead": lấy đường trên /planned_tcp_path, nên vật luôn chắn đoạn đang chạy dù bộ lập đường nào sinh ra nó.
Kiểu "elbow" (bài B3): vị trí cột tính lúc kích hoạt từ góc khớp hiện tại: tâm = khuỷu (gốc khung 3) + a·u + b·v (mm),
u = hướng đế -> cổ tay trên mặt ván, v ⟂ u, quay ra phía không có cẳng tay. Nghiệm IK mỗi lần chạy khác nhau nên khuỷu
không ở cùng một chỗ; đặt theo khuỷu giúp cột luôn sát khuỷu tay mà không chắn đường đi của đầu tay.
"""
import os
import sys
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from robot7dof_scene_tools.srv import CheckStates
from nav_msgs.msg import Path
from sensor_msgs.msg import JointState

from robot7dof_bridge import kin
from robot7dof_bridge.scene import SceneClient, make_object

BASE_XY = np.array([70.0, 250.0])     # đế robot trong hệ world (mm)


def elbow_pole(q, h, r, a, b):
    F = kin.fk_frames(np.asarray(q))
    P = [F[k][:3, 3] * 1000 + [BASE_XY[0], BASE_XY[1], 0.0] for k in (3, 4, 5)]
    u = P[2][:2] - BASE_XY
    u /= np.linalg.norm(u)
    v = np.array([u[1], -u[0]])
    if np.dot(P[1][:2] - P[0][:2], v) > 0:
        v = -v
    xy = P[0][:2] + a * u + b * v
    return [h, r, float(xy[0]), float(xy[1]), h / 2]

ARM = [f"joint{i}" for i in range(1, 8)]


def main():
    trig, kind, vals = sys.argv[1], sys.argv[2], [float(v) for v in sys.argv[3:]]
    rclpy.init()
    n = SceneClient()
    n.standalone = True
    obj = make_object("intruder", kind, vals[:3], vals[3:6], vals[6] if len(vals) == 7 else 0) if kind == "box" \
        else make_object("intruder", "cylinder", vals[:2], vals[2:5]) if kind == "cylinder" else None
    n.world_objects()                       # chờ sẵn dịch vụ của move_group
    rec, lock, on, last = [], threading.Lock(), [False], [None]

    def cb(m):
        idx = {k: i for i, k in enumerate(m.name)}
        if not all(j in idx for j in ARM):
            return
        q = [m.position[idx[j]] for j in ARM]
        last[0] = q
        if on[0]:
            with lock:
                rec.append(q)

    rn = rclpy.create_node("intruder_recorder")              # nút riêng để ghi /joint_states và gọi check_states
    rn.create_subscription(JointState, "/joint_states", cb, 50)
    path = [None]
    rn.create_subscription(Path, "/planned_tcp_path", lambda m: path.__setitem__(0, [p.pose.position for p in m.poses]), 2)
    chk = rn.create_client(CheckStates, "/scene_tools/check_states")
    ex = MultiThreadedExecutor()
    ex.add_node(rn)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    print("sẵn sàng, chờ", trig, flush=True)
    while not os.path.exists(trig):
        time.sleep(0.005)
    after = os.environ.get("INTRUDER_AFTER_MOVE")            # MoveIt thuần không in mốc bắt đầu chạy: tự chờ khớp nhúc nhích
    if after:
        q0, t_end = np.array(last[0]), time.time() + 30.0
        while np.max(np.abs(np.array(last[0]) - q0)) < np.radians(0.2) and time.time() < t_end:
            time.sleep(0.005)
        time.sleep(float(after))
    t = time.time()
    if kind == "elbow":
        cyl = elbow_pole(last[0], *vals[:4])
        obj = make_object("intruder", "cylinder", cyl[:2], cyl[2:5])
        print("intruder thật: cylinder " + " ".join(f"{v:.0f}" for v in cyl), flush=True)
    if kind == "ahead":
        w, d, over, u = vals
        s = path[0][int(round(u * (len(path[0]) - 1)))]
        h = 1000 * s.z + over
        obj = make_object("intruder", "box", [w, d, h], [1000 * s.x, 1000 * s.y, h / 2])
        print(f"intruder thật: box {w:.0f} {d:.0f} {h:.0f} {1000 * s.x:.0f} {1000 * s.y:.0f} {h / 2:.0f}", flush=True)
    n.apply([obj])
    on[0] = True
    print(f"đã thêm intruder lúc {time.strftime('%H:%M:%S')}.{int(t * 1000) % 1000:03d} "
          f"(gửi mất {1000 * (time.time() - t):.0f} ms)", flush=True)
    os.remove(trig)
    while not os.path.exists(trig + ".end"):
        time.sleep(0.02)
    os.remove(trig + ".end")
    with lock:
        Q = np.array(rec)
    if len(Q) == 0:
        print("không ghi được /joint_states")
        return
    Q = Q[np.unique(np.linspace(0, len(Q) - 1, min(400, len(Q))).round().astype(int))]
    rq = CheckStates.Request()
    rq.positions = [float(v) for q in Q for v in q]
    rq.ignore = ["cube"]                    # bỏ tiếp xúc gripper–vật được gắp
    rq.stop_at_first, rq.compute_distance = False, True
    chk.wait_for_service(timeout_sec=10.0)
    fut = chk.call_async(rq)
    while not fut.done():
        time.sleep(0.02)
    r = fut.result()
    hit = [i for i, v in enumerate(r.valid) if not v and "intruder" in r.contact[i]]
    d = np.array(r.min_distance)
    near = [i for i in range(len(d)) if "intruder" in r.min_pair[i]]
    dmin = min((d[i] for i in near), default=None)
    print(f"SAU KHI VẬT CẢN XUẤT HIỆN ({len(Q)} tư thế đã đi qua): "
          + (f"VA CHẠM intruder ở {len(hit)} tư thế ({r.contact[hit[0]]})" if hit else "không va chạm intruder")
          + (f"; gần intruder nhất {1000 * dmin:.0f} mm" if dmin is not None else "; luôn cách intruder > 60 mm"),
          flush=True)
    ex.shutdown()                           # dừng luồng nhận tin trước khi rclpy giải phóng node, không thì tiến trình bị Aborted
    th.join(2.0)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
