"""Đo thời gian từng phần của pick_place (wall clock, mọi luồng): bọc các hàm chính bằng bộ đếm rồi chạy pick_place
với đúng các tham số dòng lệnh. Cần robot.launch.py đang chạy.
    python3 test/time_profile.py --scene S01_tuong_chan [--no-prefetch] [các tham số khác của pick_place]
    ROBOT7DOF_GEOM=service python3 test/time_profile.py --scene S01_tuong_chan   # khoảng cách qua scene_tools (cũ)
Cuối bảng: "(thời lượng quỹ đạo)" = tổng thời gian các quỹ đạo gửi đi; tổng − dòng này = phần không chuyển động
(lập kế hoạch, chờ, bridge làm mượt quỹ đạo, gripper). "(gọi khoảng cách 1 trạng thái)" = số truy vấn khoảng cách."""
import collections
import functools
import threading
import time

import robot7dof_bridge.move_pose as mpm
import robot7dof_bridge.pick_place as ppm
import robot7dof_bridge.cbf_qp as cq

T = collections.defaultdict(float)
N = collections.Counter()
lock = threading.Lock()
depth = threading.local()


def wrap(owner, name, label=None):
    f = getattr(owner, name)
    label = label or f"{owner.__name__}.{name}"

    @functools.wraps(f)
    def g(*a, **k):
        t = time.perf_counter()
        try:
            return f(*a, **k)
        finally:
            with lock:
                T[label] += time.perf_counter() - t
                N[label] += 1
    setattr(owner, name, g)


for n in ["solve_ik", "rank_solutions", "line_own", "plan_joints", "go_joints_cbf", "exec_joint_path", "execute",
          "wait_reached", "settle_to", "check_states", "robust_valid", "refine_q", "polish_clearance", "path_risk",
          "dist_fn", "cartesian_fraction"]:
    if hasattr(mpm.MovePose, n):
        wrap(mpm.MovePose, n)
for n in ["access", "_cand_sols", "_straight", "go_global_cbf", "gripper"]:
    if hasattr(ppm.PickPlace, n):
        wrap(ppm.PickPlace, n)
for n in ["follow_path", "track_line", "path_clearance"]:
    if hasattr(cq, n):
        wrap(cq, n, f"cbf_qp.{n}")
        if hasattr(mpm, n):
            setattr(mpm, n, getattr(cq, n))
        if hasattr(ppm, n):
            setattr(ppm, n, getattr(cq, n))

# đếm số lần gọi dịch vụ khoảng cách (scene_tools) qua dist_fn trả về hàm: bọc hàm trả về
orig_dist_fn = mpm.MovePose.dist_fn


def dist_fn(self, *a, **k):
    fn = orig_dist_fn(self, *a, **k)

    def g(*aa, **kk):
        t = time.perf_counter()
        try:
            return fn(*aa, **kk)
        finally:
            with lock:
                T["  (gọi khoảng cách 1 trạng thái)"] += time.perf_counter() - t
                N["  (gọi khoảng cách 1 trạng thái)"] += 1
    return g


mpm.MovePose.dist_fn = dist_fn

# tổng thời lượng quỹ đạo gửi đi (robot thật sự chuyển động) để tách phần "chờ / tính"
orig_exec = mpm.MovePose.execute


def execute(self, goal, duration, monitor=None):
    with lock:
        T["  (thời lượng quỹ đạo)"] += float(duration)
        N["  (thời lượng quỹ đạo)"] += 1
    return orig_exec(self, goal, duration, monitor)


mpm.MovePose.execute = execute

t0 = time.perf_counter()
try:
    ppm.main()
finally:
    tot = time.perf_counter() - t0
    print(f"\n=== thời gian theo hàm (wall, s; có lồng nhau) — tổng {tot:.1f} s ===")
    for k, v in sorted(T.items(), key=lambda kv: -kv[1]):
        print(f"{k:<45} {v:8.2f} s  {N[k]:6d} lần  {1000 * v / max(N[k], 1):8.1f} ms/lần")
