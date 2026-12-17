"""Kiểm chứng chéo geom.py (tính trong tiến trình, coal) với dịch vụ scene_tools (C++, FCL của MoveIt).
Cần robot.launch.py đang chạy (có scene_tools). Với mỗi kịch bản: nạp cảnh, lấy N bộ góc ngẫu nhiên trong giới hạn
khớp (thêm các bộ góc sát vật cản), so sánh:
  - khoảng cách từng cặp (body, other) gần hơn ngưỡng: chênh lệch lớn nhất, cặp thiếu / thừa;
  - kết quả hợp lệ / va chạm của check_states và khoảng cách nhỏ nhất;
  - thời gian một truy vấn.
    python3 test/geom_xcheck.py [--n 200] [--scenes S01_tuong_chan,A01_khe_hai_cot] [--attach]
"""
import argparse
import os
import sys
import threading
import time

import numpy as np
import rclpy

os.environ["ROBOT7DOF_GEOM"] = "inproc"
from robot7dof_bridge import kin                                   # noqa: E402
from robot7dof_bridge.move_pose import MovePose, make_executor   # noqa: E402
from robot7dof_bridge.scene import SceneClient, load_yaml, objects_from_yaml  # noqa: E402
from robot7dof_scene_tools.srv import CheckStates, ComputeDistances  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
SCN = os.path.join(HERE, "..", "config", "scenes")


def svc_dist(mp, q, dmax, ignore):
    rq = ComputeDistances.Request()
    rq.positions, rq.max_distance, rq.include_self, rq.ignore = [float(v) for v in q], float(dmax), True, list(ignore)
    r = mp.wait(mp.dist_cli.call_async(rq), timeout=5.0)
    return {(r.body[i], r.other[i]): r.distance[i] for i in range(len(r.distance))}


def svc_check(mp, qs, ignore, dist):
    rq = CheckStates.Request()
    rq.positions = [float(v) for q in qs for v in q]
    rq.ignore, rq.stop_at_first, rq.compute_distance = list(ignore), False, dist
    return mp.wait(mp.chk_cli.call_async(rq))


def key(a, b):
    return (a, b) if a <= b else (b, a)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=150)
    ap.add_argument("--scenes", default="")
    ap.add_argument("--dmax", type=float, default=0.06)
    ap.add_argument("--attach", action="store_true", help="gắn vật 'cube' vào tay trước khi so (nếu cảnh có)")
    a = ap.parse_args()
    rclpy.init()
    mp, sc = MovePose(), SceneClient()
    ex = make_executor()
    ex.add_node(mp)
    ex.add_node(sc)
    threading.Thread(target=ex.spin, daemon=True).start()
    mp.need(mp.dist_cli, "scene_tools")
    time.sleep(1.0)
    names = a.scenes.split(",") if a.scenes else sorted(f[:-5] for f in os.listdir(SCN) if f.endswith(".yaml"))
    rng = np.random.default_rng(1)
    worst = dict(dd=0.0, miss=0, extra=0, vdiff=0, mdd=0.0)
    t_in, t_sv = [], []
    for nm in names:
        cfg = load_yaml(os.path.join(SCN, nm + ".yaml"))
        for o in sc.attached_objects():
            sc.detach(o)
        sc.load(objects_from_yaml(cfg))
        ignore = []
        if a.attach and "cube" in sc.world_objects():
            sc.attach("cube")
            ignore = ["cube:base_link"]
        time.sleep(0.5)
        mp.scene_changed()
        qs = [rng.uniform(kin.Q_MIN, kin.Q_MAX) for _ in range(a.n)]
        miss = extra = inside = 0
        dd_v = 0.0
        for q in qs:
            t = time.perf_counter()
            mine = {}
            for d, b, _l, _k, o, _ko, _p, _po, _n in mp.mirror.distances(q, a.dmax, True, ignore):
                mine[(b, o)] = min(d, mine.get((b, o), np.inf))   # khâu nhiều hình va chạm (cam_frame): lấy nhỏ nhất
            t_in.append(time.perf_counter() - t)
            t = time.perf_counter()
            ref = svc_dist(mp, q, a.dmax, ignore)
            t_sv.append(time.perf_counter() - t)
            M = {key(*k): v for k, v in mine.items()}
            R = {key(*k): v for k, v in ref.items()}
            for k in set(M) | set(R):
                if k in M and k in R:
                    if M[k] < 0 < R[k]:
                        # một hình nằm lọt trong hình kia: mesh rỗng của FCL chỉ đo mặt -> báo dương; bao lồi đo đúng
                        inside += 1
                    elif R[k] > 0 or M[k] > 0:       # khi lún: FCL và coal đo độ lún khác nhau, chỉ so khi có khe hở
                        dd_v = max(dd_v, abs(M[k] - R[k]))
                        if os.environ.get("XCHECK_DEBUG") and abs(M[k] - R[k]) > 1e-3:
                            print(f"   lệch {k}: geom {M[k] * 1000:.1f} mm, scene_tools {R[k] * 1000:.1f} mm")
                elif k in R and R[k] < a.dmax - 0.002:
                    miss += 1
                    if miss <= 3:
                        print(f"   thiếu {k}: scene_tools {R[k] * 1000:.1f} mm")
                elif k in M and M[k] < a.dmax - 0.002:
                    extra += 1
                    if extra <= 3:
                        print(f"   thừa {k}: geom {M[k] * 1000:.1f} mm")
        c1 = svc_check(mp, qs, ignore, True)
        c2 = mp.mirror.check(qs, ignore, stop_at_first=False, compute_distance=True)
        vdiff = sum(int(x != y) for x, y in zip(c1.valid, c2.valid))
        shown = 0
        for i, (x, y) in enumerate(zip(c1.valid, c2.valid)):
            if x != y and shown < 3:
                shown += 1
                print(f"   hợp lệ khác nhau ở bộ góc {i}: scene_tools {x} ({c1.contact[i]}), geom {y} ({c2.contact[i]})")
        md = [abs(x - y) for x, y, v in zip(c1.min_distance, c2.min_distance, c1.valid) if v and np.isfinite(x)]
        mdd = max(md, default=0.0)
        n_inv = sum(1 for v in c1.valid if not v)
        print(f"{nm:<22} khoảng cách: lệch ≤ {dd_v * 1000:.2f} mm, thiếu {miss}, thừa {extra}, lọt trong {inside} | hợp lệ khác "
              f"{vdiff}/{len(qs)} (va chạm {n_inv}) | d_min lệch ≤ {mdd * 1000:.2f} mm")
        worst["dd"] = max(worst["dd"], dd_v)
        worst["miss"] += miss
        worst["extra"] += extra
        worst["vdiff"] += vdiff
        worst["mdd"] = max(worst["mdd"], mdd)
    print(f"\nTỔNG: khoảng cách lệch ≤ {worst['dd'] * 1000:.2f} mm, thiếu {worst['miss']}, thừa {worst['extra']}, "
          f"hợp lệ khác {worst['vdiff']}, d_min lệch ≤ {worst['mdd'] * 1000:.2f} mm")
    print(f"thời gian một truy vấn khoảng cách: geom {1000 * np.mean(t_in):.3f} ms (p95 "
          f"{1000 * np.percentile(t_in, 95):.3f}), scene_tools {1000 * np.mean(t_sv):.3f} ms (p95 "
          f"{1000 * np.percentile(t_sv, 95):.3f})")
    for o in sc.attached_objects():
        sc.detach(o)
    rclpy.shutdown()
    return 0 if worst["miss"] + worst["extra"] + worst["vdiff"] == 0 and worst["dd"] < 1e-3 else 1


if __name__ == "__main__":
    sys.exit(main())
