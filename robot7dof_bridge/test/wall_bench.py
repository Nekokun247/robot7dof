"""So bộ lập đường tự viết (--global cbf+plan) với OMPL + bộ lọc CBF-QP trên bài TƯỜNG CHẮN, không chạy robot.
Mỗi ca: robot cầm hộp 28x28x92 mm (vật thật) ở một bên tường, phải sang bên kia. Cảnh nền S01_tuong_chan, tường đổi cỡ / vị trí / góc xoay,
điểm đầu và đích ngẫu nhiên. Chỉ giữ ca mà CBF-QP đi thẳng bị kẹt (--all: giữ hết). Cả hai cách đi qua đúng chuỗi bước của pick_place
(MovePose._plan_cbf_once, gồm làm mượt). Khoảng cách đo lại độc lập trên đường cuối, mỗi 0.25 độ.
Cần robot.launch.py sim:=true đang chạy.   python3 test/wall_bench.py -n 30 --seed 0 [--csv kq.csv]"""
import argparse
import copy
import csv
import math
import os
import sys
import threading
import time

import numpy as np
import rclpy

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import planner_bench as pb                                                    # noqa: E402
from robot7dof_bridge import cbf_qp, kin, smooth                              # noqa: E402
from robot7dof_bridge.move_pose import MovePose, make_executor                # noqa: E402
from robot7dof_bridge.scene import SceneClient, load_yaml                     # noqa: E402

Q_A = np.array([0.61, 0.67, -0.28, -0.36, 0.08, -0.53, 0.37])                 # đang cầm vật, phía +y của tường (S01, bước [7])
Q_B = np.array([-0.39, 0.38, -0.09, 0.14, -0.10, -0.76, 0.50])
CUBE = {"id": "cube", "link": "tool_link", "type": 1, "dims": [0.028, 0.028, 0.092], "touch": ["tool_link", "left_link", "right_link"]}
MODES = ("cbf+plan", "ompl+cbf", "moveit")


def plan(mp, mode, q, prm, fn, stat, excl):
    """Đường khớp tới q, hoặc None. moveit: OMPL RRTConnect của move_group như pick_place --global ompl, không qua bộ lọc nào."""
    if mode == "moveit":
        code, P = mp.plan_joints(q, 0.5)
        return P if code == 1 and P is not None and len(P) > 1 else None
    one = mp._plan_cbf_once(q, 0.5, mode, prm, fn, stat, lambda *_: None, exclude=excl)
    return one.qs if one is not None and one.ok else None


def attached(q):
    """Hộp cầm như lúc gắp từ trên, đầu ngón sâu 25 mm dưới mặt trên: tâm hộp ở phía trước đầu công cụ 92/2 - 25 = 21 mm."""
    T = np.eye(4)
    T[2, 3] = 0.092 / 2 - 0.025
    return [dict(CUBE, T=T.tolist())]


def scene_cfg(base, L, h, th, x, y, yaw):
    c = copy.deepcopy(base)
    c["obstacles"] = [{"id": "wall", "type": "box", "size": [L, th, h], "position": [x, y, h / 2], "yaw": yaw}]
    return c


def load(sc, mp, cfg, prob):
    for o in list(sc.attached_objects()):
        sc.detach(o)
    pb.load_yaml = lambda *_: cfg
    pb.setup_scene(sc, mp, "S01_tuong_chan", prob)


def clear_of(mp, qs, excl):
    """(khoảng cách nhỏ nhất tới vật cản mm, có va chạm) đo lại trên đường nội suy dày."""
    c = mp.mirror.check(smooth.densify(qs, math.radians(0.25)), excl, stop_at_first=False, compute_distance=True)
    return 1000 * min(c.min_distance), not all(c.valid)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-n", type=int, default=30)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--all", action="store_true")
    ap.add_argument("--csv", default="")
    a = ap.parse_args()
    rclpy.init()
    mp, sc = MovePose(), SceneClient()
    ex = make_executor()
    ex.add_node(mp)
    ex.add_node(sc)
    threading.Thread(target=ex.spin, daemon=True).start()
    time.sleep(1.0)
    base = load_yaml(os.path.join(pb.SCN, "S01_tuong_chan.yaml"))
    rng = np.random.default_rng(a.seed)
    excl = ("cube:base_link",)
    prob = {"attached": attached(Q_A)}
    rows, n, tries = [], 0, 0
    while n < a.n and tries < 60 * a.n:
        tries += 1
        L, h, th = rng.uniform(150, 320), rng.uniform(150, 300), rng.uniform(30, 80)
        cfg = scene_cfg(base, L, h, th, rng.uniform(420, 480), rng.uniform(240, 280), rng.uniform(-25, 25))
        q = []
        for q_ref, ys in ((Q_A, (0.12, 0.19)), (Q_B, (-0.19, -0.09))):
            T = kin.fk(q_ref)
            T[:3, 3] = rng.uniform(0.30, 0.43), rng.uniform(*ys), rng.uniform(0.08, 0.18)
            T[:3, :3] = kin.rot_exp(np.array([0, 0, rng.uniform(-0.8, 0.8)])) @ T[:3, :3]
            ik = kin.ik_point(T, q_ref, max_restarts=2, rng=rng, tol_p=1e-3, tol_o=1e-2)
            if not ik.ok:
                break
            q.append(ik.q)
        if len(q) < 2:
            continue
        load(sc, mp, cfg, prob)
        if not all(mp.check_states(q, excl).valid):
            continue
        prm = copy.copy(mp.cbf_params)
        fn = mp.dist_fn(excl, max_distance=prm.d_act)
        with mp.assume(q[0]):
            if min((x.d for p in q for x in fn(p)), default=1.0) < 0.012:
                continue
            if not a.all and cbf_qp.follow_path(np.array(q), fn, prm, secondary=mp.far_secondary).ok:
                continue
            line = f"ca {n:2d} tường {L:.0f}x{th:.0f}x{h:.0f}:"
            for mode in MODES:
                stat, t0 = {}, time.perf_counter()
                P = plan(mp, mode, q[1], prm, fn, stat, excl)
                t = time.perf_counter() - t0
                row = {"case": n, "mode": mode, "ok": P is not None, "t": t, "tier": stat.get("tier", "")}
                if row["ok"]:
                    P = np.asarray(P)
                    d, coll = clear_of(mp, P, excl)
                    row.update(ok=not coll, d_mm=d, len_deg=math.degrees(smooth.path_len(P)), T=pb.bridge_time(P)[1],
                               end=float(np.degrees(np.max(np.abs(P[-1] - q[1])))))
                    line += f"  {mode} {'xong' if not coll else 'VA CHẠM'}{' T%s' % row['tier'] if row['tier'] else ''} {t:.1f}s {row['len_deg']:.0f}° {d:.1f}mm |"
                else:
                    line += f"  {mode} KẸT {t:.1f}s |"
                rows.append(row)
            print(line, flush=True)
        n += 1
    for o in list(sc.attached_objects()):
        sc.detach(o)
    print(f"\n{n} ca (từ {tries} lần gieo){'' if a.all else ', CBF-QP đi thẳng đều kẹt'}")
    for mode in MODES:
        R = [r for r in rows if r["mode"] == mode]
        G = [r for r in R if r["ok"]]
        if not G:
            print(f"{mode:9s} {len(G)}/{len(R)}")
            continue
        ts = np.array([r["t"] for r in R])
        tiers = {k: sum(r["tier"] == k for r in G) for k in (1, 2, 3)} if mode == "cbf+plan" else ""
        print(f"{mode:9s} {len(G)}/{len(R)} đạt, tính {np.median(ts):.2f} s (p90 {np.percentile(ts, 90):.2f}, max {ts.max():.2f}), "
              f"dài {np.median([r['len_deg'] for r in G]):.0f}°, chạy {np.median([r['T'] for r in G]):.1f} s, "
              f"cách vật cản nhỏ nhất {min(r['d_mm'] for r in G):.1f} mm {'tầng ' + str(tiers) if tiers else ''}")
    if a.csv:
        with open(a.csv, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, ["case", "mode", "ok", "t", "tier", "d_mm", "len_deg", "T", "end"])
            w.writeheader()
            w.writerows(rows)
    os._exit(0)


if __name__ == "__main__":
    main()
