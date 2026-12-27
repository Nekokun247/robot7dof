"""So sánh bộ lập kế hoạch OMPL cho đoạn đi xa (giai đoạn 2): RRTConnect, RRTstar, BITstar (có giới hạn thời gian).

Bài toán lấy từ các lần chạy pick_place thật: chạy pick_place với ROBOT7DOF_DUMP_FAR=<thư mục>/<kịch bản>.jsonl, mỗi
đoạn đi xa (tới chỗ gắp, mang vật tới chỗ thả, về home) ghi một dòng: góc đầu, góc đích, exclude, vật đang cầm.
Công cụ nạp lại đúng cảnh + vật đang cầm rồi, KHÔNG chạy robot (trạng thái đầu là trạng thái giả định), với mỗi bộ lập
kế hoạch lặp N lần cùng chuỗi bước của hệ thống: OMPL -> bộ lọc CBF-QP (có mục tiêu phụ) -> làm mượt (smooth.py).
Chỉ số mỗi lần: thành công, thời gian lập (OMPL / lọc / làm mượt), độ dài đường khớp (thô / sau lọc / sau làm mượt),
khoảng cách nhỏ nhất tới vật cản, khả năng thao tác nhỏ nhất, góc gấp lớn nhất, thời gian chạy ước lượng
(luật hình thang của exec_joint_path, rồi bridge chọn luật nhanh nhất như timing: scurve; kèm cách cũ timing: auto).
Cần robot.launch.py (sim) đang chạy.
    python3 test/planner_bench.py --dir /tmp/far --runs 10 [--planners RRTConnect,RRTstar,BITstar] [--time 1.0]
    [--csv /tmp/bench.csv] [--ablation]  (ablation: thêm biến thể RRTConnect không làm mượt / không mục tiêu phụ)
"""
import argparse
import copy
import csv
import json
import math
import os
import sys
import threading
import time

import numpy as np
import rclpy

HERE = os.path.dirname(os.path.abspath(__file__))
from robot7dof_bridge import cbf_qp, kin, smooth                            # noqa: E402
from robot7dof_bridge.move_pose import MovePose, make_executor
from robot7dof_bridge.path_timing import run_law      # noqa: E402
from robot7dof_bridge.scene import SceneClient, load_yaml, objects_from_yaml  # noqa: E402
from moveit_msgs.msg import CollisionObject                                   # noqa: E402
from shape_msgs.msg import SolidPrimitive                                     # noqa: E402
from geometry_msgs.msg import Pose                                            # noqa: E402

import robot7dof_bridge                                                       # noqa: E402
sys.path.insert(0, os.path.dirname(robot7dof_bridge.__file__))               # robot_bridge dùng import phẳng
from timing import stretch_to_cap                                         # noqa: E402
from robot_bridge import ACC_CAP, fir_smooth, quintic_resample, retime_quintic, retime_scurve   # noqa: E402

SCN = os.path.join(HERE, "..", "config", "scenes")


def mat_quat(R):
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return x, y, z, w


def bridge_time(qs, speed=0.5, dt=0.02, fir_w=0.2, fir_dev=0.5, ratio=1.5):
    """(T exec_joint_path, T bridge timing: scurve, T bridge timing: auto) cho đường qs (rad)."""
    ts, v, a = run_law(qs, speed)
    p, vd, ad = np.degrees(qs), np.degrees(v), np.degrees(a)
    _, _, Ts = retime_scurve(ts, p, vd, ad, dt)
    _, _, Tq = retime_quintic(ts, p, vd, ad, dt)
    _, qf = quintic_resample(ts, p, vd, ad, dt)
    qf, _, _ = fir_smooth(qf, dt, fir_w, 2, fir_dev)
    qf, _ = stretch_to_cap(qf, dt, ACC_CAP)
    Tf = (len(qf) - 1) * dt
    t_auto = Tq if Tq <= ratio * ts[-1] else Tf
    return float(ts[-1]), float(min(Ts, Tq, Tf)), float(t_auto)


def setup_scene(sc, mp, scene, prob):
    for o in list(sc.attached_objects()):
        sc.detach(o)
    cfg = load_yaml(os.path.join(SCN, scene + ".yaml"))
    sc.load(objects_from_yaml(cfg))
    for at in prob["attached"]:
        co = CollisionObject()
        co.id = at["id"]
        sp = SolidPrimitive()
        sp.type, sp.dimensions = at["type"], at["dims"]
        co.primitives = [sp]
        T = np.array(at["T"])
        ps = Pose()
        ps.position.x, ps.position.y, ps.position.z = [float(x) for x in T[:3, 3]]
        ps.orientation.x, ps.orientation.y, ps.orientation.z, ps.orientation.w = mat_quat(T[:3, :3])
        sc.attach(at["id"], link=at["link"], touch=tuple(at["touch"]), co=co, pose_in_link=ps)
    time.sleep(0.3)
    mp.scene_changed()
    mp.mirror.refresh(force=True)


def one_run(mp, prob, planner, t_budget, use_smooth=True, use_sec=True, speed=0.5):
    q0, q = np.array(prob["start"]), np.array(prob["goal"])
    excl = tuple(prob["exclude"])
    out = {"ok": False}
    with mp.assume(q0):
        prm = copy.copy(mp.cbf_params)
        fn = mp.dist_fn(excl, max_distance=prm.d_act)
        dg = [x.d for x in fn(q)]
        if dg and min(dg) < prm.d_safe:
            prm.d0, prm.e_track = max(min(dg) - 0.002, 0.002), 0.0
        t0 = time.perf_counter()
        code, path = mp.plan_joints(q, speed, planner=planner, time_s=t_budget)
        out["t_plan"] = time.perf_counter() - t0
        if path is None:
            out["why"] = f"OMPL {code}"
            return out
        ref = np.vstack([q0, path[1:]])
        out["len_raw"] = smooth.path_len(ref)
        dr = cbf_qp.path_clearance(ref, fn)
        out["clear_raw"] = dr[2]
        t0 = time.perf_counter()
        r = cbf_qp.follow_path(ref, fn, prm, secondary=mp.far_secondary if use_sec else None)
        out["t_filter"] = time.perf_counter() - t0
        if not r.ok:
            out["why"] = f"CBF-QP: {r.reason}"
            return out
        out["len_filt"] = smooth.path_len(r.qs)
        out["kink_filt"] = smooth.max_turn_deg(r.qs)
        out["T_exec_filt"] = bridge_time(np.asarray(r.qs), speed)
        stat = {}
        t0 = time.perf_counter()
        if use_smooth:
            mp._smooth_result(r, prm, stat, lambda *_: None, exclude=excl)
        out["t_smooth"] = time.perf_counter() - t0
        qs = np.asarray(r.qs, float)
        d, coll, pair = mp.path_risk(qs, excl)
        if coll:
            out["why"] = f"va chạm {pair}"
            return out
        out.update(ok=True, len=smooth.path_len(qs), kink=smooth.max_turn_deg(qs), clear=d,
                   manip=min(kin.manip_rel(x) for x in qs), T_exec=bridge_time(qs, speed))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", default="/tmp/far")
    ap.add_argument("--runs", type=int, default=10)
    ap.add_argument("--planners", default="RRTConnect,RRTstar,BITstar")
    ap.add_argument("--time", type=float, default=1.0, help="thời gian cho RRTstar / BITstar (s)")
    ap.add_argument("--csv", default="")
    ap.add_argument("--ablation", action="store_true")
    a = ap.parse_args()
    rclpy.init()
    mp, sc = MovePose(), SceneClient()
    ex = make_executor()
    ex.add_node(mp)
    ex.add_node(sc)
    threading.Thread(target=ex.spin, daemon=True).start()
    time.sleep(1.0)
    variants = [(p, True, True) for p in a.planners.split(",")]
    if a.ablation:
        variants += [("RRTConnect", False, True), ("RRTConnect", True, False)]
    rows = []
    files = sorted(f for f in os.listdir(a.dir) if f.endswith(".jsonl"))
    for fname in files:
        scene = fname[:-6]
        probs = [json.loads(x) for x in open(os.path.join(a.dir, fname), encoding="utf-8") if x.strip()]
        for pi, prob in enumerate(probs):
            setup_scene(sc, mp, scene, prob)
            for planner, use_sm, use_sec in variants:
                tag = planner + ("" if use_sm else "-noSmooth") + ("" if use_sec else "-noSec")
                for k in range(a.runs):
                    res = one_run(mp, prob, planner, a.time, use_sm, use_sec)
                    res.update(scene=scene, seg=pi, attached=bool(prob["attached"]), variant=tag, run=k)
                    rows.append(res)
                ok = [x for x in rows if x["scene"] == scene and x["seg"] == pi and x["variant"] == tag]
                n_ok = sum(x["ok"] for x in ok)
                print(f"{scene} đoạn {pi} {tag:22s} {n_ok}/{a.runs} thành công", flush=True)
    for o in list(sc.attached_objects()):
        sc.detach(o)
    summarize(rows)
    if a.csv:
        keys = sorted({k for r in rows for k in r})
        with open(a.csv, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, keys)
            w.writeheader()
            for r in rows:
                rr = dict(r)
                for kk in ("T_exec", "T_exec_filt"):
                    if kk in rr:
                        rr[kk] = ";".join(f"{v:.3f}" for v in rr[kk])
                w.writerow(rr)
    rclpy.shutdown()


def summarize(rows):
    def med(v):
        v = [x for x in v if x is not None]
        return float(np.median(v)) if v else float("nan")

    print("\nbiến thể               | thành công | t lập (s) OMPL / lọc / mượt | độ dài khớp (°) thô / lọc / cuối |"
          " cách vật cản min (mm) | w/w_home min | góc gấp max (°) | T chạy (s) MovePose / bridge mới / bridge cũ")
    for tag in dict.fromkeys(r["variant"] for r in rows):
        R = [r for r in rows if r["variant"] == tag]
        G = [r for r in R if r["ok"]]
        print(f"{tag:22s} | {len(G):3d}/{len(R):3d}   | "
              f"{med([r.get('t_plan') for r in R]):.2f} / {med([r.get('t_filter') for r in G]):.2f} / "
              f"{med([r.get('t_smooth') for r in G]):.2f} | "
              f"{math.degrees(med([r.get('len_raw') for r in G])):.0f} / {math.degrees(med([r.get('len_filt') for r in G])):.0f}"
              f" / {math.degrees(med([r.get('len') for r in G])):.0f} | "
              f"{1000 * min([r['clear'] for r in G if r.get('clear') is not None], default=float('nan')):.1f} (trung vị "
              f"{1000 * med([r.get('clear') for r in G]):.1f}) | {min([r['manip'] for r in G], default=float('nan')):.2f} | "
              f"{med([r.get('kink') for r in G]):.1f} | "
              f"{med([r['T_exec'][0] for r in G]):.2f} / {med([r['T_exec'][1] for r in G]):.2f} / "
              f"{med([r['T_exec_filt'][2] for r in G]):.2f}")
    print("(trung vị trên mọi lần thành công; 'bridge cũ' = đường KHÔNG làm mượt + timing: auto như trước 12/12/2026)")


if __name__ == "__main__":
    main()
