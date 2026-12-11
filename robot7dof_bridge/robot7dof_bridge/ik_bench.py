"""So sánh IK: bộ giải đang nạp trong MoveIt (KDL hoặc TRAC-IK) với IK tự viết (kin.py).

  ros2 run robot7dof_bridge ik_bench fk --n 1000                  # 0. FK/Jacobian tự viết so với MoveIt (URDF)
  ros2 run robot7dof_bridge ik_bench point --n 300 --tag kdl     # A. IK theo điểm
  ros2 run robot7dof_bridge ik_bench line  --n 150 --tag kdl     # B. đi thẳng 80 mm (thêm --near 30 / --j7)
  ros2 run robot7dof_bridge ik_bench null  --n 100               # C. chuyển động tự thân khi khâu tay sát vật cản

Kết quả in ra màn hình và ghi thêm một dòng JSON vào /tmp/ik_bench.jsonl (để lập bảng).
Robot ảo (sim:=true) là đủ; các phép thử không làm robot chuyển động.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.msg import MoveItErrorCodes
from moveit_msgs.srv import GetCartesianPath, GetPositionIK
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor

from robot7dof_bridge import kin
from robot7dof_bridge.move_pose import ARM_JOINTS, GROUP, TIP, MovePose, mat_to_quat


def arm_clear(fn, q):
    """Khoảng cách nhỏ nhất thân cánh tay (link1…link7, không tính gripper) – vật cản, FCL trên mesh thật
    (dịch vụ scene_tools); None nếu không có cặp nào trong tầm truy vấn của fn."""
    x = kin.min_obstacle(fn(q))
    return None if x is None else x.d


def random_valid_q(mp, rng, n, j7=False):
    """Bộ góc ngẫu nhiên hợp lệ (không va chạm, kể cả với ván đế / mặt bàn và tự va chạm theo self_pairs)."""
    out = []
    while len(out) < n:
        q = kin.Q_MIN + rng.random(7) * (kin.Q_MAX - kin.Q_MIN)
        if j7:                                                      # J7 sát giới hạn (110…124°)
            q[6] = math.radians(rng.choice([-1, 1]) * rng.uniform(110, 124))
        if kin.fk(q)[2, 3] < 0.02:                                  # đầu tool dưới mặt bàn
            continue
        if mp.state_valid(q)[0]:
            out.append(q)
    return out


def moveit_ik(mp, T, seed, timeout=0.1):
    rq = GetPositionIK.Request()
    r = rq.ik_request
    r.group_name, r.ik_link_name, r.avoid_collisions = GROUP, TIP, True
    st = mp.current_state()
    pos = list(st.joint_state.position)
    for i, n in enumerate(st.joint_state.name):
        if n in ARM_JOINTS:
            pos[i] = float(seed[ARM_JOINTS.index(n)])
    st.joint_state.position = pos
    r.robot_state = st
    r.timeout = Duration(seconds=timeout).to_msg()
    ps = PoseStamped()
    ps.header.frame_id = "base_link"
    ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = map(float, T[:3, 3])
    (ps.pose.orientation.x, ps.pose.orientation.y,
     ps.pose.orientation.z, ps.pose.orientation.w) = mat_to_quat(T[:3, :3])
    r.pose_stamped = ps
    t = time.perf_counter()
    res = mp.wait(mp.ik.call_async(rq))
    dt = time.perf_counter() - t
    if res.error_code.val != MoveItErrorCodes.SUCCESS:
        return None, dt
    sol = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
    return np.array([sol[j] for j in ARM_JOINTS]), dt


def own_ik(mp, T, seed, rng, tries=5):
    """LM-DLS tự viết (kin.ik_point): mốc so sánh, không dùng trong hệ thống."""
    t = time.perf_counter()
    for k in range(tries):
        r = kin.ik_point(T, seed if k == 0 else None, rng=rng, max_restarts=30, tol_p=1e-4, tol_o=1e-3)
        if r.ok and mp.state_valid(r.q)[0]:
            return r.q, time.perf_counter() - t
    return None, time.perf_counter() - t


def summarize(name, qs, ts, Ts):
    ok = [q for q in qs if q is not None]
    n = len(qs)
    res = {"engine": name, "n": n, "success": len(ok) / n,
           "t_med_ms": float(np.median(ts) * 1000), "t_p95_ms": float(np.percentile(ts, 95) * 1000)}
    if ok:
        mm = np.array([kin.joint_margins_deg(q) for q in ok])
        res.update({
            "min_margin_deg_mean": float(np.mean(mm.min(axis=1))),
            "j7_margin_deg_mean": float(np.mean(mm[:, 6])),
            "j7_within5_pct": float(np.mean(mm[:, 6] < 5.0) * 100),
            "any_within5_pct": float(np.mean(mm.min(axis=1) < 5.0) * 100),
            "manip_mean": float(np.mean([kin.manipulability(kin.jacobian(kin.fk_frames(q))) for q in ok])),
            "err_mm_max": float(max(np.linalg.norm(kin.pose_error(T, kin.fk(q))[:3]) * 1000
                                    for q, T in zip(qs, Ts) if q is not None)),
        })
    return res


def bench_point(mp, n, tag, rng):
    qs_true = random_valid_q(mp, rng, n)
    Ts = [kin.fk(q) for q in qs_true]
    home = np.zeros(7)
    out = []
    for name, fn in ((f"MoveIt ({tag})", lambda T: moveit_ik(mp, T, home)),
                     ("tự viết (LM-DLS + null-space)", lambda T: own_ik(mp, T, home, rng))):
        if tag == "skip-own" and name.startswith("tự"):
            continue
        qs, ts = [], []
        for T in Ts:
            q, dt = fn(T)
            qs.append(q)
            ts.append(dt)
        out.append(summarize(name, qs, ts, Ts))
    return out


def line_moveit(mp, q0, Tg):
    rq = GetCartesianPath.Request()
    rq.header.frame_id = "base_link"
    st = mp.current_state()
    pos = list(st.joint_state.position)
    for i, nm in enumerate(st.joint_state.name):
        if nm in ARM_JOINTS:
            pos[i] = float(q0[ARM_JOINTS.index(nm)])
    st.joint_state.position = pos
    rq.start_state = st
    rq.group_name, rq.link_name = GROUP, TIP
    w = Pose()
    w.position.x, w.position.y, w.position.z = map(float, Tg[:3, 3])
    w.orientation.x, w.orientation.y, w.orientation.z, w.orientation.w = mat_to_quat(Tg[:3, :3])
    rq.waypoints = [w]
    rq.max_step = 0.002
    rq.revolute_jump_threshold = 0.0                  # không cắt: để đo bước nhảy thật
    rq.avoid_collisions = True
    t = time.perf_counter()
    res = mp.wait(mp.cart.call_async(rq))
    dt = time.perf_counter() - t
    names = res.solution.joint_trajectory.joint_names
    idx = [names.index(j) for j in ARM_JOINTS] if names else []
    qs = [np.array([p.positions[i] for i in idx]) for p in res.solution.joint_trajectory.points]
    return res.fraction, qs, dt


def path_metrics(fn, qs):
    if len(qs) < 2:
        return None
    Q = np.asarray(qs)
    jump = float(np.degrees(np.max(np.abs(np.diff(Q, axis=0)))))
    mm = np.array([kin.joint_margins_deg(q) for q in Q])
    cl = [arm_clear(fn, q) for q in Q[:: max(1, len(Q) // 20)]]
    cl = [c for c in cl if c is not None]
    ac = arm_clear(fn, Q[-1])
    return {"jump_deg": jump, "min_margin": float(mm.min()), "j7_margin": float(mm[:, 6].min()),
            "j7_end": float(mm[-1, 6]), "arm_clear_end_mm": None if ac is None else float(ac * 1000),
            "clear_mm": float(min(cl) * 1000) if cl else None,
            "joint_travel_deg": float(np.degrees(np.sum(np.abs(np.diff(Q, axis=0)))))}


def bench_line(mp, n, tag, rng, length=0.08, near=None, j7=False):
    fn = mp.dist_fn(max_distance=0.15)
    cases = []
    while len(cases) < n:
        q0 = random_valid_q(mp, rng, 1, j7=j7)[0]
        if near is not None:                                       # chỉ lấy ca có thân tay bắt đầu gần vật cản
            c = arm_clear(fn, q0)
            if c is None or c > near:
                continue
        d = rng.normal(size=3)
        d /= np.linalg.norm(d)
        Tg = kin.fk(q0)
        Tg[:3, 3] += d * length
        if Tg[2, 3] < 0.02:
            continue
        cases.append((q0, Tg))
    engines = [(f"MoveIt cartesian ({tag})", None), ("tự viết, không null-space", kin.NullWeights(**kin.NULL_OFF)),
               ("tự viết, có null-space", kin.NullWeights())]
    per = {name: [] for name, _ in engines}                       # (thành công, thời gian, chỉ số) theo từng ca
    for q0, Tg in cases:
        for name, w in engines:
            if w is None:
                f, qs, dt = line_moveit(mp, q0, Tg)
                m = path_metrics(fn, qs)
                good = f >= 0.999 and m is not None and m["jump_deg"] <= math.degrees(0.2)
            else:
                mp.null_w = w
                t = time.perf_counter()
                r = mp.line_own("base_link", Tg[:3, 3], Tg[:3, :3], start_q=q0, every=4)
                dt = time.perf_counter() - t
                m = path_metrics(fn, r.qs)
                good = r.ok
            per[name].append((good, dt, m))
    common = [i for i in range(n) if all(per[nm][i][0] for nm in per)]
    out = []
    for name, rows in per.items():
        res = {"engine": name, "n": n, "success": float(np.mean([r[0] for r in rows])),
               "t_med_ms": float(np.median([r[1] for r in rows]) * 1000), "n_common": len(common)}
        mets = [rows[i][2] for i in common]
        if mets:
            for k in ("jump_deg", "min_margin", "j7_margin", "j7_end", "clear_mm", "arm_clear_end_mm",
                      "joint_travel_deg"):
                vals = [m[k] for m in mets if m[k] is not None]
                if vals:
                    res[k] = float(np.mean(vals))
            res["clear_min_mm"] = float(min(m["clear_mm"] for m in mets if m["clear_mm"] is not None)) \
                if any(m["clear_mm"] is not None for m in mets) else None
            res["j7_within15_pct"] = float(np.mean([m["j7_margin"] < 15 for m in mets]) * 100)
            res["j7_end_within5_pct"] = float(np.mean([m["j7_end"] < 5 for m in mets]) * 100)
            ace = [m["arm_clear_end_mm"] for m in mets if m["arm_clear_end_mm"] is not None]
            if ace:
                res["arm_end_within20_pct"] = float(np.mean(np.array(ace) < 20) * 100)
            res["near_obst_pct"] = float(np.mean([m["clear_mm"] is not None and m["clear_mm"] < 30
                                                  for m in mets]) * 100)
            res["jump_max_deg"] = float(max(m["jump_deg"] for m in mets))
        out.append(res)
    mp.null_w = kin.NullWeights()
    return out


def bench_avoid(mp, n, rng, length=0.08, near=0.04, d_s=0.010):
    """Giai đoạn 5: so sánh 4 luật đi thẳng trên các ca KHÓ — thân tay bắt đầu gần vật cản (< near) và tool được yêu
    cầu đi VỀ PHÍA vật cản (ngược pháp tuyến cặp gần nhất, cộng nhiễu). Chỉ số trên mọi điểm của đường:
    khe hở nhỏ nhất thân tay–vật cản và giữa các khâu (FCL), tỉ lệ ca xuống dưới d_s, tỉ lệ ca va chạm (MoveIt
    check), tới đích hay không, sai số cuối, khoảng dư khớp, thời gian lập đường."""
    fn = mp.dist_fn(max_distance=0.15)
    cases, tries = [], 0
    while len(cases) < n:
        tries += 1
        if tries > 400 * n:
            raise RuntimeError("không tìm đủ ca gần vật cản (đã nạp scene chưa?)")
        q0 = random_valid_q(mp, rng, 1)[0]
        mo = kin.min_obstacle(fn(q0))
        if mo is None or not (d_s + 0.005 < mo.d < near):
            continue
        d = -mo.n + 0.5 * rng.normal(size=3)                       # về phía vật cản
        d /= np.linalg.norm(d)
        Tg = kin.fk(q0)
        Tg[:3, 3] += d * length
        if Tg[2, 3] < 0.03:
            continue
        cases.append((q0, Tg))
    methods = [("MoveIt cartesian", "moveit"), ("tự viết + null-space (GĐ4)", "own"),
               ("bài báo ICMT2025 (mở rộng)", "paper"), ("CBF-QP (đề xuất)", "cbf")]
    rows = {m: [] for _, m in methods}
    for q0, Tg in cases:
        for _, m in methods:
            t = time.perf_counter()
            if m == "moveit":
                f, qs, _ = line_moveit(mp, q0, Tg)
                reached = f >= 0.999
                fe = None
            else:
                mp.line_method = m
                r = mp.line_own("base_link", Tg[:3, 3], Tg[:3, :3], start_q=q0, partial=True)
                qs, reached, fe = r.qs, r.ok, r.final_err[0]
            dt = time.perf_counter() - t
            if len(qs) < 2:
                rows[m].append({"reached": False, "t": dt, "empty": True})
                continue
            Q = np.asarray(qs)
            arm, slf = [], []
            for q in Q:
                pr = fn(q)
                a_, s_ = kin.min_obstacle(pr), kin.min_self(pr)
                arm.append(a_.d if a_ else 0.15)
                slf.append(s_.d if s_ else 0.15)
            c = mp.check_states(list(Q), stop_at_first=True)
            mm = np.array([kin.joint_margins_deg(q) for q in Q])
            p_end = kin.fk(Q[-1])[:3, 3]
            rows[m].append({"reached": reached, "t": dt, "arm_min": min(arm), "self_min": min(slf),
                            "collide": c.first_invalid >= 0, "margin": float(mm.min()),
                            "end_err_mm": float(np.linalg.norm(p_end - Tg[:3, 3]) * 1000) if fe is None else fe,
                            "jump_deg": float(np.degrees(np.max(np.abs(np.diff(Q, axis=0)))))})
    mp.line_method = "own"
    out = []
    for name, m in methods:
        R = [r for r in rows[m] if not r.get("empty")]
        res = {"method": name, "n": n, "reached_pct": 100 * float(np.mean([r["reached"] for r in rows[m]])),
               "t_med_ms": 1000 * float(np.median([r["t"] for r in rows[m]]))}
        if R:
            res.update({"collide_pct": 100 * float(np.mean([r["collide"] for r in R])),
                        "below_ds_pct": 100 * float(np.mean([min(r["arm_min"], r["self_min"]) < d_s - 5e-4 for r in R])),
                        "arm_min_mm": 1000 * float(min(r["arm_min"] for r in R)),
                        "arm_min_mean_mm": 1000 * float(np.mean([r["arm_min"] for r in R])),
                        "self_min_mm": 1000 * float(min(r["self_min"] for r in R)),
                        "margin_min_deg": float(min(r["margin"] for r in R)),
                        "end_err_mm_med": float(np.median([r["end_err_mm"] for r in R])),
                        "jump_max_deg": float(max(r["jump_deg"] for r in R))})
        out.append(res)
    return out


def bench_fk(mp, n, rng):
    """Kiểm chứng chéo: FK + Jacobian tự viết so với /compute_fk của MoveIt (đọc URDF)."""
    from moveit_msgs.srv import GetPositionFK
    from robot7dof_bridge.move_pose import quat_to_mat
    cli = mp.create_client(GetPositionFK, "compute_fk")
    cli.wait_for_service(timeout_sec=10.0)
    ep, eo, ej = [], [], []
    for i in range(n):
        q = np.zeros(7) if i == 0 else kin.Q_MIN + rng.random(7) * (kin.Q_MAX - kin.Q_MIN)
        rq = GetPositionFK.Request()
        rq.header.frame_id, rq.fk_link_names = "base_link", [TIP]
        rq.robot_state.joint_state.name = list(ARM_JOINTS)
        rq.robot_state.joint_state.position = [float(v) for v in q]
        ps = mp.wait(cli.call_async(rq)).pose_stamped[0].pose
        p = np.array([ps.position.x, ps.position.y, ps.position.z])
        R = quat_to_mat(ps.orientation.x, ps.orientation.y, ps.orientation.z, ps.orientation.w)
        F = kin.fk_frames(q)
        ep.append(np.linalg.norm(F[-1][:3, 3] - p) * 1000)
        eo.append(math.degrees(np.linalg.norm(kin.rot_log(F[-1][:3, :3] @ R.T))))
        J = kin.jacobian(F)
        Jn = np.zeros((6, 7))
        for j in range(7):
            d = np.zeros(7)
            d[j] = 1e-7
            Jn[:, j] = kin.pose_error(kin.fk(q + d), F[-1]) / 1e-7
        ej.append(float(np.abs(J - Jn).max()))
        if i == 0:
            print(f"home: MoveIt {np.round(p * 1000, 2)} mm, tự viết {np.round(F[-1][:3, 3] * 1000, 2)} mm")
    return [{"engine": "FK/Jacobian tự viết vs MoveIt", "n": n, "pos_err_max_mm": float(max(ep)),
             "ori_err_max_deg": float(max(eo)), "jac_vs_numeric_max": float(max(ej))}]


def bench_null(mp, n, rng, near=0.025):
    """C. Chuyển động tự thân: khâu tay sát vật cản -> giữ nguyên tool, đẩy khâu ra xa bằng null-space."""
    fn = mp.dist_fn(max_distance=0.15)                 # đo trước/sau
    fn_null = mp.dist_fn()                             # vùng ảnh hưởng của null-space
    b, a, err, ok_valid, tries = [], [], [], 0, 0
    while len(b) < n:
        tries += 1
        if tries > 200 * n:
            raise RuntimeError("không tìm được tư thế có thân tay sát vật cản (đã nạp scene chưa?)")
        q = random_valid_q(mp, rng, 1)[0]
        c = arm_clear(fn, q)
        if c is None or not (0.0 < c < near):
            continue
        q2 = kin.self_motion(q, kin.NullWeights(), fn_null, steps=300)
        e = kin.pose_error(kin.fk(q), kin.fk(q2))
        b.append(c * 1000)
        c2 = arm_clear(fn, q2)
        a.append(150.0 if c2 is None else c2 * 1000)
        err.append(np.linalg.norm(e[:3]) * 1000)
        ok_valid += mp.state_valid(q2)[0]
    return [{"engine": "chuyển động tự thân (tự viết)", "n": n, "arm_clear_before_mm": float(np.mean(b)),
             "arm_clear_after_mm": float(np.mean(a)), "arm_clear_after_median_mm": float(np.median(a)),
             "still_within_near_pct": float(np.mean(np.array(a) < near * 1000) * 100),
             "tool_err_max_mm": float(max(err)), "valid_after_pct": ok_valid / n * 100}]


def main():
    ap = argparse.ArgumentParser(prog="ik_bench")
    ap.add_argument("what", choices=["fk", "point", "line", "null", "avoid"])
    ap.add_argument("--n", type=int, default=200)
    ap.add_argument("--tag", default="kdl", help="tên bộ giải đang nạp trong MoveIt (để ghi vào bảng)")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--near", type=float, default=None, help="line: chỉ lấy ca có khâu tay cách vật cản < near mm")
    ap.add_argument("--j7", action="store_true", help="line: chỉ lấy ca bắt đầu với J7 sát giới hạn (110…124°)")
    a = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    rclpy.init()
    mp = MovePose()
    ex = SingleThreadedExecutor()
    ex.add_node(mp)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    try:
        mp.current_state()
        rng = np.random.default_rng(a.seed)
        res = (bench_fk(mp, a.n, rng) if a.what == "fk" else
               bench_point(mp, a.n, a.tag, rng) if a.what == "point" else
               bench_null(mp, a.n, rng) if a.what == "null" else
               bench_avoid(mp, a.n, rng, near=0.04 if a.near is None else a.near / 1000) if a.what == "avoid" else
               bench_line(mp, a.n, a.tag, rng,
                                                                         near=None if a.near is None else a.near / 1000,
                                                                         j7=a.j7))
        for r in res:
            r["what"] = a.what + ("" if a.near is None else f"-near{a.near:.0f}") + ("-j7" if a.j7 else "")
            print(json.dumps(r, ensure_ascii=False))
            with open("/tmp/ik_bench.jsonl", "a") as f:
                f.write(json.dumps(r, ensure_ascii=False) + "\n")
        return 0
    except (RuntimeError, TimeoutError) as e:
        print(f"lỗi: {e}")
        return 1
    finally:
        ex.shutdown()
        th.join(timeout=2.0)
        mp.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
