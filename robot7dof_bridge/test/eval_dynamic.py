"""Đánh giá một lần thử vật cản động: khoảng cách THẬT giữa robot (theo /joint_states đã ghi) và vật cản (trạng thái thật
của dyn_obstacle_sim, không nhiễu, không trễ, không nới), tính trên mesh va chạm của robot (geom.py, coal).

    python3 test/eval_dynamic.py joints.csv obstacle.csv [--json out.json]

In: khoảng cách nhỏ nhất, thời điểm, cặp; thời gian robot ở dưới 10 / 20 mm; tốc độ lớn nhất của đầu công cụ khi vật
cản cách < 100 mm; tốc độ vật cản; tốc độ robot tiến về vật cản lúc chạm (tiêu chí SSM: robot phải đứng yên / đang lùi).
Vật đang cầm không được tính (chỉ mesh robot + ngón kẹp). Mốc thời gian hai file là giờ hệ thống (epoch) nên ghép trực tiếp được.
"""
import argparse
import json
import os

import numpy as np

from robot7dof_bridge import geom, kin
from robot7dof_bridge.dyn_obstacles import DynObstacle, dyn_proximities

HERE = os.path.dirname(os.path.abspath(__file__))
DESC = os.path.normpath(os.path.join(HERE, "..", "..", "robot7dof_description"))
ARM = [f"joint{i}" for i in range(1, 8)]


def robot_model():
    import xacro

    def res(u):
        pre = "package://robot7dof_description/"
        return os.path.join(DESC, u[len(pre):]) if u.startswith(pre) else geom.resolve(u)
    doc = xacro.process_file(os.path.join(DESC, "urdf", "robot.urdf.xacro"))
    rm = geom.RobotModel(doc.toxml(), ARM, resolver=res)
    rm.use_dh(kin.fk_frames, "base_link")
    return rm


def load_csv(p):
    with open(p, encoding="utf-8") as f:
        head = f.readline().strip().split(",")
        rows = [list(map(float, ln.split(","))) for ln in f if ln.strip()]
    return head, np.array(rows)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("joints")
    ap.add_argument("obstacle")
    ap.add_argument("--json", default=None)
    a = ap.parse_args()
    _, J = load_csv(a.joints)
    _, O = load_csv(a.obstacle)
    rm = robot_model()
    sg = geom.SceneGeom(rm)
    X = rm.link_poses(np.zeros(7))
    T_bw = np.linalg.inv(X["base_link"])
    t_o = O[:, 0]
    # nội suy góc khớp lên mốc thời gian của vật cản (30 Hz) trong khoảng chung
    t0, t1 = max(J[0, 0], t_o[0]), min(J[-1, 0], t_o[-1])
    ts = t_o[(t_o >= t0) & (t_o <= t1)]
    res = []
    for t in ts:
        q = np.array([np.interp(t, J[:, 0], J[:, i + 1]) for i in range(7)])
        k = int(np.argmin(np.abs(t_o - t)))
        c = O[k, 1:4] / 1000.0
        size = O[k, 7:10] / 1000.0
        ob = DynObstacle("o", c, size, 0.0, np.zeros(3), 0.0, t, False, "static")
        pr = [x for x in dyn_proximities(sg, q, [ob], t, T_bw, max_distance=1.0) if x.k >= 1]
        if not pr:
            continue
        x = min(pr, key=lambda r: r.d)
        # tốc độ robot tiến về vật cản tại điểm gần nhất: −nᵀ J_p q̇ (q̇ sai phân trung tâm trên dữ liệu khớp)
        h = 0.02
        qa = np.array([np.interp(t - h, J[:, 0], J[:, i + 1]) for i in range(7)])
        qb = np.array([np.interp(t + h, J[:, 0], J[:, i + 1]) for i in range(7)])
        qd = (qb - qa) / (2 * h)
        F = kin.fk_frames(q)
        v_app = float(-x.n @ (kin.jacobian(F, upto=x.k, point=x.p)[:3] @ qd))
        res.append((t, x.d, x.body, q, np.linalg.norm(O[k, 4:7]), v_app))
    if not res:
        print("không có mẫu chung")
        return
    i = int(np.argmin([r[1] for r in res]))
    d = np.array([r[1] for r in res])
    dt = np.diff([r[0] for r in res] + [res[-1][0]])
    tcp = np.array([kin.fk(r[3])[:3, 3] for r in res])
    v_tcp = np.r_[0.0, np.linalg.norm(np.diff(tcp, axis=0), axis=1) / np.maximum(np.diff([r[0] for r in res]), 1e-3)]
    near = d < 0.10
    out = {"d_min_mm": round(float(d[i]) * 1000, 1), "pair": res[i][2], "t_min_s": round(res[i][0] - res[0][0], 2),
           "below_10mm_s": round(float(np.sum(dt[d < 0.010])), 2), "below_20mm_s": round(float(np.sum(dt[d < 0.020])), 2),
           "collision": bool(d[i] <= 0.0), "v_tcp_near_max_mps": round(float(v_tcp[near].max()), 3) if near.any() else None,
           "v_obs_max_mps": round(float(max(r[4] for r in res)), 3), "n": len(res)}
    # Tiêu chí SSM (ISO 10218-2:2025): nếu có chạm, robot phải ĐỨNG YÊN hoặc đang LÙI lúc chạm (chạm do vật cản / người
    # đi vào robot đã dừng). v_robot_contact = tốc độ robot tiến về vật cản lớn nhất khi d < 5 mm.
    cont = [r[5] for r in res if r[1] < 0.005]
    out["v_robot_contact_mps"] = round(max(cont), 3) if cont else None
    out["ssm_ok"] = (not cont) or max(cont) <= 0.01
    print(json.dumps(out, ensure_ascii=False))
    if a.json:
        with open(a.json, "w", encoding="utf-8") as f:
            json.dump(out, f, ensure_ascii=False)


if __name__ == "__main__":
    main()
