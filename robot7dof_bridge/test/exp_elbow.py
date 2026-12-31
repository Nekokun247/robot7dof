"""Dáng tay ở chỗ gắp ảnh hưởng tới khả năng né ra sao (ROBOT7DOF_ELBOW, pick_access.elbow_fold). Vòng kín loop_sim, không cần ROS đang chạy.

    python3 test/exp_elbow.py --seed 401 -n 14 [--csv kq.csv]        đã dùng seed 401 - 404

Mỗi điểm gắp lấy nhiều nghiệm IK, chọn hai: "thuong" (điểm phạt của kin.solution_score nhỏ nhất, như mặc định) và "gap" (J3 lớn nhất). Từ mỗi tư thế, tay mang vật
sang chỗ thả (175, 25) trong khi một vật đi vào:
    sau    nhắm khuỷu, tới mặt tay sau 1.2 s, dừng ở chỗ lún 40 mm vào tay nếu tay đứng im: đâm sâu NHƯ NHAU vào mọi tư thế
    duong  đường cố định trong không gian, từ mép bàn vào tới trục đế - chỗ gắp, cách trục đế 18 / 26 / 34 / 42 cm, không phụ thuộc tư thế
Chỉ dùng "sau" thì dáng gập trông như không có nhược điểm; chỉ dùng "duong" thì ngược lại."""
import argparse
import csv
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import loop_sim as L                                                     # noqa: E402
import loop_suite as S                                                   # noqa: E402

from robot7dof_bridge import kin                                         # noqa: E402

Q_START = np.radians([-1.4, 0.8, 1.7, -0.9, 0.0, 0.0, 0.3])              # tư thế trước bước gắp trong exp_dynamic.sh
RAD = (0.18, 0.26, 0.34, 0.42)


def postures(mk, x, y, yaw, m=6):
    """Tối đa m tư thế khác nhau với tới (x, y, 155), không sát giới hạn khớp hay kỳ dị."""
    mk.load([], True)
    G = [q for q in (mk.ik(x, y, 155.0, yaw=yaw + float(mk.rng.choice([0, 180])), tries=2) for _ in range(60)) if q is not None and kin.solution_score(q, q)[0] == 0]
    G.sort(key=lambda q: q[2])
    if len(G) < 3:
        return []
    P = [G[0]]
    while len(P) < m:
        d = [min(np.linalg.norm((q - p)[:4]) for p in P) for q in G]
        if max(d) < math.radians(6):
            break
        P.append(G[int(np.argmax(d))])
    return P


def fixed_lines(x, y, h, v, t0):
    g = np.array([x, y]) / 1000 - S.BASE
    rg, out = np.linalg.norm(g), []
    for rr in RAD:
        c = S.BASE + g / rg * rr
        if rr > rg + 0.03 or abs(c[0] - 0.59) < 0.08:
            continue
        for side, y0 in ((1, 0.52), (-1, -0.02)):
            D = abs(c[1] - y0)
            if D < 0.12 or np.min(np.linalg.norm(np.linspace((c[0], y0), c, 40) - S.BASE, axis=1)) < 0.15:
                continue
            out.append((f"duong{100 * rr:.0f}", side, v, [(t0, c[0], y0), (t0 + D / v, *c), (t0 + D / v + 2, *c), (t0 + 2 * D / v + 2, c[0], y0)], (0.06, 0.06, h)))
    return out


def equal_depth(mk, q, t0):
    e, out = mk.at(q, 4), []
    H = min(e[2] + 0.05, 0.45)
    for s in (1, -1):                                                    # s = chiều đi theo y; phía vào = -s
        ys = [e[1] - s * k for k in np.arange(0.40, -0.10, -0.004)]
        D = [min((x.d for x in S.dyn_proximities(mk.sg, q, [S.DynObstacle("a", np.array([e[0], y, H / 2]), np.array([0.06, 0.06, H]), 0.0, np.zeros(3), 0.0, 0.0, False,
                                                                         "static")], 0.0, mk.T_bw, max_distance=0.6)), default=0.6) for y in ys]
        a = next((k for k, d in enumerate(D) if d <= 0.001), None)
        if a is None:
            continue
        b = next((k for k, d in enumerate(D) if d <= -0.04), min(a + 10, len(ys) - 1))
        b = min(b, a + 25)
        for v in (0.2, 0.3):
            y0, y1 = ys[a] - s * v * 1.2, ys[b]
            T = (y1 - y0) * s / v
            out.append(("sau", -s, v, [(t0, e[0], y0), (t0 + T, e[0], y1), (t0 + T + 2, e[0], y1), (t0 + 2 * T + 2, e[0], y0)], (0.06, 0.06, H)))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("-n", type=int, default=10)
    ap.add_argument("--csv", default="")
    a = ap.parse_args()
    env = L.setup()
    mk, rows, i = S.Maker(env[0], env[2], a.seed), [], 0
    R = mk.rng
    mk.load([], True)
    places = [q for q in (mk.ik(175, 25, 155.0, yaw=float(y), tries=6) for y in (0, 0, 0, 90, 90, 90, 180, -90)) if q is not None]
    while i < a.n:
        x, y, _ = mk.spot((280, 460))
        yaw = R.uniform(-90, 90)
        P = postures(mk, x, y, yaw) if math.hypot(x - 175, y - 25) >= 200 else []
        if len(P) < 4:
            continue
        t0, h = float(R.uniform(0.6, 0.9)), float(R.choice([0.2, 0.35]))
        for name, q in (("thuong", min(P, key=lambda q: kin.solution_score(q, Q_START)[1])), ("gap", max(P, key=lambda q: q[2]))):
            q1 = min(places, key=lambda b: kin.solution_score(b, q)[:2])
            for kind, side, v, way, size in equal_depth(mk, q, t0) + fixed_lines(x, y, h, 0.2, t0):
                m = L.Mover("a", size, way, t_on=t0, t_off=way[-1][0])
                m.kind, m.v = "stop", v
                mk.load([], True)
                near = mk.near_movers(q, [m], t0) < 0.08                 # hiện ra đã sát tay: không tính
                r = None if near else L.run(env, dict(q0=q, q1=q1, held=True, movers=[m], want="goal", world=dict(cam_hz=9.4 if i % 2 else 30.0)), seed=7)
                rows.append(dict(diem=i, dang=name, j3=round(math.degrees(q[2])), loai=kind, phia="phai" if side < 0 else "trai", v=v,
                                 d=None if near else round(1000 * r["d_dyn"][0], 1), xong=None if near else r["code"] == 1))
        i += 1
        print(i, "/", a.n, flush=True)
    M = {}
    for r in rows:
        M.setdefault((r["diem"], r["loai"], r["phia"], r["v"]), {})[r["dang"]] = r["d"]
    M = {k: v for k, v in M.items() if len(v) == 2 and None not in v.values()}
    for kind in ("sau", "duong"):
        for side in ("phai", "trai"):
            V = [v for k, v in M.items() if k[1].startswith(kind) and k[2] == side]
            print(f"{kind:6s} {side}: " + " | ".join(f"{n}: chạm {sum(v[n] <= 0 for v in V)}/{len(V)}, trung vị {np.median([v[n] for v in V]):.0f} mm" for n in ("thuong", "gap") if V))
    if a.csv:
        with open(a.csv, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, list(rows[0]))
            w.writeheader()
            w.writerows(rows)


if __name__ == "__main__":
    main()
