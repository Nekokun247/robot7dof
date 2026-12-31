"""Vùng chuyển tiếp giữa đạt và hỏng của vòng kín (loop_sim): giữ mọi thứ khác, chỉ đổi một đại lượng. Không cần ROS đang chạy.

    python3 test/loop_edges.py dang_chay --seed 6 -n 24     vật đứng cạnh đường bỗng lao vào lúc tay đi qua; đổi TTC (giây tới lúc chạm nếu tay đứng yên)
    python3 test/loop_edges.py dung_yen  --seed 6 -n 30     tay đang đứng (máy tính tìm tư thế gắp), vật hiện ra khi còn TTC giây tới lúc chạm
    python3 test/loop_edges.py sai_so    --seed 6 -n 20     cùng bộ ca, tăng dần độ lệch vị trí camera đo (0 - 30 mm)
    python3 test/loop_edges.py luc_dat                      hộp vào Planning Scene quanh lúc bắt đầu chạy, bước 5 ms (tất định, không có hạt giống)
    python3 test/loop_edges.py tre_tin   --seed 1 -n 8      cùng bộ ca, tăng độ trễ đường tin máy tính - bridge (4 - 45 ms mỗi chiều); đếm điểm xuống MCU vượt trần

In mỗi mức một dòng: số ca chạm / tổng và khoảng cách thật. --csv: từng ca."""
import argparse
import copy
import csv
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import dyn_bench as db                                                   # noqa: E402
import loop_sim as L                                                     # noqa: E402
import loop_suite as S                                                   # noqa: E402
from moveit_msgs.msg import MoveItErrorCodes                             # noqa: E402

from robot7dof_bridge import kin                                         # noqa: E402

MOVING = ((0.3, 0.45), (0.45, 0.6), (0.6, 0.75), (0.75, 0.9), (0.9, 1.1), (1.1, 1.4))
STANDING = ((0.6, 0.8), (0.8, 1.0), (1.0, 1.3), (1.3, 1.7), (1.7, 2.3))
BIAS = (0.0, 0.005, 0.010, 0.015, 0.020, 0.030)


def row(level, i, c, r):
    m = c["movers"][0]
    return dict(level=level, case=i, v=getattr(m, "v", 0.0), hz=c["world"].get("cam_hz"), kind="hộp đặt thêm" if m.oid == "hop" else "vật động", hit=r["hit"] is not None,
                into=bool(r["hit"] and r["hit"][2] > 0.01), d=round(1000 * r["d_dyn"][0], 1), pair=r["d_dyn"][1], react=max(r["react"], default=""), a_max=round(r["a_max"]),
                ok=not S.judge(c, r))


def show(name, R):
    if not R:
        return
    d = [x["d"] for x in R]
    by = lambda k, v: f"{sum(x['hit'] for x in R if x[k] == v)}/{sum(x[k] == v for x in R)}"                                     # noqa: E731
    print(f"{name}: chạm {sum(x['hit'] for x in R)}/{len(R)} (đang tiến về vật {sum(x['into'] for x in R)}), d p10/trung vị {np.percentile(d, 10):.0f}/{np.median(d):.0f} mm | "
          + " ".join(f"{v} m/s: {by('v', v)}" for v in sorted({x['v'] for x in R}) if v) + " | " + " ".join(f"{h:g} Hz: {by('hz', h)}" for h in sorted({x["hz"] for x in R})), flush=True)


def ttc(env, a, levels, group, attr, base):
    out = []
    for k, lv in enumerate(levels):
        mk = S.Maker(env[0], env[2], a.seed * 1000 + base + k)
        setattr(mk, attr, lv)
        R = []
        for i in range(a.n):
            c = mk.case(group)
            R.append(row(f"{lv[0]}-{lv[1]}", i, c, L.run(env, c, seed=100 * a.seed + i)))
        show(f"TTC {lv[0]:.2f}-{lv[1]:.2f} s", R)
        out += R
    return out


def bias(env, a):
    mk, out = S.Maker(env[0], env[2], a.seed * 1000 + 900), []
    C = {"hop": [], "a": []}                                             # mỗi loại n ca
    while min(map(len, C.values())) < a.n:
        c = mk.case("sai_so")
        C[c["movers"][0].oid] += [c] if len(C[c["movers"][0].oid]) < a.n else []
    C = C["hop"] + C["a"]
    for e in BIAS:
        R = []
        for i, c in enumerate(C):
            c = copy.deepcopy(c)
            b = np.array(c["world"]["bias"])
            c["world"].update(bias=tuple(b / np.linalg.norm(b) * e), shrink=0.0)
            R.append(row(1000 * e, i, c, L.run(env, c, seed=100 * a.seed + i)))
        for kd in ("hộp đặt thêm", "vật động"):
            show(f"lệch {1000 * e:2.0f} mm, {kd}", [x for x in R if x["kind"] == kd])
        out += R
    return out


def placing(env, _a):
    q0, q1, out = db.Q_A, db.Q_B, []
    p = (np.linalg.inv(env[2]) @ kin.fk_frames(q0 + 0.75 * (q1 - q0))[8])[:3, 3]
    line = q0 + np.linspace(0, 1, 40)[:, None] * (q1 - q0)
    for ms in (0.012, 0.05):
        bad, n = [], 0
        for t_on in np.arange(-0.20, 0.12, 0.005):
            for ph in (0.0, 0.035, 0.07):
                box = L.Mover("hop", (0.05, 0.05, p[2] + 0.03), [(0.0, p[0], p[1])], t_on=0.5 + t_on + ph)
                c = dict(q0=q0, q1=q1, line=line, speed=0.3, lead_in=0.5 + ph, tail=0.2, movers=[box], world=dict(cam_hz=200.0, ms_scene=ms), want="stop")
                r = L.run(env, c, seed=3)
                n += 1
                out.append(dict(row(f"{1000 * ms:.0f} ms", n, c, r), ok=r["code"] != MoveItErrorCodes.SUCCESS and r["hit"] is None, t_on=round(t_on, 3), phase=ph))
                bad += [] if out[-1]["ok"] else [f"{1000 * t_on:+.0f}"]
        print(f"MoveIt trả lời {1000 * ms:.0f} ms: robot KHÔNG dừng {len(bad)}/{n}" + (f" (hộp đặt lúc {', '.join(bad[:14])} ms so với lúc gọi chạy)" if bad else ""), flush=True)
    return out


def link(env, a):
    """Điểm xuống MCU khi đường tin chậm: vượt trần vận tốc của bộ điều khiển, hoặc gia tốc trên 180 °/s² (driver làm được 120)."""
    from robot7dof_bridge.servo_guard import ServoGuard
    old, V, out, lim = ServoGuard.filter, [], [], 0.8 * L.VMAX

    def filt(self, *x, **k):
        q0, v0 = self.q, self.qd.copy()
        r = old(self, *x, **k)
        if q0 is not None:
            V.append((np.max(np.abs(self.qd[:6]) / lim[:6]) > 1.05, np.degrees(np.max(np.abs(self.qd - v0)[:6])) / 0.01 > 180.0, bool(r[1]["override"])))
        return r
    ServoGuard.filter = filt
    try:
        for ms in (4, 15, 30, 45):
            R = []
            for g in ("lao_vao", "hai_ben", "doi_y", "dong"):
                mk = S.Maker(env[0], env[2], a.seed * 1000 + S.GROUPS.index(g))
                for i in range(a.n):
                    c = mk.case(g)
                    c["world"]["wire"] = ms / 1000.0
                    V.clear()
                    r = L.run(env, c, seed=100 * a.seed + i)
                    n = np.sum(V, axis=0) if V else np.zeros(3)
                    R.append(dict(row(ms, f"{g}:{i}", c, r), d_stat=round(1000 * r["d_stat"][0], 1), vuot_tran=int(n[0]), tren_180=int(n[1]), ghi_de=int(n[2])))
            show(f"trễ {ms:2d} ms", R)
            print(f"            điểm vượt trần {sum(x['vuot_tran'] for x in R)}, trên 180 °/s² {sum(x['tren_180'] for x in R)}, bị ghi đè {sum(x['ghi_de'] for x in R)}; "
                  f"chạm vật tĩnh / tự chạm {sum(x['d_stat'] <= 0 for x in R)}", flush=True)
            out += R
    finally:
        ServoGuard.filter = old
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=("dang_chay", "dung_yen", "sai_so", "luc_dat", "tre_tin"))
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("-n", type=int, default=20)
    ap.add_argument("--csv", default="")
    a = ap.parse_args()
    env = L.setup()
    out = {"dang_chay": lambda: ttc(env, a, MOVING, "tinh_dong", "ttc", 500), "dung_yen": lambda: ttc(env, a, STANDING, "tim_tu_the", "wait_ttc", 700),
           "sai_so": lambda: bias(env, a), "luc_dat": lambda: placing(env, a), "tre_tin": lambda: link(env, a)}[a.what]()
    if a.csv:
        with open(a.csv, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, list(out[0]))
            w.writeheader()
            w.writerows(out)


if __name__ == "__main__":
    main()
