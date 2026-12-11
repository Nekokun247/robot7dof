"""Vẽ quỹ đạo robot 7 bậc trong không gian (hệ world) từ các lần chạy pick_place đã ghi.
  python3 test/plot_traj.py /tmp/traj                      # kịch bản tĩnh (từ test/run_traj.sh)
  python3 test/plot_traj.py --semi /tmp/semistatic         # vật cản bán tĩnh (test/exp_semistatic.sh, REC=1)
Ra: config/scenes/traj/<tên>.png (3D + nhìn từ trên) và hình gộp traj_3d.png / traj_semi.png.
Mỗi hình: tay robot vẽ bằng đường nối gốc các khâu (FK) ở home, lúc tới chỗ gắp, lúc tới chỗ thả (và lúc dừng
nếu có vật cản mới); bóng mờ các tư thế trung gian; đường đi của đầu ngón (TCP) tô màu theo giai đoạn.
Cần matplotlib, numpy, pyyaml."""
import argparse
import glob
import math
import os
import re
import sys
import time

import numpy as np
import yaml
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from mpl_toolkits.mplot3d.art3d import Poly3DCollection  # noqa: E402
from matplotlib.patches import Polygon, Circle  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
from robot7dof_bridge import kin  # noqa: E402

BX, BY = 70.0, 250.0                       # đế robot trong hệ world (mm)
SCENES = os.path.join(HERE, "..", "config", "scenes")
C_OBS, C_OBS_E = "#3ec13e", "#1f7a1f"      # vật cản có sẵn
C_NEW, C_NEW_E = "#e8413c", "#9e1b17"      # vật cản mới xuất hiện (bán tĩnh)
C_OBJ, C_OBJ_E = "#2f6fde", "#1d4ea6"      # vật cần gắp
C_TO_PICK, C_TO_PLACE, C_BACK = "#7b3fbf", "#e07b1f", "#8a8a8a"
C_ARM = {"home": "#b0b0b0", "pick": "#7b3fbf", "place": "#e07b1f", "stop": "#e8413c"}


# ---------------------------------------------------------------- hình học
def rotm(rpy):
    r, p, y = [math.radians(v) for v in rpy]
    Rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    Ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    Rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def box_corners(o):
    sx, sy, sz = o["size"]
    c = np.array([[a * sx / 2, b * sy / 2, z * sz / 2] for a in (-1, 1) for b in (-1, 1) for z in (-1, 1)])
    return c @ rotm(o.get("rpy", [0, 0, o.get("yaw", 0)])).T + np.array(o["position"], float)


def faces(o, n=24):
    if o["type"] == "cylinder":
        h, r = o["size"]
        x, y, z = o["position"]
        t = np.linspace(0, 2 * np.pi, n + 1)
        lo = [(x + r * np.cos(a), y + r * np.sin(a), z - h / 2) for a in t]
        hi = [(x + r * np.cos(a), y + r * np.sin(a), z + h / 2) for a in t]
        return [lo, hi] + [[lo[i], lo[i + 1], hi[i + 1], hi[i]] for i in range(n)]
    c = box_corners(o)
    idx = [(0, 1, 3, 2), (4, 5, 7, 6), (0, 1, 5, 4), (2, 3, 7, 6), (0, 2, 6, 4), (1, 3, 7, 5)]
    return [[c[i] for i in f] for f in idx]


def footprint(ax2, o, fc, ec, alpha=1.0, z=2):
    if o["type"] == "cylinder":
        ax2.add_patch(Circle(o["position"][:2], o["size"][1], fc=fc, ec=ec, alpha=alpha, zorder=z))
        return
    from scipy.spatial import ConvexHull
    c = box_corners(o)[:, :2]
    h = ConvexHull(c)
    ax2.add_patch(Polygon(c[h.vertices], fc=fc, ec=ec, alpha=alpha, zorder=z))


def arm_points(q):
    return np.array([f[:3, 3] * 1000 for f in kin.fk_frames(np.asarray(q))]) + np.array([BX, BY, 0])


# ---------------------------------------------------------------- đọc dữ liệu
STEP = re.compile(r"^\[(\d+)\] (.*?)\s+\(t = ([\d.]+) s, (\d\d):(\d\d):(\d\d)\.(\d{3})\)")
HMS = re.compile(r"(\d\d):(\d\d):(\d\d)\.(\d{3})")


def to_epoch(h, m, s, ms, ref):
    """Giờ HH:MM:SS.mmm (giờ máy) -> epoch, lấy ngày của mốc ref (epoch)."""
    lt = time.localtime(ref)
    e = time.mktime((lt.tm_year, lt.tm_mon, lt.tm_mday, int(h), int(m), int(s), 0, 0, -1)) + int(ms) / 1000
    if e < ref - 43200:
        e += 86400
    elif e > ref + 43200:
        e -= 86400
    return e


def load_run(log, csv):
    T = np.loadtxt(csv, delimiter=",", skiprows=1, ndmin=2)
    t, Q = T[:, 0], T[:, 1:8]
    ref = t[0]
    steps = []
    text = open(log, encoding="utf-8").read()
    for line in text.splitlines():
        m = STEP.match(line)
        if m:
            steps.append((int(m.group(1)), m.group(2), to_epoch(*m.group(4, 5, 6, 7), ref)))
    r = dict(t=t, Q=Q, steps=steps, text=text)
    r["t0"] = steps[0][2] if steps else t[0]

    def first(word):
        return next((s[2] for s in steps if s[1].startswith(word)), None)
    r["t_pick"] = first("gắn")            # đã tới điểm kẹp (xong bước tiến thẳng vào vật)
    r["t_place"] = first("nhả")           # đã hạ vật tới chỗ thả
    r["t_home"] = first("về home")
    r["done"] = bool(re.search(r"^XONG", text, re.M))
    m = re.search(r"thời gian toàn bộ: ([\d.]+) s", text)
    r["t_total"] = float(m.group(1)) if m else None
    m = re.search(r"^cả quá trình.*?thân tay cách vật cản ≥ (\d+) mm", text, re.M)
    r["dmin"] = int(m.group(1)) if m else None
    m = re.search(r"DỪNG (\d+) ms sau khi cảnh đổi", text)
    r["stop_ms"] = int(m.group(1)) if m else None
    r["pre"] = "không chạy, lập lại" in text     # phát hiện trước khi chạy đoạn kế tiếp (không cần dừng)
    m = re.search(r"^DỪNG: (.*)$", text, re.M)
    r["fail"] = m.group(1) if m else None
    return r


def q_at(r, te):
    i = int(np.clip(np.searchsorted(r["t"], te), 0, len(r["t"]) - 1))
    return r["Q"][i]


# ---------------------------------------------------------------- vẽ
def setup3d(ax, title, zmax=400):
    ax.add_collection3d(Poly3DCollection([[(0, 0, 0), (600, 0, 0), (600, 500, 0), (0, 500, 0)]],
                                         facecolor="#3a3a3a", alpha=0.18, edgecolor="#c98a3c"))
    ax.set_xlim(0, 600)
    ax.set_ylim(0, 500)
    ax.set_zlim(0, zmax)
    ax.set_box_aspect((600, 500, zmax))
    ax.view_init(elev=28, azim=-125)
    ax.set_title(title, fontsize=9)
    ax.tick_params(labelsize=6)


def draw_scene3d(ax, d, new=None):
    for o in d.get("obstacles", []):
        ax.add_collection3d(Poly3DCollection(faces(o), facecolor=C_OBS, edgecolor=C_OBS_E, lw=0.3, alpha=0.45))
    if new is not None:
        ax.add_collection3d(Poly3DCollection(faces(new), facecolor=C_NEW, edgecolor=C_NEW_E, lw=0.4, alpha=0.6))
    for o in d.get("objects", []):
        ax.add_collection3d(Poly3DCollection(faces(o), facecolor=C_OBJ, edgecolor=C_OBJ_E, lw=0.3, alpha=0.9))


def placed_object(d, r):
    """Vật ở chỗ thả (chỉ vẽ khi robot đã thả xong)."""
    if not d.get("objects") or not d.get("places") or r["t_place"] is None:
        return None
    o = dict(d["objects"][0])
    x, y, yw = list(d["places"].values())[0]
    hz = o["size"][2] if o["type"] == "box" else o["size"][0]
    o["position"] = [x, y, hz / 2]
    return o


def phases(r):
    t, end = r["t"], r["t"][-1]
    a = r["t_pick"] or end
    b = r["t_place"] or end
    return [(t >= r["t0"] - 1) & (t <= a), (t >= a) & (t <= b), t >= b]


def draw_run3d(ax, d, r, new=None, t_new=None, ghosts=True):
    draw_scene3d(ax, d, new)
    po = placed_object(d, r)
    if po is not None:
        ax.add_collection3d(Poly3DCollection(faces(po), facecolor=C_OBJ, edgecolor=C_OBJ_E, lw=0.3, alpha=0.3))
    P = np.array([arm_points(q)[-1] for q in r["Q"]])
    for msk, c, ls in zip(phases(r), (C_TO_PICK, C_TO_PLACE, C_BACK), ("-", "-", "--")):
        if msk.sum() > 1:
            ax.plot(P[msk, 0], P[msk, 1], P[msk, 2], color=c, lw=1.8, ls=ls)
    if ghosts:                                  # tư thế trung gian (thấy được dáng 7 bậc thay đổi)
        for msk, c in zip(phases(r)[:2], (C_TO_PICK, C_TO_PLACE)):
            idx = np.flatnonzero(msk)
            moving = [i for i in idx if i > 0 and np.abs(r["Q"][i] - r["Q"][i - 1]).max() > 1e-4]
            for i in moving[:: max(1, len(moving) // 6)][1:]:
                A = arm_points(r["Q"][i])
                ax.plot(A[:, 0], A[:, 1], A[:, 2], color=c, lw=1.0, alpha=0.15)
    keys = [("home", r["t0"]), ("pick", r["t_pick"]), ("place", r["t_place"])]
    if t_new is not None and r["stop_ms"] is not None:
        keys.append(("stop", t_new + r["stop_ms"] / 1000))
    for k, te in keys:
        if te is None:
            continue
        A = arm_points(q_at(r, te))
        ax.plot(A[:, 0], A[:, 1], A[:, 2], color=C_ARM[k], lw=2.6 if k != "home" else 2.0, marker="o", ms=2.2)
    if t_new is not None:
        p = arm_points(q_at(r, t_new))[-1]
        ax.scatter([p[0]], [p[1]], [p[2]], s=60, facecolor="none", edgecolor=C_NEW, lw=1.6, depthshade=False)
    for k, (x, y, yw) in d.get("places", {}).items():
        ax.scatter([x], [y], [0], marker="x", s=40, color="#d1495b")
    return P


def draw_top(ax2, d, r, P, new=None, t_new=None):
    ax2.add_patch(Polygon([(0, 0), (600, 0), (600, 500), (0, 500)], fc="none", ec="#c98a3c", lw=1.2, ls="--"))
    ax2.add_patch(Circle((BX, BY), 45, fc="#d9d6cf", ec="#8a877f", zorder=1))
    for o in d.get("obstacles", []):
        footprint(ax2, o, C_OBS, C_OBS_E, 0.5)
    if new is not None:
        footprint(ax2, new, C_NEW, C_NEW_E, 0.6)
    for o in d.get("objects", []):
        footprint(ax2, o, C_OBJ, C_OBJ_E, 0.9, 3)
    po = placed_object(d, r)
    if po is not None:
        footprint(ax2, po, C_OBJ, C_OBJ_E, 0.3, 3)
    for msk, c, ls in zip(phases(r), (C_TO_PICK, C_TO_PLACE, C_BACK), ("-", "-", "--")):
        if msk.sum() > 1:
            ax2.plot(P[msk, 0], P[msk, 1], color=c, lw=1.6, ls=ls, zorder=4)
    for k, (x, y, yw) in d.get("places", {}).items():
        ax2.plot(x, y, marker="x", ms=8, mew=2, color="#d1495b", zorder=5)
    if t_new is not None:
        p = arm_points(q_at(r, t_new))[-1]
        ax2.plot(p[0], p[1], "o", ms=9, mfc="none", mec=C_NEW, mew=1.6, zorder=6)
    ax2.set_xlim(-20, 620)
    ax2.set_ylim(-20, 520)
    ax2.set_aspect("equal")
    ax2.grid(color="#eee", lw=0.6)
    ax2.tick_params(labelsize=7)
    ax2.set_title("nhìn từ trên xuống (x, y mm)", fontsize=9)


def zlim(r):
    z = max(arm_points(q)[:, 2].max() for q in r["Q"][:: max(1, len(r["Q"]) // 300)])
    return 400 if z < 380 else 100 * math.ceil((z + 30) / 100)


def rel(r, te):
    return None if te is None else te - r["t0"]


def summary(r, t_new=None, step_new=None):
    f = lambda v: "—" if v is None else f"{v:.1f} s"  # noqa: E731
    s = [f"tới chỗ gắp: {f(rel(r, r['t_pick']))}", f"tới chỗ thả: {f(rel(r, r['t_place']))}",
         f"tổng: {f(r['t_total'])}"]
    if r["dmin"] is not None:
        s.append(f"thân tay cách vật cản ≥ {r['dmin']} mm")
    lines = ["   ·   ".join(s)]
    if t_new is not None:
        x = f"vật cản mới xuất hiện: {f(rel(r, t_new))}" + (f" (trong bước [{step_new}])" if step_new else "")
        if r.get("d_new") is not None:
            x += f"   ·   cách vật cản mới ≥ {r['d_new']} mm"
        if r["stop_ms"] is not None:
            x += f"   ·   robot dừng sau {r['stop_ms']} ms"
        elif r["pre"]:
            x += "   ·   phát hiện trước khi chạy đoạn kế tiếp, không cần dừng"
        x += "   ·   " + ("XONG (đã lập lại đường)" if r["done"] else "DỪNG an toàn")
        lines.append(x)
    elif not r["done"]:
        lines.append("DỪNG: " + (r["fail"] or "")[:90])
    return lines


LEGEND = [Line2D([], [], color=C_TO_PICK, lw=2, label="TCP: tới chỗ gắp"),
          Line2D([], [], color=C_TO_PLACE, lw=2, label="TCP: mang vật tới chỗ thả"),
          Line2D([], [], color=C_BACK, lw=2, ls="--", label="TCP: rút lên, về home"),
          Line2D([], [], color=C_ARM["home"], lw=2, marker="o", ms=3, label="tay ở home"),
          Line2D([], [], color=C_ARM["pick"], lw=2.6, marker="o", ms=3, label="tay lúc kẹp vật"),
          Line2D([], [], color=C_ARM["place"], lw=2.6, marker="o", ms=3, label="tay lúc tới chỗ thả")]
LEGEND_SEMI = [Line2D([], [], color=C_ARM["stop"], lw=2.6, marker="o", ms=3, label="tay lúc dừng"),
               Line2D([], [], ls="", marker="o", mfc="none", mec=C_NEW, mew=1.6, ms=8,
                      label="TCP lúc vật cản mới xuất hiện"),
               Line2D([], [], ls="", marker="s", color=C_NEW, alpha=0.6, ms=8, label="vật cản mới")]


def single(name, d, r, out, new=None, t_new=None, step_new=None):
    fig = plt.figure(figsize=(12, 6.4), dpi=140)
    gs = fig.add_gridspec(1, 2, width_ratios=[1.35, 1])
    ax = fig.add_subplot(gs[0], projection="3d")
    setup3d(ax, "không gian 3D (mm, hệ world)", zlim(r))
    P = draw_run3d(ax, d, r, new, t_new)
    ax2 = fig.add_subplot(gs[1])
    draw_top(ax2, d, r, P, new, t_new)
    fig.suptitle(name, fontsize=12, fontweight="bold")
    fig.text(0.5, 0.115, "\n".join(summary(r, t_new, step_new)), ha="center", va="bottom", fontsize=10,
             color="#222")
    fig.legend(handles=LEGEND + (LEGEND_SEMI if new is not None else []), loc="lower center", ncol=5,
               fontsize=8, frameon=False, bbox_to_anchor=(0.5, 0.0))
    plt.tight_layout(rect=(0, 0.17, 1, 0.95))
    fig.savefig(out)
    plt.close(fig)


def grid(items, out, note):
    n = len(items)
    nc = min(4, n)
    nr = (n + nc - 1) // nc
    fig = plt.figure(figsize=(3.6 * nc, 3.9 * nr + 0.9), dpi=140)
    for i, (name, d, r, new, t_new, step_new) in enumerate(items):
        ax = fig.add_subplot(nr, nc, i + 1, projection="3d")
        f = lambda v: "—" if v is None else f"{v:.0f}"  # noqa: E731
        sub = f"gắp {f(rel(r, r['t_pick']))} s · thả {f(rel(r, r['t_place']))} s"
        if t_new is not None:
            sub = f"vật cản mới {f(rel(r, t_new))} s · " + sub
        setup3d(ax, f"{name}\n{sub}", zlim(r))
        draw_run3d(ax, d, r, new, t_new, ghosts=False)
    fig.legend(handles=LEGEND + (LEGEND_SEMI if items[0][3] is not None else []), loc="lower center", ncol=5,
               fontsize=8, frameon=False, bbox_to_anchor=(0.5, 0.03))
    fig.text(0.5, 0.008, note, ha="center", fontsize=8.5, color="#444")
    plt.tight_layout(rect=(0, 0.08, 1, 1))
    fig.savefig(out)
    plt.close(fig)


def parse_add(path):
    v = open(path).read().split()
    kind, vals = v[0], [float(x) for x in v[1:]]
    if kind == "box":
        return dict(type="box", size=vals[:3], position=vals[3:6], yaw=vals[6] if len(vals) > 6 else 0)
    return dict(type="cylinder", size=vals[:2], position=vals[2:5])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dir", nargs="?", default="/tmp/traj")
    ap.add_argument("--semi", default=None, help="thư mục kết quả exp_semistatic.sh (REC=1)")
    ap.add_argument("--out", default=os.path.join(SCENES, "traj"))
    ap.add_argument("--scene", default=None, help="tên kịch bản dùng cho mọi file csv (khi tên file không phải tên kịch bản)")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    note = ("t = 0 lúc pick_place bắt đầu (gồm cả thời gian lập kế hoạch trên máy mô phỏng). "
            "Xanh lá: vật cản. Xanh dương: vật (mờ: vật đã thả). ✕: chỗ thả.")
    if a.semi:
        items = []
        for case in ("approach", "carry", "lower", "elbow"):
            log = os.path.join(a.semi, f"{case}_cbf.log")
            csv = os.path.join(a.semi, f"{case}_cbf.csv")
            if not (os.path.exists(log) and os.path.exists(csv)):
                continue
            d = yaml.safe_load(open(os.path.join(SCENES, "D01_ban_tinh.yaml")))
            r = load_run(log, csv)
            new = parse_add(os.path.join(a.semi, f"{case}_cbf_add.txt"))
            m = HMS.search(re.search(r"đã thêm intruder lúc .*", open(os.path.join(a.semi, f"{case}_cbf_inject.log"),
                                                                       encoding="utf-8").read()).group(0))
            t_new = to_epoch(*m.groups(), r["t"][0])
            mi = re.search(r"gần intruder nhất (\d+) mm", open(os.path.join(a.semi, f"{case}_cbf_inject.log"),
                                                                encoding="utf-8").read())
            r["d_new"] = int(mi.group(1)) if mi else None
            step_new = max((s[0] for s in r["steps"] if s[2] <= t_new), default=None)
            name = f"D01 bán tĩnh: {case}"
            single(name, d, r, os.path.join(a.out, f"semi_{case}.png"), new, t_new, step_new)
            items.append((name, d, r, new, t_new, step_new))
            print(name, " | ".join(summary(r, t_new, step_new)))
        if items:
            grid(items, os.path.join(a.out, "traj_semi.png"), note + " Đỏ: vật cản xuất hiện khi robot đang chạy.")
        return
    items = []
    for csv in sorted(glob.glob(os.path.join(a.dir, "*.csv")), key=lambda p: (os.path.basename(p)[0] != "S", p)):
        name = os.path.basename(csv)[:-4]
        log = csv[:-4] + ".log"
        yml = os.path.join(SCENES, (a.scene or name) + ".yaml")
        if not (os.path.exists(log) and os.path.exists(yml)):
            continue
        d = yaml.safe_load(open(yml))
        r = load_run(log, csv)
        single(name, d, r, os.path.join(a.out, f"{name}.png"))
        items.append((name, d, r, None, None, None))
        print(name, " | ".join(summary(r)))
    if items:
        grid(items, os.path.join(a.out, "traj_3d.png"), note)


if __name__ == "__main__":
    main()
