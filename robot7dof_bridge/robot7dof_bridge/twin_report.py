#!/usr/bin/env python3
"""
twin_report - số liệu và đồ thị từ các phiên ghi của bản sao số.

  ros2 run robot7dof_bridge twin_report                    # bảng mọi phiên + summary.csv
  ros2 run robot7dof_bridge twin_report last               # phiên mới nhất: số liệu, track.csv, đồ thị
  ros2 run robot7dof_bridge twin_report 20261225_172000    # một phiên theo tên
  ros2 run robot7dof_bridge twin_report last --sim off     # phiên mới nhất chạy trên robot thật

Kết quả nằm trong thư mục của phiên (hoặc --out). Đồ thị cần python3-matplotlib; không có thì vẫn ra CSV.

Hai loại sai lệch, KHÔNG lẫn nhau khi báo cáo:
  cùng thời điểm   góc lệnh trừ góc đo tại cùng một lúc: chủ yếu là độ trễ của driver, tỉ lệ với tốc độ.
  sau bù trễ       đã trừ độ trễ chung: đầu công cụ lệch khỏi đường ra lệnh bao xa.
Góc đo lấy ở encoder động cơ nên KHÔNG gồm độ rơ hộp số và độ võng của tay."""
from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

import numpy as np

from robot7dof_bridge import twin_session as ts


def table(rows):
    out = [f"{'phiên':<17} {'robot':<6} {'kết quả':<8} {'dài s':>6} {'dự tính':>8} {'thực tế':>8} {'lệch khớp°':>11} {'TCP mm':>7} "
           f"{'trễ ms':>7} {'TCP bù trễ':>11} {'gần nhất mm':>12}  nhãn"]

    def f(v, n=1):
        return "--" if v is None or float(v) < 0 else f"{float(v):.{n}f}"
    for d in rows:
        out.append(f"{d['name']:<17} {'ảo' if d.get('sim') else 'thật':<6} {d.get('result', ''):<8} {f(d['dur']):>6} {f(d.get('est', -1)):>8} "
                   f"{f(d.get('act', -1)):>8} {f(d.get('err_max', -1), 2):>11} {f(d.get('tcp_max', -1)):>7} {f(d.get('lag_ms', -1), 0):>7} "
                   f"{f(d.get('path_max', -1)):>11} {f(d.get('d_min', -1)):>12}  {d.get('label', '')}")
    return "\n".join(out)


def track_csv(s, path):
    t, qc, qm, e = s.error()
    tcp = ts.tcp_error_mm(qc, qm)
    with open(path, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["t_s"] + [f"lenh_J{j}" for j in range(1, 8)] + [f"do_J{j}" for j in range(1, 8)] + [f"lech_J{j}" for j in range(1, 8)] + ["lech_TCP_mm"])
        for i in range(len(t)):
            w.writerow([f"{t[i]:.4f}", *(f"{v:.4f}" for v in np.degrees(np.r_[qc[i], qm[i], e[i]])), f"{tcp[i]:.3f}"])
    return len(t)


def plot(s, info, st, path):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return False
    t, qc, qm, e = s.error()
    gap = np.r_[False, np.diff(t) > 0.3] if len(t) else np.zeros(0, bool)

    def cut(y):                                                  # đứng yên giữa hai đoạn thì không có lệnh: ngắt nét, không nối thẳng qua
        y = np.array(y, float)
        y[gap] = np.nan
        return y
    fig, ax = plt.subplots(4, 1, figsize=(10, 11), sharex=True, constrained_layout=True)
    leg = dict(fontsize=8, loc="lower right", bbox_to_anchor=(1.0, 1.0), frameon=False, borderaxespad=0.1)     # ngoài khung, không che đường
    col = [plt.get_cmap("tab10")(j) for j in range(7)]
    for j in range(7):
        ax[0].plot(s.tm, np.degrees(s.qm[:, j]), color=col[j], lw=1.3, label=f"J{j + 1}")
        if len(t):
            ax[0].plot(t, cut(np.degrees(qc[:, j])), color="k", lw=0.7, ls="--")
    ax[0].set_ylabel("Góc khớp (°)")
    ax[0].set_title("nét liền: góc đo, nét đứt đen: góc lệnh", loc="left", fontsize=8)
    ax[0].legend(ncol=7, **leg)
    if len(t):
        for j in range(6):
            ax[1].plot(t, cut(np.degrees(e[:, j])), color=col[j], lw=0.9, label=f"J{j + 1}")
        ax[1].legend(ncol=6, **leg)
        ax[2].plot(t, cut(ts.tcp_error_mm(qc, qm)), color="tab:red", lw=1.0, label="cùng thời điểm")
        if st["lag_ms"] > 0:
            t2, c2, m2, _ = s.error(st["lag_ms"] / 1000.0)
            y = ts.tcp_error_mm(c2, m2)
            y[np.r_[False, np.diff(t2) > 0.3]] = np.nan
            ax[2].plot(t2, y, color="tab:blue", lw=1.0, label=f"sau bù trễ {st['lag_ms']:.0f} ms")
        ax[2].legend(ncol=2, **leg)
    ax[1].set_ylabel("Lệnh − đo (°)")
    ax[2].set_ylabel("Lệch đầu công cụ (mm)")
    if s.clear:
        c = np.array([(a, b) for a, b, _ in s.clear])
        ax[3].plot(c[:, 0], c[:, 1], ".-", ms=3, lw=0.8, color="tab:green")
    ax[3].set_ylabel("Khoảng cách tới\nvật cản (mm)")
    ax[3].set_xlabel("Thời gian (s)")
    for a in ax:
        a.grid(alpha=0.3)
    fig.suptitle(f"{info.get('label', '')} · {ts.label_time(info['start'])} · {'robot ảo' if info.get('sim') else 'robot thật'}")
    fig.savefig(path, dpi=160)
    plt.close(fig)
    return True


def refresh(root, d):
    """Phiên thiếu số liệu (tắt máy ngay sau khi ghi): tính bù."""
    if "err_max" in d:
        return d
    try:
        d.update(ts.stats_of(ts.Samples(ts.read_bag(root / d["name"] / "bag"))))
        ts.save_info(root / d["name"], {k: v for k, v in d.items() if k != "name"})
    except Exception as e:                                       # noqa: BLE001
        print(f"bỏ qua {d['name']}: {type(e).__name__}: {e}")
    return d


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("name", nargs="?", default="", help="tên phiên, hoặc 'last'; bỏ trống = bảng mọi phiên")
    ap.add_argument("--dir", type=Path, default=None, help="thư mục phiên (mặc định ~/robot7dof_logs/sessions)")
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument("--sim", choices=["on", "off"], default=None, help="on: chỉ robot ảo, off: chỉ robot thật")
    a = ap.parse_args(argv)
    root = a.dir or ts.sessions_dir()
    rows = [d for d in ts.load_sessions(root) if a.sim is None or bool(d.get("sim")) == (a.sim == "on")]
    if not rows:
        print(f"không có phiên nào trong {root}")
        return 1
    if not a.name:
        rows = [refresh(root, d) for d in rows]
        out = a.out or root
        out.mkdir(parents=True, exist_ok=True)
        print(table(rows))
        ts.write_table(rows, out / "summary.csv")
        print(f"\n-> {out / 'summary.csv'}")
        return 0
    d = rows[0] if a.name == "last" else next((x for x in rows if x["name"] == a.name), None)
    if d is None:
        print(f"không có phiên {a.name}")
        return 1
    out = a.out or root / d["name"]
    out.mkdir(parents=True, exist_ok=True)
    s = ts.Samples(ts.read_bag(root / d["name"] / "bag"))
    st = ts.stats_of(s)
    d.update(st)
    print(table([d]))
    if st["err_max"] >= 0:
        print(f"\ncùng thời điểm : lớn nhất {st['err_max']:.2f}° (J{st['err_joint']}), RMS {st['err_rms']:.2f}°; đầu công cụ {st['tcp_max']:.1f} mm, RMS {st['tcp_rms']:.1f} mm")
    if st["lag_ms"] >= 0:
        print(f"sau bù trễ {st['lag_ms']:.0f} ms: đầu công cụ {st['path_max']:.1f} mm, RMS {st['path_rms']:.1f} mm")
    if st["d_min"] >= 0:
        print(f"gần vật cản nhất: {st['d_min']:.0f} mm ({st['d_pair']})")
    print(f"-> {out / 'track.csv'} ({track_csv(s, out / 'track.csv')} điểm)")
    print(f"-> {out / 'plot.png'}" if plot(s, d, st, out / "plot.png") else "chưa có matplotlib nên không vẽ đồ thị (sudo apt install python3-matplotlib)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
