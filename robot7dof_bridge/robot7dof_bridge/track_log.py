"""Sai số bám của từng quỹ đạo thật: báo cáo của MCU (TRAJ_REPORT, theo khớp) + sai số đầu công cụ tính trên máy tính (mm).

Mỗi quỹ đạo thêm một dòng JSON vào ~/robot7dof_logs/track.jsonl (đổi bằng biến môi trường ROBOT7DOF_LOG_DIR). Tổng hợp nhiều lượt:

  ros2 run robot7dof_bridge track_report              # mọi quỹ đạo trong file
  ros2 run robot7dof_bridge track_report --last 200   # 200 quỹ đạo gần nhất
  ros2 run robot7dof_bridge track_report --since 2026-12-23T10:00

Hai con số khác nghĩa:
  sai số thô     lệnh và vị trí thật ở CÙNG thời điểm: phần lớn là độ trễ, tỉ lệ với tốc độ.
  lệch đường     sau khi bù độ trễ chung tau: robot lệch khỏi đường đã kiểm va chạm bao xa. Đây là e_bám (e_track) của CBF."""
from __future__ import annotations

import argparse
import json
import math
import os
from datetime import datetime
from pathlib import Path

import numpy as np

E_TRACK_MM = 2.0             # giá trị đang dùng: d_s = 8 + 2 mm


def log_dir() -> Path:
    return Path(os.environ.get("ROBOT7DOF_LOG_DIR") or Path.home() / "robot7dof_logs")


def tool_error(ts, qs_deg, samples, lag_ms: float, max_n: int = 400):
    """Sai lệch vị trí đầu công cụ giữa đường ra lệnh và vị trí đọc về.
    ts, qs_deg: quỹ đạo đã gửi (s, N x 7 độ). samples: [(t_ms, q6°, t_cmd_ms, k)]: q6 đo ở t_ms; điểm k được gửi ở t_cmd_ms.
    J7 lấy theo lệnh ở cả hai phía: vị trí servo đọc về nhiễu ±1° và không đọc được lúc chạy.
    Trả về dict(max_mm, rms_mm, raw_max_mm, n) hoặc None nếu quá ít mẫu."""
    import kin
    if len(samples) < 10:
        return None
    ts, qs = np.asarray(ts, float), np.radians(np.asarray(qs_deg, float))
    step = max(1, math.ceil(len(samples) / max_n))
    comp, raw = [], []

    def at(t):
        return np.array([np.interp(t, ts, qs[:, j]) for j in range(7)])
    for t_ms, q6, t_cmd, k in samples[::step]:
        t = ts[min(k, len(ts) - 1)] + (t_ms - t_cmd) / 1000.0
        for lag, out in ((lag_ms / 1000.0, comp), (0.0, raw)):
            qc = at(t - lag)
            qm = np.r_[np.radians(q6), qc[6]]
            out.append(1000.0 * float(np.linalg.norm(kin.fk(qc)[:3, 3] - kin.fk(qm)[:3, 3])))
    return dict(max_mm=round(max(comp), 3), rms_mm=round(float(np.sqrt(np.mean(np.square(comp)))), 3),
                raw_max_mm=round(max(raw), 3), n=len(comp))


def describe(rep: dict, tool: dict | None = None) -> str:
    """Một dòng cho log của bridge."""
    j = max(range(6), key=lambda i: rep["joints"][i]["max_dev"])
    b = rep["joints"][j]
    s = (f"bám quỹ đạo: trễ {rep['lag_ms']} ms, " if rep["lag_ms"] is not None else "bám quỹ đạo: chuyển động nhỏ, ")
    s += f"lệch đường lớn nhất J{j + 1} {b['max_dev']:.2f}° (điểm {b['idx']})"
    if tool:
        s += f", đầu công cụ {tool['max_mm']:.1f} mm (chưa bù trễ {tool['raw_max_mm']:.1f} mm)"
    if rep["stall"]:
        s += "; DRIVER BÁO KẸT"
    if rep["silent"]:
        s += "; CÓ KHỚP IM LẶNG"
    return s


def append(rep: dict, tool: dict | None, kind: str, path: Path | None = None) -> Path:
    path = path or log_dir() / "track.jsonl"
    path.parent.mkdir(parents=True, exist_ok=True)
    row = dict(time=datetime.now().isoformat(timespec="seconds"), kind=kind, **rep)
    if tool:
        row["tool"] = tool
    with open(path, "a", encoding="utf-8") as f:
        f.write(json.dumps(row, ensure_ascii=False) + "\n")
    return path


def load(path: Path):
    rows = []
    for ln in path.read_text(encoding="utf-8").splitlines():
        try:
            rows.append(json.loads(ln))
        except ValueError:                       # dòng cuối bị cắt khi tắt máy đột ngột
            continue
    return rows


def summary(rows) -> str:
    done = [r for r in rows if r["done"] and r["lag_ms"] is not None]
    out = [f"{len(rows)} quỹ đạo, {len(done)} chạy hết và đủ lớn để đo"]
    n_st, n_si = sum(r["stall"] for r in rows), sum(r["silent"] for r in rows)
    out.append(f"driver báo kẹt: {n_st} quỹ đạo, khớp im lặng > 0.5 s: {n_si} quỹ đạo")
    if not done:
        return "\n".join(out)
    lag = np.array([r["lag_ms"] for r in done], float)
    out.append(f"độ trễ chung tau (ms): trung vị {np.median(lag):.0f}, 95 % dưới {np.percentile(lag, 95):.0f}, lớn nhất {lag.max():.0f}"
               + ("  (có lần chạm mép 150 ms!)" if any(r["lag_edge"] for r in done) else ""))
    out.append(" khớp | lệch đường (°): max | 95 % | rms | sai số thô max (°) | sai số cuối max (°) | trễ riêng (ms) | khoảng đọc max (ms)")
    for j in range(6):
        c = [r["joints"][j] for r in done]
        g = lambda k: np.array([x[k] for x in c], float)      # noqa: E731
        out.append(f"  J{j + 1}  | {g('max_dev').max():19.2f} | {np.percentile(g('max_dev'), 95):4.2f} | "
                   f"{np.sqrt(np.mean(g('rms_dev') ** 2)):.2f} | {g('max_raw').max():18.2f} | {np.abs(g('final_err')).max():19.2f} | "
                   f"{np.median(g('lag_ms')):14.0f} | {g('gap_ms').max():14.0f}")
    tool = np.array([r["tool"]["max_mm"] for r in done if r.get("tool")], float)
    if len(tool):
        m = tool.max()
        out.append(f"đầu công cụ, sau bù trễ ({len(tool)} quỹ đạo): max {m:.1f} mm, 95 % dưới {np.percentile(tool, 95):.1f} mm")
        out.append(f"-> e_bám đo được {m:.1f} mm, CBF đang dùng {E_TRACK_MM:.0f} mm: "
                   + ("ĐẠT" if m <= E_TRACK_MM else f"CHƯA ĐỦ, cần --e-track {math.ceil(m)}"))
        out.append("   (đo tại encoder motor: KHÔNG gồm độ rơ hộp số và độ võng tay)")
    t = lag.max() / 1000.0
    if t > 0:
        out.append(f"-> alpha <= 1/(e·tau) = {1 / (math.e * t):.1f} /s với tau lớn nhất (chưa gồm bộ đệm PC -> MCU)")
    return "\n".join(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("file", nargs="?", type=Path, default=None)
    ap.add_argument("--last", type=int, default=0, help="chỉ lấy N quỹ đạo gần nhất")
    ap.add_argument("--since", default="", help="chỉ lấy từ thời điểm này (YYYY-MM-DDTHH:MM)")
    ap.add_argument("--kind", choices=["traj", "online"], default="traj", help="quỹ đạo nạp trước (mặc định) hay phiên trực tuyến")
    a = ap.parse_args()
    path = a.file or log_dir() / "track.jsonl"
    if not path.exists():
        print(f"chưa có {path}: chạy vài quỹ đạo trên robot thật (firmware >= v0.30) trước")
        return 1
    rows = [r for r in load(path) if r.get("kind") == a.kind and r["time"] >= a.since]
    rows = rows[-a.last:] if a.last else rows
    if not rows:
        print("không có quỹ đạo nào khớp điều kiện")
        return 1
    print(f"{path}\n{rows[0]['time']} -> {rows[-1]['time']}")
    print(summary(rows))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
