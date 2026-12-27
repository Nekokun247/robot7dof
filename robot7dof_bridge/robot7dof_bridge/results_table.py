#!/usr/bin/env python3
"""results_table - gộp các thư mục log của pick_loop thành một bảng kết quả (mỗi thư mục một dòng), dùng cho luận văn.

  ros2 run robot7dof_bridge results_table ~/ketqua_test/*            # bảng Markdown
  ros2 run robot7dof_bridge results_table ~/ketqua_test/* --csv bang.csv

Số đọc từ run_*.txt là khoảng cách tính trên mesh theo Planning Scene. Số "chạm" và "khe hở đo tay" là do người đứng cạnh nhập
(pick_loop --note). Hai loại số này không thay thế nhau: vật cản đặt lệch so với khai báo thì chỉ số đo tay là đúng.
Khoảng tin cậy của tỉ lệ thành công: Wilson 95 %."""
from __future__ import annotations

import argparse
import csv
import math
import re
import statistics as st
import sys
from pathlib import Path

HEAD = ["trường hợp", "lượt", "XONG", "XONG, 95 %", "chạm", "khe hở đo tay mm (nhỏ nhất)", "thân tay–vật cản mm (nhỏ nhất)",
        "số lần dừng", "dừng sau ms (lớn nhất)", "cách vật cản khi dừng mm (nhỏ nhất)", "chờ s (lớn nhất)", "thời gian s (tb ± đlc)",
        "số lần né trực tuyến", "phát hiện -> né ms (lớn nhất)", "vật cản động mm (nhỏ nhất, camera)"]


def wilson(k, n, z=1.96):
    """Khoảng tin cậy 95 % của tỉ lệ k/n."""
    if n == 0:
        return 0.0, 1.0
    p, d = k / n, 1 + z * z / n
    c, h = p + z * z / (2 * n), z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n))
    return max(0.0, (c - h) / d), min(1.0, (c + h) / d)


def parse(text):
    """Các số của một lượt chạy pick_place."""
    whole = next((s for s in text.splitlines() if s.startswith("cả quá trình")), "")
    body = re.search(r"thân tay cách vật cản ≥ (-?\d+) mm", whole)
    t = re.search(r"thời gian toàn bộ: ([\d.]+) s", text)
    stops = re.findall(r"^vật cản mới chắn đường lúc .*?: dừng sau (\d+) ms, cách vật cản (>? ?-?\d+) mm khi dừng", text, re.M)
    react = re.findall(r"tới lệnh né đầu tiên (\d+) ms", text)
    dyn = re.findall(r"^ *\[trực tuyến.*?d_động_min (-?[\d.]+) mm", text, re.M)
    waits = re.findall(r"cảnh (?:đã yên|vẫn đổi) sau ([\d.]+) s", text)
    return dict(done=bool(re.search(r"^XONG", text, re.M)), body=int(body[1]) if body else None, time=float(t[1]) if t else None,
                stop_ms=[int(a) for a, _ in stops], stop_mm=[int(b) for _, b in stops if not b.startswith(">")],
                wait=sum(map(float, waits)), react=[int(x) for x in react], dyn=[float(x) for x in dyn])


def folder_row(d: Path):
    """Một dòng của bảng, None khi thư mục không có lượt nào. Lượt bị STOP không nằm trong summary.csv nên không tính."""
    notes = {}
    sm = d / "summary.csv"
    if sm.exists():
        with open(sm, encoding="utf-8") as f:
            notes = {int(r["run"]): r for r in csv.DictReader(f)}
    runs = []
    for p in sorted(d.glob("run_*.txt")):
        k = int(p.stem.split("_")[1])
        if sm.exists() and k not in notes:
            continue
        r = parse(p.read_text(encoding="utf-8", errors="replace"))
        n = notes.get(k, {})
        r["done"] = r["done"] and n.get("ok", "1") == "1"
        r["touch"] = {"1": True, "0": False}.get(n.get("touch") or "")
        r["gap"] = float(n["gap_mm"]) if n.get("gap_mm") else None
        runs.append(r)
    if not runs:
        return None

    def low(key):
        v = [r[key] for r in runs if r[key] is not None]
        return f"{min(v):g}" if v else "–"
    n, ok = len(runs), sum(r["done"] for r in runs)
    lo, hi = wilson(ok, n)
    told = [r["touch"] for r in runs if r["touch"] is not None]
    ms = [x for r in runs for x in r["stop_ms"]]
    mm = [x for r in runs for x in r["stop_mm"]]
    rc, dy = [x for r in runs for x in r["react"]], [x for r in runs for x in r["dyn"]]
    tt = [r["time"] for r in runs if r["done"] and r["time"] is not None]
    return [d.name, str(n), f"{ok}/{n}", f"{100 * lo:.0f}–{100 * hi:.0f} %", f"{sum(told)}/{len(told)}" if told else "chưa ghi", low("gap"),
            low("body"), str(len(ms)), str(max(ms)) if ms else "–", str(min(mm)) if mm else ("> 60" if ms else "–"),
            f"{max(r['wait'] for r in runs):.0f}", (f"{st.mean(tt):.1f}" + (f" ± {st.stdev(tt):.1f}" if len(tt) > 1 else "")) if tt else "–",
            str(len(rc)), str(max(rc)) if rc else "–", f"{min(dy):.0f}" if dy else "–"]


def main(argv=None):
    ap = argparse.ArgumentParser(prog="results_table", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folders", nargs="+", type=Path)
    ap.add_argument("--csv", type=Path, default=None, help="ghi thêm ra tệp csv")
    a = ap.parse_args(argv)
    rows = [r for r in (folder_row(d.expanduser()) for d in a.folders if d.expanduser().is_dir()) if r]
    if not rows:
        print("không có thư mục nào chứa run_*.txt")
        return 1
    for line in (HEAD, ["---"] * len(HEAD), *rows):
        print("| " + " | ".join(line) + " |")
    if a.csv:
        with open(a.csv.expanduser(), "w", newline="", encoding="utf-8-sig") as f:
            csv.writer(f).writerows([HEAD, *rows])
        print(f"đã ghi {a.csv}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
