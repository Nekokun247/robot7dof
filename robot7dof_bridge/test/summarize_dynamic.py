"""Bảng tổng hợp các lần thử vật cản động: python3 test/summarize_dynamic.py <thư mục>

Thư mục của run_dynamic.sh (<cách>_<lần>/<ca>_<chế độ>_<v>.json): mỗi dòng gộp các lần lặp của một (ca, tốc độ, cách).
Thư mục của exp_dynamic.sh (các file nằm ngay trong đó): mỗi dòng một lượt.
Khoảng cách đo trên mesh với vị trí thật của vật cản, không tính vật đang cầm. "Robot tự đâm": lúc chạm robot còn tiến về vật cản > 1 cm/s."""
import glob
import json
import os
import re
import sys
from collections import defaultdict


def read(j):
    r = json.load(open(j, encoding="utf-8"))
    log = open(j[:-5] + ".log", encoding="utf-8", errors="replace").read()
    tt = re.search(r"thời gian toàn bộ: ([\d.]+) s", log)
    react = [int(x) for x in re.findall(r"tới lệnh né đầu tiên (\d+) ms", log)]
    return dict(ok="\nXONG" in log, d=r["d_min_mm"], hit=r["collision"], own=bool(r["collision"]) and not r.get("ssm_ok", True),
                t=float(tt.group(1)) if tt else None, n_ho=len(react), react=react)


def main():
    d = sys.argv[1] if len(sys.argv) > 1 else "/tmp/run_dyn"
    G = defaultdict(list)
    for j in glob.glob(os.path.join(d, "*.json")) + glob.glob(os.path.join(d, "*", "*.json")):
        m = re.match(r"(\w+?)_(online|offline)_([\d.]+)$", os.path.basename(j)[:-5])
        if not m or not os.path.exists(j[:-5] + ".log"):
            continue
        sub = os.path.relpath(os.path.dirname(j), d)
        G[m.group(1), float(m.group(3)), m.group(2) if sub == "." else re.sub(r"_\d+$", "", sub)].append(read(j))
    print("| Ca | v m/s | Cách | Lượt | Xong | Chạm | Robot tự đâm | d_min mm (từng lượt) | Thời gian tb s | Phát hiện -> né ms |")
    print("|---|---|---|---|---|---|---|---|---|---|")
    for (c, v, how), R in sorted(G.items()):
        t = [r["t"] for r in R if r["ok"] and r["t"]]
        re_ms = [x for r in R for x in r["react"]]
        n = len(R)
        cells = [c, f"{v:.1f}", how, str(n), f"{sum(r['ok'] for r in R)}/{n}", f"{sum(r['hit'] for r in R)}/{n}", f"{sum(r['own'] for r in R)}/{n}",
                 ", ".join(f"{r['d']:.0f}" for r in R), f"{sum(t) / len(t):.0f}" if t else "–", f"{min(re_ms)}–{max(re_ms)}" if re_ms else "–"]
        print("| " + " | ".join(cells) + " |")


if __name__ == "__main__":
    main()
