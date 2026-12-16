"""Bảng tổng hợp các lần thử vật cản động (test/exp_dynamic.sh): python3 test/summarize_dynamic.py [/tmp/dynamic]

Mỗi dòng: ca, chế độ, tốc độ vật cản, kết quả chu trình, khoảng cách thật nhỏ nhất (mesh, không tính vật đang cầm),
có chạm không, tốc độ robot tiến về vật cản lúc chạm (tiêu chí SSM: ≤ 0.01 m/s), thời gian toàn bộ, số lần lập lại.
"""
import glob
import json
import os
import re
import sys


def main():
    d = sys.argv[1] if len(sys.argv) > 1 else "/tmp/dynamic"
    rows = []
    for j in sorted(glob.glob(os.path.join(d, "*.json"))):
        tag = os.path.basename(j)[:-5]
        m = re.match(r"(\w+?)_(online|offline)_([\d.]+)$", tag)
        if not m:
            continue
        r = json.load(open(j, encoding="utf-8"))
        log = open(os.path.join(d, tag + ".log"), encoding="utf-8").read()
        ok = "XONG" if "\nXONG" in log or log.startswith("XONG") else ("DỪNG" if "DỪNG" in log else "?")
        tt = re.search(r"thời gian toàn bộ: ([\d.]+) s", log)
        n_re = len(re.findall(r"lập lại đoạn đi xa|lập lại phần còn lại|lập lại đường", log))
        n_stop = len(re.findall(r"!! Planning Scene đổi", log))
        n_ho = len(re.findall(r">> vật cản động tới gần", log))        # chế độ lai: số lần chuyển sang trực tuyến
        rows.append((m.group(1), m.group(2), float(m.group(3)), ok, r["d_min_mm"], r["collision"],
                     r.get("v_robot_contact_mps"), r.get("ssm_ok"), float(tt.group(1)) if tt else None, n_re, n_stop, n_ho))
    rows.sort(key=lambda x: (x[0], x[2], x[1]))
    print("| Ca | Chế độ | v vật cản (m/s) | Chu trình | d_min thật (mm) | Chạm | v robot lúc chạm (m/s) | SSM đạt | "
          "Thời gian (s) | Lập lại | Dừng giám sát | Chuyển trực tuyến |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|")
    for c, mo, v, ok, dm, col, vc, sok, tt, nr, ns, nh in rows:
        print(f"| {c} | {mo} | {v:.1f} | {ok} | {dm:.1f} | {'có' if col else 'không'} | "
              f"{'-' if vc is None else f'{vc:.3f}'} | {'đạt' if sok else 'KHÔNG'} | {'-' if tt is None else f'{tt:.1f}'} "
              f"| {nr} | {ns} | {nh} |")


if __name__ == "__main__":
    main()
