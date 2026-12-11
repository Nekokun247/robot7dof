"""Tổng hợp results.csv của test/run_repeat.sh: mỗi (kịch bản, phương pháp) một dòng.
  python3 test/summarize_repeat.py /tmp/repeat_scenes_xxxx/results.csv [--md]
Cột: số lần, tỉ lệ XONG, khoảng cách thân tay – vật cản (nhỏ nhất / trung bình / độ lệch chuẩn), khớp gần giới hạn
nhất (nhỏ nhất), thời gian trung bình; với vật cản bán tĩnh: số lần va chạm, thời gian dừng, khoảng cách sau khi
vật cản xuất hiện."""
import csv
import statistics as st
import sys
from collections import OrderedDict


def f(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return None


def agg(vals):
    v = [x for x in vals if x is not None]
    if not v:
        return "–"
    if len(v) == 1:
        return f"{v[0]:.0f}"
    return f"{min(v):.0f} / {st.mean(v):.1f} ± {st.stdev(v):.1f}"


def main(path, md=False):
    rows = list(csv.DictReader(open(path, encoding="utf-8")))
    groups = OrderedDict()
    for r in rows:
        groups.setdefault((r["kind"], r["case"], r["method"]), []).append(r)
    sep = " | "
    if any(k[0] == "scenes" for k in groups):
        head = ["kịch bản", "phương pháp", "n", "XONG", "thân tay–vật cản mm (min / tb ± đlc)", "khớp gần GH min °",
                "thời gian tb s"]
        print(("| " if md else "") + sep.join(head) + (" |" if md else ""))
        if md:
            print("|" + "---|" * len(head))
        for (kind, case, m), rs in groups.items():
            if kind != "scenes":
                continue
            ok = sum(r["result"] == "XONG" for r in rs)
            mg = [f(r["margin_deg"]) for r in rs if f(r["margin_deg"]) is not None]
            tt = [f(r["time_s"]) for r in rs if f(r["time_s"]) is not None]
            cells = [case, m, str(len(rs)), f"{ok}/{len(rs)}", agg([f(r["d_body_mm"]) for r in rs]),
                     f"{min(mg):.0f}" if mg else "–", f"{st.mean(tt):.0f}" if tt else "–"]
            print(("| " if md else "") + sep.join(cells) + (" |" if md else ""))
    if any(k[0] == "semi" for k in groups):
        print()
        head = ["trường hợp", "phương pháp", "n", "XONG", "va chạm", "dừng sau ms (min / tb ± đlc)",
                "gần vật cản mới mm (min / tb ± đlc)", "lập lại tb"]
        print(("| " if md else "") + sep.join(head) + (" |" if md else ""))
        if md:
            print("|" + "---|" * len(head))
        for (kind, case, m), rs in groups.items():
            if kind != "semi":
                continue
            ok = sum(r["result"] == "XONG" for r in rs)
            coll = sum(r["collided"] == "1" for r in rs)
            rp = [f(r["replans"]) or 0.0 for r in rs]
            d_after = [f(r["d_after_mm"]) for r in rs]
            d_after = [None if d is not None and d < -900 else d for d in d_after]     # -1000 = va chạm
            cells = [case, m, str(len(rs)), f"{ok}/{len(rs)}", f"{coll}/{len(rs)}",
                     agg([f(r["stop_ms"]) for r in rs]), agg(d_after), f"{st.mean(rp):.1f}"]
            print(("| " if md else "") + sep.join(cells) + (" |" if md else ""))


if __name__ == "__main__":
    main(sys.argv[1], "--md" in sys.argv)
