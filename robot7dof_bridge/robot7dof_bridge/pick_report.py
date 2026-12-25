"""Bảng số liệu cuối chu trình của pick_place. Tách riêng ngày 25/12/2026."""
from __future__ import annotations

import json
import os

import numpy as np
from moveit_msgs.msg import MoveItErrorCodes

from robot7dof_bridge import kin
from robot7dof_bridge.pick_log import print  # noqa: A004


def print_statistics(mp, pp, a, exclude_ids, elapsed_s, picked_count):
    print(
        f"thời gian toàn bộ: {elapsed_s:.1f} s (đã gắp {picked_count} vật; "
        f"đi thẳng: {a.line}, đi xa: {a.glob}, null-space: {a.null})"
    )
    fn = mp.dist_fn(exclude=tuple(exclude_ids), max_distance=0.15)
    for name, rec in (("các đoạn đi thẳng", pp.line_rec), ("cả quá trình (gồm OMPL)", mp.rec)):
        if not rec:
            continue
        Q = np.asarray(rec[:: max(1, len(rec) // 300)])
        mm = np.array([kin.joint_margins_deg(q) for q in Q])
        pr = [fn(q) for q in Q]
        co = [x for x in (kin.min_obstacle(p) for p in pr) if x is not None]
        cs = [x for x in (kin.min_self(p) for p in pr) if x is not None]
        co = min(co, key=lambda x: x.d) if co else None
        cs = min(cs, key=lambda x: x.d) if cs else None
        print(
            f"{name}: J7 cách giới hạn ≥ {mm[:, 6].min():.0f}°, khớp gần giới hạn nhất ≥ {mm.min():.0f}°"
            + (f", thân tay cách vật cản ≥ {co.d * 1000:.0f} mm ({co.name})" if co else ", thân tay cách vật cản > 150 mm")
            + (f", hai khâu gần nhau nhất {cs.d * 1000:.0f} mm ({cs.name})" if cs else "")
            + f", khả năng thao tác ≥ {100 * min(kin.manip_rel(q) for q in Q):.0f} % so với home"
        )
    if mp.online is not None and not mp.online.runs:
        print("lai: không có vật cản động ở gần, mọi đoạn chạy quỹ đạo nạp trước")
    if mp.online is not None and mp.online.runs:
        R = mp.online.runs
        dd = [r["d_dyn_min_mm"] for r in R if r["d_dyn_min_mm"] is not None]
        print(f"trực tuyến: {len(R)} đoạn ({mp.online.n_handoff} lần chuyển từ quỹ đạo nạp trước), vật cản động gần nhất {min(dd) if dd else '-'} mm, "
              f"chờ {sum(r['t_wait'] for r in R):.1f} s, SSM giới hạn {sum(r['ssm_active'] for r in R)} chu kỳ, "
              f"giám sát ghi đè {sum(r['override'] for r in R)} lần, chu kỳ tính lớn nhất "
              f"{max(r['t_step_ms_max'] for r in R):.1f} ms")
        dump = os.environ.get("ROBOT7DOF_ONLINE_DUMP")
        if dump:
            with open(dump, "a", encoding="utf-8") as f:
                for r in R:
                    f.write(json.dumps(r, ensure_ascii=False) + "\n")
    for ev in mp.monitor_events:
        print(
            f"vật cản mới chắn đường lúc {ev['what']}: dừng sau {ev['t_check_ms']:.0f} ms, "
            + (f"cách vật cản {ev['d_stop_mm']:.0f} mm khi dừng" if ev["d_stop_mm"] is not None else "cách vật cản > 60 mm khi dừng")
        )
    if pp.glob_stats:
        ok = [x for x in pp.glob_stats if x.get("code") == MoveItErrorCodes.SUCCESS]
        cl = [x["clear_mm"] for x in ok if x.get("clear_mm") is not None]
        raw = [x["raw_clear_mm"] for x in ok if x.get("raw_clear_mm") is not None]
        print(
            f"các đoạn đi xa ({pp.glob}): {len(ok)}/{len(pp.glob_stats)} lần thành công"
            + (f", thân tay cách vật cản ≥ {min(cl):.0f} mm" if cl else "")
            + (f"; nếu chạy đường OMPL thô: ≥ {min(raw):.0f} mm" if raw else "")
            + (f"; {sum(1 for x in ok if x.get('fallback'))} lần phải chuyển sang cbf+plan" if any(x.get("fallback") for x in ok) else "")
        )
