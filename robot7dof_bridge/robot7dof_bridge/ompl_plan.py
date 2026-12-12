"""Lập kế hoạch đoạn đi xa NGAY TRONG TIẾN TRÌNH bằng OMPL (gói Python `ompl`, pip install ompl), kiểm va chạm bằng
geom.py (cùng mô hình với MoveIt, đã kiểm chứng chéo). Thêm 12/12/2026 cho giai đoạn 2.

Vì sao: move_group của MoveIt 2 Jazzy KHÔNG đăng ký BIT* — khai báo geometric::BITstar trong ompl_planning.yaml làm
move_group báo "Unknown planner" rồi sập (segfault). Module này cho phép chạy BIT* (và RRT-Connect, RRT* trong cùng
khung, để so sánh công bằng: cùng bộ kiểm va chạm, cùng độ phân giải kiểm cạnh, cùng làm gọn đường).
  - không gian: ℝ⁷ trong giới hạn khớp; chi phí: độ dài đường trong không gian khớp;
  - kiểm cạnh: bước ≤ resolution × đường chéo không gian khớp (0.001 như longest_valid_segment_fraction của MoveIt);
  - làm gọn: og.PathSimplifier (như MoveIt simplify_solutions) — tắt bằng simplify=False.
"""
from __future__ import annotations

import time

import numpy as np

try:
    from ompl import base as ob
    from ompl import geometric as og
    try:
        from ompl import util as ou
        ou.setLogLevel(ou.LogLevel.LOG_WARN)
    except Exception:                                   # noqa: BLE001 - bản không có util: để log mặc định
        pass
    HAVE_OMPL = True
except ImportError:                                     # pragma: no cover
    HAVE_OMPL = False

PLANNERS = ("RRTConnect", "RRTstar", "BITstar")


def plan(q0, q1, valid, lo, hi, planner="BITstar", time_s=1.0, resolution=0.001, simplify=True):
    """Đường không va chạm từ q0 tới q1. valid(q: ndarray) -> bool. Trả về (mảng N×7 hoặc None, thông tin).
    RRTConnect dừng ở lời giải đầu tiên (tối đa time_s); RRTstar / BITstar dùng hết time_s để rút ngắn đường."""
    if not HAVE_OMPL:
        raise RuntimeError("chưa cài OMPL cho Python: pip install ompl")
    n = len(q0)
    sp = ob.RealVectorStateSpace(n)
    b = ob.RealVectorBounds(n)
    for i in range(n):
        b.setLow(i, float(lo[i]))
        b.setHigh(i, float(hi[i]))
    sp.setBounds(b)
    si = ob.SpaceInformation(sp)
    cnt = [0]

    def vfn(s):
        cnt[0] += 1
        return bool(valid(np.array([s[i] for i in range(n)])))
    si.setStateValidityChecker(vfn)
    si.setStateValidityCheckingResolution(resolution)
    si.setup()
    st, gl = sp.allocState(), sp.allocState()
    for i in range(n):
        st[i], gl[i] = float(q0[i]), float(q1[i])
    pdef = ob.ProblemDefinition(si)
    pdef.setStartAndGoalStates(st, gl, 1e-4)          # ngưỡng tới đích (ngưỡng 0 làm RRT* không bao giờ "tới đích")
    pdef.setOptimizationObjective(ob.PathLengthOptimizationObjective(si))
    pl = getattr(og, planner)(si)
    pl.setProblemDefinition(pdef)
    pl.setup()
    t0 = time.perf_counter()
    solved = pl.solve(float(time_s))
    t_plan = time.perf_counter() - t0
    info = {"planner": planner, "t_plan": t_plan, "n_checks": cnt[0], "exact": False}
    if not solved or not pdef.hasExactSolution():
        return None, info
    p = pdef.getSolutionPath()
    info["len_raw"] = p.length()
    if simplify:
        t1 = time.perf_counter()
        og.PathSimplifier(si).simplifyMax(p)
        info["t_simplify"] = time.perf_counter() - t1
    info.update(exact=True, len=p.length(), n_checks=cnt[0])
    path = np.array([[p.getState(k)[i] for i in range(n)] for k in range(p.getStateCount())])
    path[0], path[-1] = q0, q1
    return path, info
