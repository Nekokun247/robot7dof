"""Tìm tư thế gắp: hướng ngoài tầm với chỉ thử một nghiệm rồi nhường hướng khác; quá giờ thì dùng tư thế để dành, không vét hết."""
import types

import numpy as np
import pytest

pa = pytest.importorskip("robot7dof_bridge.pick_access")


def picker(fates, sols=3):
    """fates[(hướng, nghiệm)] = "xa" (ngoài tầm với) | góc còn lại tới giới hạn khớp (°)."""
    tried = []

    class P(pa.PickAccess):
        line, max_plan_fail, use_prefetch = "cbf", 3, False
        excl, p = (), {"min_lift": 20}
        mp = types.SimpleNamespace(dist_fn=lambda _e: (lambda _q: []), cbf_params=types.SimpleNamespace(d_safe=0.01),
                                   robust_valid=lambda *a, **k: (True, ""))

        def _cand_sols(self, cands, *_a, **_k):
            for c in cands:
                yield c, [np.full(7, 10.0 * c[4] + k) for k in range(sols)]

        def precise_line(self, _p, _R, _e, start_q=None, up=False, draft=False):
            key = divmod(int(start_q[0]), 10)
            if draft:
                tried.append(key)
            fate = fates[key]
            return types.SimpleNamespace(ok=fate != "xa", fraction=0.96, reason=pa.OUT_OF_REACH + " J3", qs=[start_q, start_q], info={}, min_manip=1.0,
                                         min_margin_deg=0 if fate == "xa" else fate), True

        def low_ghosts(self, _e):
            return ()

        def j1_step(self):
            return 0.0

        def j1_sweep(self, q, _s):
            return [q, q]

        def j1_sweep_ok(self, *_a):
            return True

    cands = [(f"hướng {i}", np.eye(3), np.zeros(3), np.zeros(3), i) for i in range(1 + max(i for i, _ in fates))]
    return object.__new__(P), cands, tried


def test_siblings_of_an_unreachable_grasp_wait_for_the_other_directions():
    fates = {(i, k): "xa" for i in range(4) for k in range(3)} | {(3, 0): 40, (0, 1): 40}
    p, cands, tried = picker(fates)
    gen = p.access_options(cands, "vật", None, pa.new_count())
    assert next(gen)[1] == "hướng 3" and tried == [(0, 0), (1, 0), (2, 0), (3, 0)]
    assert next(gen)[1] == "hướng 0" and (0, 1) in tried                       # nghiệm bị hoãn không mất: vẫn cứu được hướng 0


def test_after_the_time_limit_a_usable_spare_is_taken(monkeypatch):
    fates = {(i, k): "xa" for i in range(6) for k in range(3)} | {(1, 0): 6, (1, 1): 7, (1, 2): 6}
    p, cands, tried = picker(fates)
    assert next(p.access_options(cands, "vật", None, pa.new_count()))[1] == "hướng 1" and len(tried) == 18   # còn giờ: vét hết rồi mới dùng
    monkeypatch.setattr(pa, "SEARCH_S", 0.0)
    p, cands, tried = picker(fates)
    assert next(p.access_options(cands, "vật", None, pa.new_count()))[1] == "hướng 1" and len(tried) == 2  # hết giờ: dùng ngay, đỡ thử 4 hướng


def test_a_grasp_near_a_joint_limit_is_dropped_after_one_solve():
    """30/12: hộp ở (470, 430) xoay 30°: 3 nghiệm cùng hướng đều sát giới hạn, mỗi nghiệm tính trọn ~4 s; robot đứng 25 s trên bàn trống."""
    fates = {(i, k): 0 for i in range(3) for k in range(3)} | {(2, 0): 40}
    p, cands, tried = picker(fates)
    p.mp.line_own = lambda *a, **k: pytest.fail("tính đường nhấc cho tư thế đã loại")
    assert next(p.access_options(cands, "vật", None, pa.new_count()))[1] == "hướng 2" and tried == [(0, 0), (1, 0), (2, 0)]


def test_a_spare_grasp_gets_its_lift_before_it_is_used():
    p, cands, _ = picker({(0, 0): 6}, sols=1)
    calls = []

    def line_own(_f, _p, _R, start_q=None, **_k):
        calls.append(1)
        return types.SimpleNamespace(ok=True, fraction=1.0, reason="", qs=[start_q, start_q], info={}, min_manip=1.0, min_margin_deg=6)
    p.mp.line_own = line_own
    opt = next(p.access_options(cands, "vật", [0, 0, 80], pa.new_count()))
    assert calls and opt[10] == 80 and opt[11][0] is not None and opt[12] != pa.DRAFT_NOTE


def test_prefetch_survives_a_scene_change_that_does_not_touch_the_path():
    line = [np.zeros(7), np.ones(7)]
    pre = object.__new__(pa.Prefetch)
    pre.first = (1, "", None, None, None, None, line[0], line, None, None, 80, (line, None), "")
    for risk, want in ((None, True), (0.05, True), (0.005, False)):
        pre.mp = types.SimpleNamespace(path_risk=lambda *_a, d=risk: (d, False, ""), cbf_params=types.SimpleNamespace(d_safe=0.01))
        assert pre._still_good(types.SimpleNamespace(line="cbf", excl=())) is want
    pre.mp.path_risk = lambda *_a: (0.05, True, "")
    assert not pre._still_good(types.SimpleNamespace(line="cbf", excl=()))
