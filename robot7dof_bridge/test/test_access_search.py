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

        def precise_line(self, _p, _R, _e, start_q=None, up=False):
            key = divmod(int(start_q[0]), 10)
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
    assert next(p.access_options(cands, "vật", None, pa.new_count()))[0] == 3 and len(tried) > 9   # còn giờ: vét hết rồi mới dùng
    monkeypatch.setattr(pa, "SEARCH_S", 0.0)
    p, cands, tried = picker(fates)
    assert next(p.access_options(cands, "vật", None, pa.new_count()))[0] == 3 and len(tried) == 4  # hết giờ: dùng ngay, đỡ thử 4 hướng
