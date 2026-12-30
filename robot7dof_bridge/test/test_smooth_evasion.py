"""Né phải êm: robot thật giật mạnh (28/12/2026) vì lệnh nhảy bậc gia tốc và hướng né đổi liên tục."""
import os
import sys
import types

import numpy as np
import pytest

from robot7dof_bridge.cbf_qp import solve_qp
from robot7dof_bridge.escape import Smoother
from robot7dof_bridge.online_cbf import OnlineParams
from robot7dof_bridge.online_exec import STOP_MAX_MS, stop_ramp_ms


def test_smoother_reaches_the_target_without_overshoot_or_jerk():
    a_max, j = np.full(7, 2.0), np.full(7, 8.0)
    s, v, goal = Smoother(j, 0.01), np.zeros(7), np.linspace(-0.8, 0.8, 7)
    V = [v]
    for _ in range(300):
        w = s.step(v, goal, a_max)
        s.accept((w - v) / 0.01)
        v = w
        V.append(v)
    V = np.array(V)
    A = np.diff(V, axis=0) / 0.01
    assert np.allclose(V[-1], goal, atol=1e-3)
    assert np.all(np.abs(V) <= np.abs(goal) + 2e-3)
    assert np.abs(A).max() <= 2.0 + 1e-6 and np.abs(np.diff(A, axis=0)).max() / 0.01 <= 8.0 + 1e-6


def test_qp_with_badly_scaled_weights_converges():
    """Trọng số chênh 1e6: trước đây hết số vòng lặp rồi trả về nghiệm vượt giới hạn gia tốc 10 lần."""
    rng = np.random.default_rng(0)
    for _ in range(200):
        n = 9
        H = np.diag(np.r_[np.ones(7), 1e4, 1e2])
        f = np.r_[rng.normal(size=7), 1e6, 1e3]
        A = np.vstack([np.hstack([rng.normal(size=(3, 7)), np.tile([0.0, 1.0], (3, 1))]), np.eye(n)[7:], np.eye(n)[:7], -np.eye(n)[:7]])
        b = np.r_[rng.normal(size=3), 0.0, 0.0, -np.full(14, 0.01)]
        x0 = np.r_[np.zeros(8), 1e-9 + max(0.0, b[:3].max())]
        x, _, it, _ = solve_qp(H, f, A, b, x0=x0, max_iter=60)
        assert it < 60 and np.all(A @ x >= b - 1e-6)


def test_stop_ramp_is_longer_only_for_slow_obstacles():
    ob = lambda v, m="moving": types.SimpleNamespace(vel=np.array([0.0, v, 0.0]), motion=m)       # noqa: E731
    assert stop_ramp_ms(4.0, [ob(0.1)], 100) == 100
    assert 190 <= stop_ramp_ms(16.0, [ob(0.1)], 100) <= 210
    assert stop_ramp_ms(60.0, [ob(0.1)], 100) == STOP_MAX_MS
    assert stop_ramp_ms(60.0, [ob(0.1), ob(0.3)], 100) == 100 and stop_ramp_ms(60.0, [ob(0.05, "entering")], 100) == 100


@pytest.mark.parametrize("tracker", [False, True])
def test_slow_obstacle_is_evaded_smoothly(tracker):
    pytest.importorskip("coal")
    pytest.importorskip("xacro")
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    db = pytest.importorskip("dyn_bench")
    sg = db.setup()
    _, ob = db.sample(np.random.default_rng(28), 0.1)
    r = db.run_case(sg, ob, "online", 9.4, 0.06, 0.002, 28, 0.24, tracker=tracker)
    p = OnlineParams()                                               # tracker=True: vận tốc từ bộ bám camera thật, có nhiễu (31/12/2026)
    j = np.degrees(p.a_max[0]) / p.t_jerk
    assert r["d_min_mm"] > 30.0 and r["a_max"] < 100.0 and r["j_max"] < 1.1 * j and r["flips"] <= 6
