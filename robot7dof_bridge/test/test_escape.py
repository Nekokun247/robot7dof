"""Chọn hướng né vật cản động (escape.py), chuyển giao nhanh, và một ca đã từng va chạm.

Chạy: python3 -m pytest -q test/test_escape.py"""
import os
import sys
import time
import types

import numpy as np
import pytest

from robot7dof_bridge import escape as esc
from robot7dof_bridge import kin
from robot7dof_bridge.safety import robot_spheres

V, A = np.full(7, 0.5), np.full(7, 2.0)


def box(c0, v, half=(0.03, 0.03, 0.2)):
    c = np.array([np.asarray(c0, float) + np.asarray(v, float) * h for h in esc.HORIZON])
    return [(c, np.tile(half, (len(c), 1)), np.eye(3))]


def test_batch_fk_matches_the_scalar_model():
    rng, ch = np.random.default_rng(0), esc._chain()
    Q = rng.uniform(kin.Q_MIN, kin.Q_MAX, (4, 5, 7))
    C = esc.batch_spheres(Q, ch)
    for i in range(4):
        for j in range(5):
            C1, _, k = robot_spheres(kin.fk_frames(Q[i, j]))
            assert np.allclose(C[i, j], C1[k >= 2], atol=1e-9)


def test_rollout_respects_speed_acceleration_and_limits():
    q, qd = np.zeros(7), np.full(7, -0.3)
    Q = esc.rollout(q, qd, V, A, np.arange(0, 1.0, 0.01))[0]
    v = np.diff(Q, axis=0) / 0.01
    assert np.all(np.abs(v) <= 0.5 + 1e-9) and np.max(np.abs(np.diff(v, axis=0))) / 0.01 <= 2.0 + 1e-6 and v[0, 0] < 0
    assert np.all(esc.rollout(kin.Q_MAX - 0.01, qd * 0, V, A, [5.0]) <= kin.Q_MAX)


def test_nothing_to_do_when_the_obstacle_stays_away():
    p = esc.EscapePlanner(V, A)
    assert p.step(np.zeros(7), np.zeros(7), box([1.5, 0, 0.2], [0, 0.1, 0]), v_path=np.zeros(7)) is None


def test_moves_out_of_the_way_of_an_approaching_obstacle():
    p, q = esc.EscapePlanner(V, A), np.zeros(7)
    tcp = kin.fk(q)[:3, 3]
    b = box([tcp[0], tcp[1] - 0.30, 0.2], [0, 0.25, 0])                     # đi thẳng vào tay sau ~1 s
    r = p.step(q, np.zeros(7), b)
    d = p.distance(esc.rollout(q, np.zeros(7), np.vstack([np.zeros(7), r[1]]), A, esc.HORIZON), b)
    assert r[0] != "đứng yên" and d[1] > d[0] + 0.03


def test_static_obstacle_vetoes_a_direction():
    p, q = esc.EscapePlanner(V, A), np.zeros(7)
    tcp = kin.fk(q)[:3, 3]
    b = box([tcp[0], tcp[1] - 0.30, 0.2], [0, 0.25, 0])
    first = p.step(q, np.zeros(7), b)[1]
    p.reset()
    sgn = np.sign(first[0]) or 1.0
    r = p.step(q, np.zeros(7), b, static=lambda x: 0.0 if sgn * x[0] > 0.05 else 1.0)
    assert sgn * r[1][0] <= 0.0 or r[0] == "đứng yên" or sgn * esc.rollout(q, np.zeros(7), r[1], A, esc.HORIZON)[0, 2, 0] <= 0.05


def test_handoff_does_not_wait_for_the_noisy_j7():
    """Servo J7 đọc nhiễu ±0.7° dù đứng yên. Trước 26/12/2026 lúc chuyển giao chờ cả J7: thừa 0.3 s khi vật cản đang lao tới."""
    me = pytest.importorskip("robot7dof_bridge.motion_exec")
    rng, mp = np.random.default_rng(0), object.__new__(me.MotionExec)
    mp._quiet_override = None
    mp.get_logger = lambda: types.SimpleNamespace(warn=lambda *_a: None)
    mp.arm_q = lambda: np.r_[np.zeros(6), np.radians(rng.uniform(-0.7, 0.7))]
    t = time.time()
    mp.wait_reached(None, timeout=3.0, quiet=me.HANDOFF_QUIET_S, poll=0.01)
    assert time.time() - t < 0.12
    t = time.time()
    mp.wait_reached(np.zeros(7), timeout=0.4, quiet=0.2)                      # tới đích để gắp thì vẫn phải chờ J7 lắng
    assert time.time() - t >= 0.4


@pytest.mark.parametrize("case, v", [(13, 0.1), (11, 0.2)])
def test_slow_obstacle_no_longer_hits_the_arm(case, v):
    """Hai ca của dyn_bench --seed 3: chỉ có CBF-QP thì bị chạm (-21 mm và -36 mm), thêm phần chọn hướng né thì cách trên 20 mm."""
    pytest.importorskip("coal")
    pytest.importorskip("xacro")
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    db = pytest.importorskip("dyn_bench")
    sg, rng = db.setup(), np.random.default_rng(3)
    for _ in range(case + 1):
        while True:
            _, ob = db.sample(rng, v)
            if db.truth(sg, db.Q_A, ob, 0.0).d > 0.12:
                break
    d = [db.run_case(sg, ob, "online", 9.4, 0.06, 0.002, 100 + case, 0.24, escape=e)["d_min_mm"] for e in (False, True)]
    assert d[0] < 0.0 < 20.0 < d[1]
