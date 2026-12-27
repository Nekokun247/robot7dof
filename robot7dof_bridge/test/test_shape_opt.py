"""Uốn đường có ràng buộc hàm chắn (shape_opt) và luật thời gian hãm ở chỗ cong (timing), không cần ROS (25/12/2026)."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_cbf_plan import Q0, Q1, dmin, field, wall                              # noqa: E402

from robot7dof_bridge import cbf_plan as cp                                      # noqa: E402
from robot7dof_bridge import cbf_qp, shape_opt, smooth, timing                   # noqa: E402
from robot7dof_bridge.path_timing import run_law, time_law                         # noqa: E402

SP = 0.7


def cost(q):
    return float(run_law(q, SP)[0][-1])


def shape(fn, prm, urgent=False):
    return cp.Shape(lambda p: smooth.path_ok(p, lambda q: min((x.d for x in fn(q)), default=1.0) >= prm.d_safe - 1e-4), cost, urgent)


def zigzag(seed):
    rng = np.random.default_rng(seed)
    P = np.cumsum(rng.uniform(-0.5, 0.5, (5, 7)), axis=0)
    return smooth.densify(P)


def test_basis_is_a_partition_of_unity_and_clamped():
    B = shape_opt._basis(shape_opt.N_CTRL, np.linspace(0, 1, 50))
    assert np.allclose(B.sum(axis=1), 1.0) and np.allclose(B[0], np.eye(shape_opt.N_CTRL)[0]) and np.allclose(B[-1], np.eye(shape_opt.N_CTRL)[-1])
    u, e = np.linspace(0.05, 0.95, 40), 1e-6
    num = (shape_opt._basis(7, u + e) - shape_opt._basis(7, u - e)) / (2 * e)
    assert np.allclose(shape_opt._basis(7, u, 1), num, atol=1e-5)


@pytest.mark.parametrize("h", [0.10, 0.14, 0.18])
def test_shaped_plan_is_safe_and_not_slower(h):
    b, prm = wall(h=h), cbf_qp.CBFParams()
    fn = field([b])
    a = cp.plan(Q0, Q1, fn, prm, [b], hang=0.03)
    c = cp.plan(Q0, Q1, fn, prm, [b], hang=0.03, shape=shape(fn, prm))
    qs = np.asarray(c.r.qs)
    assert c.r.ok and np.allclose(qs[0], Q0) and np.allclose(qs[-1], Q1, atol=1e-3)
    assert dmin(smooth.densify(qs, math.radians(0.25)), fn) >= prm.d_safe - 1e-3
    assert cost(qs) <= cost(a.r.qs) + 1e-6


def test_never_returns_an_invalid_or_slower_path():
    b, prm = wall(), cbf_qp.CBFParams()
    fn = field([b])
    q, info = shape_opt.optimise([Q0, Q1], fn, prm, lambda p: False, cost, valid=False)
    assert q is None and not info["used"]
    base = np.asarray(cp.plan(Q0, Q1, fn, prm, [b], hang=0.03).r.qs)
    q, info = shape_opt.optimise(base, fn, prm, lambda p: False, cost)
    assert q is base and info["cost_out"] == info["cost_in"]


def test_stays_inside_joint_limits():
    """Ca 45 của wall_bench: đường cách tường 12.9 mm nhưng vượt giới hạn khớp."""
    from robot7dof_bridge import kin
    b, prm = wall(h=0.18), cbf_qp.CBFParams()
    fn = field([b])
    P = np.array([Q0, 0.5 * (Q0 + Q1), Q1])
    P[1, 6], P[1, 3] = kin.Q_MAX[6], kin.Q_MIN[3]
    q, _ = shape_opt.optimise(smooth.densify(P), fn, prm, lambda p: True, lambda p: 1.0, valid=False)
    assert np.all(q >= kin.Q_MIN - 1e-9) and np.all(q <= kin.Q_MAX + 1e-9)


def test_can_leave_from_just_inside_the_margin():
    """Ca elbow 25/12: robot dừng cách cột 9.9 mm (< d_s 10 mm): đường uốn phải đi được, và không lại gần thêm."""
    b, prm = wall(), cbf_qp.CBFParams()
    fn = field([b])
    r = cbf_qp.follow_path(np.array([Q0, Q1]), fn, cbf_qp.CBFParams(d0=0.0055, e_track=0.0))
    q0 = np.asarray(r.qs[-1])
    d0 = min(x.d for x in fn(q0))
    assert 0.004 < d0 < prm.d_safe

    def clear(d):
        return lambda q: min((x.d for x in fn(q)), default=1.0) >= d
    ds = prm.d_safe - 1e-4
    sh = cp.Shape(lambda p: smooth.path_ok_ends(p, clear(ds), ds, d0, 1.0, clear), cost, True)
    pl = cp.plan(q0, Q1, fn, prm, [b], hang=0.03, shape=sh)
    P = smooth.densify(pl.r.qs)
    d = np.array([min((x.d for x in fn(q)), default=1.0) for q in P])
    assert pl.shaped and d.min() >= d0 - 1.5e-3 and d[len(P) // 4: -len(P) // 4].min() >= ds - 1e-6


def test_urgent_takes_the_first_valid_path():
    b, prm = wall(), cbf_qp.CBFParams()
    fn = field([b])
    c = cp.plan(Q0, Q1, fn, prm, [b], hang=0.03, shape=shape(fn, prm, urgent=True))
    full = cp.plan(Q0, Q1, fn, prm, [b], hang=0.03, shape=shape(fn, prm))
    assert c.r.ok and c.n_shape <= full.n_shape


@pytest.mark.parametrize("seed", range(6))
def test_corners_are_slowed_below_driver_acceleration(seed):
    """Robot thật 25/12/2026: chỗ gấp đòi 2-3 lần gia tốc driver, J3 lệch 4.9 độ, đầu công cụ 25 mm."""
    qs = zigzag(seed)
    t0, _, _ = time_law(qs, SP)
    t1, v, a = run_law(qs, SP)
    r = timing.acc_ratio(timing._after_fir(t1, np.degrees(qs), timing.FIR_W, timing.DT)[1])
    assert r.max() <= timing.ACC_USE * 1.05 and t1[-1] >= t0[-1] - 1e-9
    assert np.all(np.diff(t1) > 0) and np.all(np.isfinite(v)) and np.all(np.isfinite(a))


def test_straight_move_keeps_its_timing():
    qs = np.linspace(np.zeros(7), np.radians([60, -30, 20, 40, 10, 30, 5]), 80)
    assert np.allclose(run_law(qs, SP)[0], time_law(qs, SP)[0])


def test_bridge_guard_stretches_uniformly():
    t = np.arange(0, 1.0, 0.02)
    q = np.zeros((len(t), 7))
    q[:, 2] = 20 * np.sin(2 * math.pi * t)                     # đỉnh ~790 °/s² ở J3, bảng 90
    out, f = timing.stretch_to_cap(q, 0.02, 0.85)
    assert f > 1.0 and timing.acc_ratio(out).max() <= 0.85 * 1.05
    assert np.allclose(out[0], q[0]) and np.allclose(out[-1], q[-1])
    same, f = timing.stretch_to_cap(np.linspace(0, 1, 50)[:, None] * np.ones(7), 0.02, 0.85)
    assert f == 1.0
