"""Kiểm thử giai đoạn 2 + tối ưu giai đoạn 1 (12/12/2026), không cần ROS:
gradient khả năng thao tác giải tích, làm mượt đường (smooth.py), luật thời gian chữ S của bridge, mục tiêu phụ của
follow_path."""
import math
import os
import sys

import numpy as np

from robot7dof_bridge import cbf_qp, kin, smooth

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "robot7dof_bridge"))
from robot_bridge import retime_quintic, retime_scurve   # noqa: E402


def test_grad_log_manip_matches_finite_difference():
    rng = np.random.default_rng(0)
    for _ in range(100):
        q = rng.uniform(kin.Q_MIN, kin.Q_MAX)

        def m(x):
            return math.log(kin.manipulability(kin.jacobian(kin.fk_frames(x))))
        gn = np.array([(m(q + 1e-6 * e) - m(q - 1e-6 * e)) / 2e-6 for e in np.eye(7)])
        assert np.allclose(kin.grad_log_manip(kin.fk_frames(q)), gn, atol=1e-5 * max(1.0, np.abs(gn).max()))


def _ok_ball(c, r):
    """Hợp lệ = ngoài quả cầu bán kính r tâm c (trong không gian khớp) — vật cản giả."""
    c = np.asarray(c, float)
    return lambda q: np.linalg.norm(np.asarray(q) - c) >= r


def test_shortcut_removes_detour_and_stays_valid():
    a, b = np.zeros(7), np.r_[1.0, np.zeros(6)]
    ok = _ok_ball(np.r_[0.5, 0.0, 0.3, 0, 0, 0, 0], 0.1)          # vật cản lệch khỏi đường thẳng
    detour = np.array([a, [0.2, 0.4, 0, 0, 0, 0, 0], [0.5, 0.6, 0, 0, 0, 0, 0], [0.8, 0.4, 0, 0, 0, 0, 0], b])
    out, info = smooth.smooth_path(detour, ok)
    assert info["used"] and info["n_vertex"] == 2
    assert smooth.path_len(out) < smooth.path_len(detour) - 0.3
    assert smooth.path_ok(out, ok)
    assert np.allclose(out[0], a) and np.allclose(out[-1], b)


def test_blend_keeps_validity_around_obstacle():
    a, b = np.zeros(7), np.r_[1.0, np.zeros(6)]
    ok = _ok_ball(np.r_[0.5, 0, 0, 0, 0, 0, 0], 0.2)              # vật cản nằm ngay trên đường thẳng
    detour = np.array([a, [0.3, 0.25, 0, 0, 0, 0, 0], [0.7, 0.25, 0, 0, 0, 0, 0], b])
    out, info = smooth.smooth_path(detour, ok)
    assert smooth.path_ok(out, ok)
    assert info["kink_out"] <= info["kink_in"]
    assert np.max(np.abs(np.diff(out, axis=0))) <= smooth.STEP + 1e-9


def _trap(qs, sp=0.5):
    from robot7dof_bridge.move_pose import time_law
    ts, v, a = time_law(qs, sp)
    return ts, np.degrees(qs), np.degrees(v), np.degrees(a)


def test_scurve_respects_limits():
    qs = np.linspace(np.zeros(7), np.radians([60, -30, 20, 40, 10, 30, 5]), 80)
    t, p, v, a = _trap(qs)
    ts, Q, T = retime_scurve(t, p, v, a, 0.02)
    _, _, Tq = retime_quintic(t, p, v, a, 0.02)
    assert 0 < T < 2 * Tq                     # bridge (timing: scurve) chọn luật nhanh nhất trong chữ S / bậc 5 / FIR
    vl = np.abs(v).max(0)
    vs = np.abs(np.diff(Q, axis=0) / 0.02).max(0)
    assert np.all(vs <= vl * 1.02 + 1e-6)
    assert np.allclose(Q[0], p[0]) and np.allclose(Q[-1], p[-1], atol=1e-6)


def test_follow_path_secondary_raises_manipulability_near_singularity():
    q0 = np.radians([0, 30, 0, -60, 0, -110, 0])      # w ≈ 13 % so với home (như test_manip.Q_NEAR)
    q1 = np.radians([40, 30, 0, -60, 0, -110, 0])
    sec = kin.NullWeights(**{**kin.NULL_OFF, "joint_limit": 10.0, "manip": kin.MANIP_GAIN, "self_coll": 6.0})
    r0 = cbf_qp.follow_path(np.array([q0, q1]), None)
    r1 = cbf_qp.follow_path(np.array([q0, q1]), None, secondary=sec)
    assert r0.ok and r1.ok
    m0 = np.median([kin.manip_rel(q) for q in r0.qs])
    m1 = np.median([kin.manip_rel(q) for q in r1.qs])
    assert m1 > m0 + 0.01
    assert r1.info["sec_max"] > 0 and r0.info["sec_max"] == 0


def test_ompl_inproc_planners_avoid_obstacle():
    import pytest
    from robot7dof_bridge import ompl_plan
    if not ompl_plan.HAVE_OMPL:
        pytest.skip("chưa cài ompl")
    lo, hi = -np.ones(7) * 2, np.ones(7) * 2
    ok = _ok_ball(np.r_[0.5, 0, 0, 0, 0, 0, 0], 0.3)
    a, b = np.zeros(7), np.r_[1.0, np.zeros(6)]
    for name in ompl_plan.PLANNERS:
        path, info = ompl_plan.plan(a, b, ok, lo, hi, name, time_s=1.0)
        if name == "RRTstar" and path is None:      # RRT* (Python kiểm va chạm) có thể chưa nối tới đích trong 1 s
            continue
        assert path is not None, name
        assert np.allclose(path[0], a) and np.allclose(path[-1], b)
        assert smooth.path_ok(path, ok, step=0.01), name
