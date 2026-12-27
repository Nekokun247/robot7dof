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
    from robot7dof_bridge.path_timing import time_law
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
    near = _ok_ball(np.r_[0.5, 0, 0, 0, 0, 0, 0], 0.299)     # OMPL kiểm thưa hơn 0.01 rad: cạnh có thể lấn vài phần vạn (BIT*: 1/60 lần)
    a, b = np.zeros(7), np.r_[1.0, np.zeros(6)]
    for name in ompl_plan.PLANNERS:
        path, info = ompl_plan.plan(a, b, ok, lo, hi, name, time_s=1.0)
        if name == "RRTstar" and path is None:      # RRT* (Python kiểm va chạm) có thể chưa nối tới đích trong 1 s
            continue
        assert path is not None, name
        assert np.allclose(path[0], a) and np.allclose(path[-1], b)
        assert smooth.path_ok(path, near, step=0.01), name


def _dense_path():
    """Đường có 300 điểm chụm trong 1° ở giữa (chỗ bo góc), như quỹ đạo S03 ngày 24/12."""
    g = np.r_[np.linspace(0, 0.45, 40), np.linspace(0.45, 0.46, 300)[1:], np.linspace(0.46, 1.0, 45)[1:]]
    return g[:, None] * np.radians([30, -15, 28, 8, 5, 30, 110])[None, :]


def test_time_law_has_no_velocity_spike_on_dense_points():
    from robot7dof_bridge.arm_const import VMAX
    from robot7dof_bridge.path_timing import time_law
    qs = _dense_path()
    for sp in (0.2, 0.4, 0.7):
        ts, v, _ = time_law(qs, sp)
        assert np.all(np.diff(ts) > 0)
        assert (np.abs(v) / VMAX).max() <= sp * 1.01
        assert (np.abs(np.diff(qs, axis=0) / np.diff(ts)[:, None]) / VMAX).max() <= sp * 1.01
    dup = np.repeat(np.linspace(np.zeros(7), np.radians([20.0] * 7), 30), 3, axis=0)      # điểm trùng nhau
    ts, v, _ = time_law(dup, 0.4)
    assert np.all(np.diff(ts) > 0) and np.all(np.isfinite(v)) and abs(ts[-1] - time_law(dup[::3], 0.4)[0][-1]) < 1e-3


def test_retime_never_exceeds_joint_table_even_with_spiky_input():
    """Lưới an toàn ở bridge: gai số trong vận tốc gửi tới không được biến thành giới hạn (3.55 s bị nén còn 0.66 s)."""
    from robot_bridge import A_CAP, V_CAP
    qs = _dense_path()
    t, p, _, _ = _trap(qs, 0.7)
    for i in range(1, len(t)):                                    # ép cách nhau 1 ms kiểu cũ -> trễ dồn rồi "đuổi kịp"
        t[i] = max(t[i], t[i - 1] + 1e-3)
    v = np.gradient(p, t, axis=0)
    v[0] = v[-1] = 0.0
    a = np.gradient(v, t, axis=0)
    a[0] = a[-1] = 0.0
    assert (np.abs(v) / V_CAP).max() > 1.5
    for law in (retime_scurve, retime_quintic):
        _, Q, T = law(t, p, v, a, 0.02)
        qd = np.diff(Q[:-1], axis=0) / 0.02
        assert T > 0.6 * t[-1], T
        assert (np.abs(qd) / V_CAP).max() <= 1.03
        assert (np.abs(np.diff(qd, axis=0) / 0.02) / A_CAP).max() <= 1.3
