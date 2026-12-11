"""Kiểm thử kin.py (thuần numpy, không cần ROS):  python3 -m pytest test/test_kin.py -q

Mỗi phép thử ứng với một khẳng định trong tài liệu "IK cho robot 7 bậc" (mục 3.2.1 – 3.2.3).
"""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from robot7dof_bridge import kin as k                     # noqa: E402
from robot7dof_bridge import trajectory as trj            # noqa: E402

RNG = np.random.default_rng(7)


def rand_q(n):
    return [k.Q_MIN + RNG.random(7) * (k.Q_MAX - k.Q_MIN) for _ in range(n)]


# ---- nguồn khoảng cách giải tích (thay cho dịch vụ scene_tools khi kiểm thử thuần numpy)
# Vật cản: mặt phẳng; khoảng cách từ các điểm gắn trên khâu (offset cố định trong hệ {k}) tới mặt phẳng.
# Tự va chạm: khoảng cách hai điểm trên hai khâu trừ tổng bán kính.
OBST_PTS = [(4, np.array([0.0, 0.0, 0.10])), (6, np.array([0.03, 0.0, 0.0])), (5, np.array([0.0, 0.05, 0.0]))]
SELF_PTS = [((6, np.array([0.02, 0.0, 0.0])), (1, np.array([0.0, 0.0, 0.0])), 0.06),
            ((4, np.array([0.0, 0.0, 0.12])), (2, np.array([0.0, 0.0, 0.0])), 0.05)]


def _pt(F, k, off):
    return F[k][:3, :3] @ off + F[k][:3, 3]


def make_dist_fn(plane_n, plane_p, with_self=True, d_max=1.0):
    plane_n = plane_n / np.linalg.norm(plane_n)

    def fn(q):
        F = k.fk_frames(q)
        out = []
        for kk, off in OBST_PTS:
            p = _pt(F, kk, off)
            d = float(plane_n @ (p - plane_p))
            if d < d_max:
                out.append(k.Proximity(d, kk, p, plane_n.copy(), -1, None, f"p{kk}", "mặt"))
        if with_self:
            for (ka, oa), (kb, ob), r in SELF_PTS:
                pa, pb = _pt(F, ka, oa), _pt(F, kb, ob)
                v = pa - pb
                d = float(np.linalg.norm(v)) - r
                if d < d_max:
                    out.append(k.Proximity(d, ka, pa, v / np.linalg.norm(v), kb, pb, f"p{ka}", f"p{kb}"))
        return out
    return fn


def H_value(q, w, dist_fn=None):
    """Giá trị H(q) tương ứng với null_gradient (để kiểm tra gradient bằng sai phân)."""
    h = 0.0
    if w.joint_limit:
        wi = np.ones(7)
        wi[6] *= w.j7_extra
        m_lo, m_hi = (q - k.Q_MIN) / k._RNG, (k.Q_MAX - q) / k._RNG
        h -= w.joint_limit * np.sum(wi * (np.maximum(0, w.rho - m_lo) ** 2 + np.maximum(0, w.rho - m_hi) ** 2))
    for x in (dist_fn(q) if dist_fn else []):
        if x.is_self:
            h -= w.self_coll / (2 * w.d_self) * max(0.0, w.d_self - x.d) ** 2
        else:
            h -= w.obstacle / (2 * w.d_infl) * max(0.0, w.d_infl - x.d) ** 2
    if w.posture and w.q_ref is not None:
        h -= 0.5 * w.posture * np.sum(k.W_SHAPE * ((q - w.q_ref) / k._RNG) ** 2)
    return h


# ------------------------------------------------------------------ động học
def test_limits_match_firmware():
    assert np.allclose(np.degrees(k.Q_MIN), trj.DEFAULT_QMIN)
    assert np.allclose(np.degrees(k.Q_MAX), trj.DEFAULT_QMAX)


def test_jacobian_matches_numeric():
    for q in rand_q(100):
        F = k.fk_frames(q)
        J = k.jacobian(F)
        Jn = np.zeros((6, 7))
        for i in range(7):
            d = np.zeros(7)
            d[i] = 1e-7
            Jn[:, i] = k.pose_error(k.fk(q + d), F[-1]) / 1e-7
        assert np.abs(J - Jn).max() < 1e-5


def test_point_jacobian_of_link_points():
    """Cột Jacobian của điểm gắn trên khâu k (dùng cho ∂d/∂q) khớp sai phân và bằng 0 từ cột k trở đi."""
    for q in rand_q(30):
        F = k.fk_frames(q)
        for kk in range(1, 8):
            off = RNG.normal(size=3) * 0.05
            p = _pt(F, kk, off)
            Jp = k.jacobian(F, upto=kk, point=p)[:3]
            for i in range(7):
                d = np.zeros(7)
                d[i] = 1e-7
                num = (_pt(k.fk_frames(q + d), kk, off) - p) / 1e-7
                assert np.allclose(Jp[:, i], num, atol=1e-5), (kk, i)


def test_rot_log_exp_roundtrip_including_pi():
    for th in [1e-9, 1e-4, 0.5, 2.0, math.pi - 1e-6, math.pi]:
        ax = RNG.normal(size=3)
        ax /= np.linalg.norm(ax)
        R = k.rot_exp(ax * th)
        w = k.rot_log(R)
        assert np.allclose(k.rot_exp(w), R, atol=1e-6)


# ------------------------------------------------------------------ hàm mục tiêu (mục 3.2.1)
def test_joint_limit_gradient_matches_numeric():
    w = k.NullWeights(obstacle=0.0, self_coll=0.0)
    for q in rand_q(200):
        g = k.null_gradient(q, k.fk_frames(q), w)
        gn = np.array([(H_value(q + e, w) - H_value(q - e, w)) / 2e-7 for e in np.eye(7) * 1e-7])
        assert np.allclose(g, gn, atol=1e-4)


def test_obstacle_gradient_matches_numeric():
    """∇H_vật cản = β/d₀ Σ (d₀ − d) nᵀ J_p với nguồn khoảng cách giải tích (điểm trên khâu – mặt phẳng)."""
    w = k.NullWeights(joint_limit=0.0, self_coll=0.0, d_infl=0.5)
    fn = make_dist_fn(np.array([0.3, -0.2, 1.0]), np.array([0.0, 0.0, -0.05]), with_self=False)
    n = 0
    for q in rand_q(200):
        pr = fn(q)
        if not any(0.01 < x.d < w.d_infl - 0.01 for x in pr):
            continue
        g = k.null_gradient(q, k.fk_frames(q), w, pr)
        gn = np.array([(H_value(q + e, w, fn) - H_value(q - e, w, fn)) / 2e-7 for e in np.eye(7) * 1e-7])
        assert np.allclose(g, gn, atol=1e-4 * max(1.0, np.abs(gn).max()))
        n += 1
    assert n >= 30


# ------------------------------------------------------------------ Thuật toán 1: chuyển động tự thân
def test_self_motion_keeps_tcp_and_increases_H():
    w = k.NullWeights(obstacle=0.0, self_coll=0.0, cap=0.05)
    n = 0
    for q in rand_q(400):
        if k.joint_margins_deg(q).min() > 10:                      # chỉ lấy tư thế có khớp sát giới hạn
            continue
        q1 = k.self_motion(q, w, steps=60)
        e = k.pose_error(k.fk(q), k.fk(q1))
        assert np.linalg.norm(e[:3]) < 1e-4 and np.linalg.norm(e[3:]) < math.radians(0.05)
        assert H_value(q1, w) >= H_value(q, w) - 1e-9
        assert np.all(q1 >= k.Q_MIN - 1e-12) and np.all(q1 <= k.Q_MAX + 1e-12)
        n += 1
    assert n > 30


def test_null_projector_rank_one():
    """r = 1: P_N = I − J⁺J có hạng 1 khi J đủ hạng (mục 3.2.1)."""
    for q in rand_q(50):
        J = k.jacobian(k.fk_frames(q))
        if k.manipulability(J) < 1e-3:
            continue
        P = np.eye(7) - np.linalg.pinv(J) @ J
        assert np.linalg.matrix_rank(P, tol=1e-6) == 1


# ------------------------------------------------------------------ Thuật toán 4: IK vi phân theo đường
def _line_case():
    while True:
        q0 = rand_q(1)[0]
        if k.joint_margins_deg(q0).min() < 10 or k.manipulability(k.jacobian(k.fk_frames(q0))) < 0.01:
            continue
        d = RNG.normal(size=3)
        d /= np.linalg.norm(d)
        Tg = k.fk(q0)
        Tg[:3, 3] += d * 0.08
        return q0, Tg


def test_follow_line_tracks_and_is_continuous():
    ok = 0
    for _ in range(40):
        q0, Tg = _line_case()
        r = k.follow_line(q0, Tg)
        assert r.info["n"] >= 40                                    # 80 mm / 2 mm
        if not r.ok:
            assert 0.0 <= r.fraction < 1.0 and len(r.qs) - 1 == round(r.fraction * r.info["n"])
            continue
        ok += 1
        T0 = k.fk(q0)
        Q = np.asarray(r.qs)
        assert np.degrees(np.abs(np.diff(Q, axis=0)).max()) <= math.degrees(0.2) + 1e-9
        assert r.final_err[0] < 0.1 + 1e-9 and r.final_err[1] < 0.05 + 1e-9
        # mọi điểm nằm trên đoạn thẳng trong dung sai 0.2 mm
        p0, pg = T0[:3, 3], Tg[:3, 3]
        u = (pg - p0) / np.linalg.norm(pg - p0)
        for q in Q:
            p = k.fk(q)[:3, 3]
            off = (p - p0) - u * ((p - p0) @ u)
            assert np.linalg.norm(off) < 2.5e-4
        assert np.all(Q >= k.Q_MIN - 1e-12) and np.all(Q <= k.Q_MAX + 1e-12)
    assert ok >= 25


def test_follow_line_clips_start_outside_limits():
    q0, Tg = _line_case()
    q0 = q0.copy()
    q0[6] = k.Q_MAX[6] + math.radians(0.3)                          # nhiễu đọc về vượt giới hạn
    r = k.follow_line(q0, Tg)
    assert np.all(np.asarray(r.qs) <= k.Q_MAX + 1e-12)


def test_null_space_keeps_j7_away_from_limit():
    """Có null-space: J7 xuất phát sát giới hạn kết thúc xa giới hạn hơn so với không có null-space (mục 2.2)."""
    better, n = 0, 0
    for _ in range(200):
        q0, Tg = _line_case()
        q0 = q0.copy()
        q0[6] = math.radians(RNG.choice([-1, 1]) * RNG.uniform(115, 123))
        Tg = k.fk(q0)
        Tg[:3, 3] += RNG.normal(size=3) / 12.5 * 0.08 / np.linalg.norm(RNG.normal(size=3) / 12.5)
        r1 = k.follow_line(q0, Tg)
        r0 = k.follow_line(q0, Tg, weights=k.NullWeights(**k.NULL_OFF))
        if r1.ok and r0.ok:
            n += 1
            better += k.joint_margins_deg(r1.qs[-1])[6] >= k.joint_margins_deg(r0.qs[-1])[6] - 0.5
        if n >= 20:
            break
    assert n >= 10 and better / n >= 0.9


# ------------------------------------------------------------------ tự va chạm và giữ dáng (bổ sung)
def test_self_collision_gradient_matches_numeric():
    """∂d/∂q = nᵀ(J_A(p_A) − J_B(p_B)) cho cặp hai khâu cùng chuyển động."""
    w = k.NullWeights(joint_limit=0.0, obstacle=0.0, d_self=0.5)
    fn = make_dist_fn(np.array([0, 0, 1.0]), np.array([0, 0, -10.0]))
    n = 0
    for q in rand_q(200):
        pr = [x for x in fn(q) if x.is_self]
        if not any(0.01 < x.d < w.d_self - 0.01 for x in pr):
            continue
        g = k.null_gradient(q, k.fk_frames(q), w, pr)
        gn = np.array([(H_value(q + e, w, fn) - H_value(q - e, w, fn)) / 2e-7 for e in np.eye(7) * 1e-7])
        assert np.allclose(g, gn, atol=1e-4 * max(1.0, np.abs(gn).max()))
        n += 1
    assert n >= 30


def test_posture_gradient_matches_numeric():
    for q in rand_q(50):
        w = k.NullWeights(joint_limit=0.0, obstacle=0.0, self_coll=0.0, posture=2.0, q_ref=rand_q(1)[0])
        g = k.null_gradient(q, k.fk_frames(q), w)
        gn = np.array([(H_value(q + e, w) - H_value(q - e, w)) / 2e-7 for e in np.eye(7) * 1e-7])
        assert np.allclose(g, gn, atol=1e-5)


def test_self_motion_increases_clearance():
    """Chuyển động tự thân với dist_fn: giữ TCP, khoảng cách tới vật cản / giữa các khâu không giảm."""
    w = k.NullWeights(joint_limit=0.0, cap=0.05, d_infl=0.15, d_self=0.15)
    fn = make_dist_fn(np.array([0.3, -0.2, 1.0]), np.array([0.0, 0.0, 0.0]))
    n = 0
    for q in rand_q(800):
        pr = fn(q)
        if not pr or min(x.d for x in pr) < 0.005 or min(x.d for x in pr) > 0.1:
            continue
        if k.manipulability(k.jacobian(k.fk_frames(q))) < 0.01:
            continue
        q1 = k.self_motion(q, w, fn, steps=80)
        e = k.pose_error(k.fk(q), k.fk(q1))
        assert np.linalg.norm(e[:3]) < 1e-4
        assert H_value(q1, w, fn) >= H_value(q, w, fn) - 1e-9
        n += 1
        if n >= 20:
            break
    assert n >= 5


def test_score_prefers_small_shape_change():
    """Cùng khoảng cách giới hạn: nghiệm đổi dáng ít xếp trước; m = 12° đổi dáng ít thắng m = 20° gập ngược."""
    q_cur = np.radians([-28, 75, 60, 3, 10, -60, -100])
    near = np.radians([-26, 72, 58, 3, 14, -58, -103])
    far = np.radians([-26, 30, -20, 60, -100, -150, 40])
    assert k.solution_score(near, q_cur)[:2] < k.solution_score(far, q_cur)[:2]


def test_smoothing_reduces_joint_acceleration_and_keeps_line():
    """kin.smooth_line: sai phân bậc hai của đường khớp giảm rõ, TCP vẫn trên đường thẳng (robot thật hết rung)."""
    a0, a1, n = [], [], 0
    for _ in range(40):
        q0, Tg = _line_case()
        w = k.NullWeights(q_ref=q0)
        r0 = k.follow_line(q0, Tg, weights=w, null_alpha=0.0, null_ramp=0.0, smooth_passes=0)
        r1 = k.follow_line(q0, Tg, weights=w)
        if not (r0.ok and r1.ok):
            continue
        n += 1
        a0.append(np.abs(np.diff(np.asarray(r0.qs), 2, axis=0)).max())
        a1.append(np.abs(np.diff(np.asarray(r1.qs), 2, axis=0)).max())
        p0, pg = k.fk(q0)[:3, 3], Tg[:3, 3]
        u = (pg - p0) / np.linalg.norm(pg - p0)
        for q in r1.qs:
            off = (k.fk(q)[:3, 3] - p0) - u * ((k.fk(q)[:3, 3] - p0) @ u)
            assert np.linalg.norm(off) < 2.5e-4
    assert n >= 20 and np.mean(a1) < 0.5 * np.mean(a0)


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-q"]))


def test_posture_gain_schedules_with_distance():
    """σ = 1 khi không có cặp nào trong vùng ảnh hưởng, giảm tuyến tính về 0 tại d = 0 (cặp gần nhất quyết định)."""
    w = k.NullWeights()
    p, n = np.zeros(3), np.array([0.0, 0.0, 1.0])
    assert k.posture_gain(w, []) == 1.0
    far = k.Proximity(0.2, 5, p, n)
    half = k.Proximity(w.d_infl / 2, 5, p, n)
    self_q = k.Proximity(w.d_self / 4, 6, p, n, 1, p)
    assert k.posture_gain(w, [far]) == 1.0
    assert abs(k.posture_gain(w, [far, half]) - 0.5) < 1e-12
    assert abs(k.posture_gain(w, [half, self_q]) - 0.25) < 1e-12
    assert k.posture_gain(k.NullWeights(obstacle=0.0, self_coll=0.0), [half, self_q]) == 1.0


def test_score_prefers_obstacle_clearance():
    """Cùng q (giới hạn khớp, đổi dáng như nhau): thân tay cách vật cản 5 mm bị phạt hơn 40 mm; ≥ d_infl không phạt;
    gripper sát vật cản không tính (tư thế gripper do điểm đích quyết định)."""
    q = np.radians([0, 60, 30, -30, 0, 40, 0])
    p, n = np.zeros(3), np.array([0.0, 0.0, 1.0])
    near = [k.Proximity(0.005, 5, p, n, body="link5", other="wall")]
    mid = [k.Proximity(0.040, 5, p, n, body="link5", other="wall")]
    far = [k.Proximity(0.080, 5, p, n, body="link5", other="wall")]
    grip = [k.Proximity(0.002, 7, p, n, body="left_link", other="wall")]
    s_near, s_mid, s_far, s_none, s_grip = (k.solution_score(q, q, pr)[1] for pr in (near, mid, far, [], grip))
    assert s_near > s_mid > s_far
    assert abs(s_far - s_none) < 1e-12 and abs(s_grip - s_none) < 1e-12
    assert abs((s_near - s_none) - k.A_OBST * (k.NullWeights.d_infl - 0.005) / k.NullWeights.d_infl) < 1e-12


def test_grasp_misalignment_and_penalty():
    """Δψ = 0 khi hướng đóng ngón vuông góc mặt vật (kể cả khi nghiêng tool quanh trục đóng ngón); xoay yaw 20° quanh
    trục đứng cho Δψ = 20° và bề rộng kẹp 30·cos20° + 30·sin20° ≈ 38 mm như log robot thật; phạt bão hoà ở 45°."""
    axes = [np.array([1.0, 0, 0]), np.array([0, 1.0, 0]), np.array([0, 0, 1.0])]
    down = np.diag([1.0, -1.0, -1.0])                              # tool chĩa xuống, y_tool = −y_world

    def rz(a):
        a = math.radians(a)
        return np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1.0]])

    def ry(a):
        a = math.radians(a)
        return np.array([[math.cos(a), 0, math.sin(a)], [0, 1.0, 0], [-math.sin(a), 0, math.cos(a)]])

    assert k.grasp_misalignment_deg(down, axes) < 1e-9
    assert k.grasp_misalignment_deg(down @ ry(-60), axes) < 1e-9   # nghiêng quanh trục đóng ngón (y tool)
    assert abs(k.grasp_misalignment_deg(rz(20) @ down, axes) - 20) < 1e-9
    assert abs(k.grasp_misalignment_deg(rz(110) @ down, axes) - 20) < 1e-9   # mod 90°
    y = (rz(20) @ down)[:, 1]
    assert abs(sum(abs(y @ e) * 30 for e in axes[:2]) - 38.5) < 0.1
    assert k.grasp_penalty(0) == 0 and abs(k.grasp_penalty(22.5) - 0.5 * k.A_GRASP) < 1e-12
    assert k.grasp_penalty(60) == k.A_GRASP
