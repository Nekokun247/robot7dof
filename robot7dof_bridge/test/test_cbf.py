"""Kiểm thử giai đoạn 5 (cbf_qp): bộ giải QP, tính bất biến của tập an toàn, bám đường khi không có vật cản,
dùng bậc dư để vừa tới đích vừa giữ khoảng cách, luật đối chứng của bài báo, quy tắc chọn α theo trễ.
Nguồn khoảng cách là giải tích (điểm gắn trên khâu – mặt phẳng), không cần ROS."""
import itertools
import math

import numpy as np
import pytest

from robot7dof_bridge import cbf_qp as c
from robot7dof_bridge import kin as k

RNG = np.random.default_rng(3)


# ------------------------------------------------------------------ bộ giải QP
def _brute_qp(H, f, A, b):
    """Nghiệm đúng bằng cách duyệt mọi tập hoạt động (chỉ dùng cho bài toán nhỏ)."""
    n, m = H.shape[0], A.shape[0]
    best, xb = math.inf, None
    for r in range(m + 1):
        for S in itertools.combinations(range(m), r):
            S = list(S)
            K = np.zeros((n + r, n + r))
            K[:n, :n], K[:n, n:], K[n:, :n] = H, -A[S].T, A[S]
            try:
                sol = np.linalg.solve(K, np.concatenate([-f, b[S]]))
            except np.linalg.LinAlgError:
                continue
            x = sol[:n]
            if np.all(A @ x >= b - 1e-9):
                v = 0.5 * x @ H @ x + f @ x
                if v < best:
                    best, xb = v, x
    return xb, best


def test_active_set_qp_matches_brute_force():
    for _ in range(150):
        n, m = int(RNG.integers(2, 6)), int(RNG.integers(1, 7))
        M = RNG.normal(size=(n, n))
        H = M @ M.T + 0.1 * np.eye(n)
        f = RNG.normal(size=n) * 3
        A = RNG.normal(size=(m, n))
        b = -np.abs(RNG.normal(size=m))                    # b ≤ 0: x = 0 khả thi (như trong CBF-QP)
        x, lam, it, _ = c.solve_qp(H, f, A, b)
        xb, vb = _brute_qp(H, f, A, b)
        assert np.all(A @ x >= b - 1e-8)
        assert abs((0.5 * x @ H @ x + f @ x) - vb) < 1e-7 * max(1.0, abs(vb))
        assert np.all(lam >= -1e-9)                         # nhân tử Lagrange của ràng buộc bất đẳng thức ≥ 0


# ------------------------------------------------------------------ nguồn khoảng cách giải tích
def _pt(F, kk, off):
    return F[kk][:3, :3] @ off + F[kk][:3, 3]


def plane_dist_fn(pts, n, p0, d_max=1.0):
    """Khoảng cách từ các điểm gắn trên khâu tới mặt phẳng (n, p0); pts = [(k, offset trong hệ {k})]."""
    n = np.asarray(n, float) / np.linalg.norm(n)

    def fn(q):
        F = k.fk_frames(q)
        out = []
        for kk, off in pts:
            p = _pt(F, kk, np.asarray(off, float))
            d = float(n @ (p - p0))
            if d < d_max:
                out.append(k.Proximity(d, kk, p, n.copy(), -1, None, f"p{kk}", "mặt"))
        return out
    return fn


Q_HOME = np.radians([0, 30, 0, -60, 0, -30, 0])


def _goal(q, dp, rot=None):
    T = k.fk(q).copy()
    T[:3, 3] += dp
    if rot is not None:
        T[:3, :3] = k.rot_exp(rot) @ T[:3, :3]
    return T


# ------------------------------------------------------------------ CBF-QP
def test_tracks_line_exactly_without_obstacles():
    """Không vật cản: tới đích (< 0.2 mm, < 0.1°), sai số bám dọc đường nhỏ, đầu tool đi đúng đường thẳng."""
    for dp, rot in [([0.0, 0.0, -0.08], None), ([0.03, 0.04, -0.03], [0.0, 0.0, 0.3])]:
        Tg = _goal(Q_HOME, np.array(dp), None if rot is None else np.array(rot))
        r = c.track_line(Q_HOME, Tg, None, "cbf")
        assert r.ok, r.reason
        assert r.final_err[0] < 0.2 and r.final_err[1] < 0.1
        assert r.info["e_track_max_mm"] < 2.0
        p0, pg = k.fk(Q_HOME)[:3, 3], Tg[:3, 3]
        u = (pg - p0) / np.linalg.norm(pg - p0)
        off = max(np.linalg.norm((k.fk(q)[:3, 3] - p0) - u * ((k.fk(q)[:3, 3] - p0) @ u)) for q in r.qs)
        assert off < 2e-3                                   # lệch khỏi đường thẳng < 2 mm


def test_secondary_objective_does_not_bias_tracking():
    """Mục tiêu phụ (giữ dáng, vùng đệm giới hạn khớp) được chiếu vào null-space: vẫn hội tụ về đích chính xác."""
    q = Q_HOME
    Tg = _goal(q, np.array([0.03, 0.04, -0.03]), np.array([0.0, 0.0, 0.3]))
    w = k.NullWeights(q_ref=np.radians([10, 60, 20, -30, 20, -60, 40]), posture=5.0)
    r = c.track_line(q, Tg, None, "cbf", secondary=w)
    assert r.ok, r.reason
    assert r.final_err[0] < 0.2 and r.final_err[1] < 0.1


def test_safe_set_is_invariant_when_goal_drives_into_obstacle():
    """Đích bắt tool đi xuyên qua mặt phẳng: CBF giữ mọi điểm cách mặt ≥ d_s (h ≥ 0) và báo bị chặn."""
    q = Q_HOME
    p_tool = k.fk(q)[:3, 3]
    plane_z = p_tool[2] - 0.05                              # mặt phẳng nằm dưới tool 50 mm, đích ở dưới 80 mm
    fn = plane_dist_fn([(7, [0, 0, 0.138]), (6, [0, 0, 0])], [0, 0, 1], np.array([0, 0, plane_z]))
    p = c.CBFParams()
    r = c.track_line(q, _goal(q, np.array([0, 0, -0.08])), fn, "cbf", p)
    assert not r.ok and "ràng buộc an toàn" in r.reason
    assert r.info["h_min"] >= -5e-4                          # tập an toàn bất biến (sai số rời rạc < 0.5 mm)
    assert r.info["n_viol"] == 0
    d_end = min(x.d for x in fn(r.qs[-1]))
    assert d_end < p.d_safe + 3e-3                           # dừng sát biên, không dừng sớm vô cớ


def test_uses_redundancy_to_reach_goal_and_keep_clearance():
    """Vật cản cạnh khuỷu tay (không chắn đường tool): CBF tới đích mà vẫn giữ khoảng cách nhờ bậc dư.
    Tắt ràng buộc thì khuỷu xuyên vào vùng cấm. (Luật bài báo ở ca này giữ khuỷu xa nhưng đẩy J3 vào giới hạn và
    dừng cách đích ~35 mm: kết quả so sánh, xem ik_bench cbf.)"""
    q = Q_HOME
    F = k.fk_frames(q)
    p3 = _pt(F, 3, np.zeros(3))                              # hệ {3} lệch −98.5 mm theo y (khuỷu)
    nrm = np.array([0.0, 1.0, 0.0])
    fn = plane_dist_fn([(3, [0, 0, 0]), (4, [0, 0, 0]), (4, [0, 0, 0.08])], nrm, p3 - nrm * 0.03)
    Tg = _goal(q, np.array([0.0, -0.06, 0.0]))               # tool dịch về phía mặt phẳng: khuỷu sẽ tiến lại gần
    p = c.CBFParams()
    r = c.track_line(q, Tg, fn, "cbf", p)
    assert r.ok, r.reason
    assert r.info["h_min"] >= -5e-4
    r0 = c.track_line(q, Tg, fn, "cbf", c.CBFParams(d_act=1e-9))      # tắt ràng buộc: khuỷu xuyên vào vùng cấm
    assert r0.ok and r0.info["d_min"] < p.d_safe
    rp = c.track_line(q, Tg, fn, "paper")                              # luật đối chứng: chỉ bảo đảm giới hạn khớp
    Q = np.asarray(rp.qs)
    assert np.all(Q > k.Q_MIN) and np.all(Q < k.Q_MAX)                 # đổi biến θ = g(q): luôn trong giới hạn


def single_witness_dist_fn(pts, n, p0):
    """Như FCL: mỗi cặp (khâu, vật cản) chỉ trả MỘT điểm gần nhất — điểm gần nhất trong các điểm của khâu."""
    n = np.asarray(n, float) / np.linalg.norm(n)

    def fn(q):
        F = k.fk_frames(q)
        best = {}
        for kk, off in pts:
            p = _pt(F, kk, np.asarray(off, float))
            d = float(n @ (p - p0))
            if kk not in best or d < best[kk][0]:
                best[kk] = (d, p)
        return [k.Proximity(d, kk, p, n.copy(), -1, None, f"link{kk}", "mặt") for kk, (d, p) in best.items()]
    return fn


def test_plane_memory_prevents_witness_jump_violation():
    """Khâu có hai vùng cùng tiến về vật cản, nguồn khoảng cách chỉ trả điểm gần nhất nên điểm gần nhất nhảy qua lại.
    Tắt bộ nhớ mặt phẳng tách: vùng không bị ràng buộc lén xuyên vào vật cản. Bật: giữ được biên an toàn
    (sai số rời rạc ≤ 2 mm)."""
    q = Q_HOME
    F = k.fk_frames(q)
    a = np.array([-0.259, 0.017, -0.966]) * 0.043 / 2
    offs = [(6, a), (6, -a)]
    nz = np.array([0.0, 0.0, 1.0])
    z = min(_pt(F, 6, o)[2] for _, o in offs)
    p0 = np.array([0.0, 0.0, z - 0.025])
    fn = single_witness_dist_fn(offs, nz, p0)
    Tg = _goal(q, np.array([0.023, -0.032, -0.08]), np.array([-0.272, -0.158, 0.206]))

    def true_min(r):
        return min(float(nz @ (_pt(k.fk_frames(x), kk, o) - p0)) for x in r.qs for kk, o in offs)

    off = true_min(c.track_line(q, Tg, fn, "cbf", c.CBFParams(cache_s=0.0)))
    prm = c.CBFParams()
    on = true_min(c.track_line(q, Tg, fn, "cbf", prm))
    assert off < 0.0
    assert on >= prm.d_safe - 0.002


def test_cbf_respects_joint_velocity_and_position_limits():
    q = Q_HOME.copy()
    q[3] = k.Q_MAX[3] - math.radians(2)                     # J4 sát giới hạn trên
    Tg = _goal(q, np.array([0.06, 0.0, 0.05]))
    r = c.track_line(q, Tg, None, "cbf")
    Q = np.asarray(r.qs)
    assert np.all(Q >= k.Q_MIN - 1e-9) and np.all(Q <= k.Q_MAX + 1e-9)
    p = c.CBFParams()
    steps = r.info["steps"]
    # điểm đã thưa bớt: kiểm tra vận tốc bằng quãng đi / thời gian tối thiểu giữa hai điểm giữ lại
    dq = np.abs(np.diff(Q, axis=0))
    n_between = max(1, steps // max(len(Q) - 1, 1))
    assert np.all(dq <= p.qd_max * p.qd_scale * 0.02 * (n_between + 1) + 1e-9)


def test_delay_rule_caps_alpha():
    """α τ ≤ 1/e: trễ 0.2 s ⇒ α hiệu dụng ≤ 1.84 /s; không trễ ⇒ giữ α."""
    assert c.CBFParams(alpha=2.0, tau=0.0).alpha_eff == 2.0
    a = c.CBFParams(alpha=5.0, tau=0.2).alpha_eff
    assert abs(a - 1 / (math.e * 0.2)) < 1e-12 and a * 0.2 <= 1 / math.e + 1e-12


def test_delayed_barrier_stays_positive_iff_alpha_tau_below_1_over_e():
    """Mô phỏng ḣ = −α h(t − τ) (trường hợp xấu nhất: ràng buộc CBF tích cực, lệnh đến trễ τ):
    α τ ≤ 1/e ⇒ h không đổi dấu; α τ đủ lớn hơn 1/e ⇒ h dao động qua 0 (vi phạm an toàn)."""
    def sim(alpha, tau, dt=1e-3, T=20.0):
        n = int(round(tau / dt))
        h = [1.0] * (n + 1)
        for _ in range(int(T / dt)):
            h.append(h[-1] - dt * alpha * h[-1 - n])
        return min(h)
    tau = 0.2
    assert sim(0.9 / (math.e * tau), tau) > 0
    assert sim(1.0 / (math.e * tau), tau) > -1e-3
    assert sim(2.0 / (math.e * tau), tau) < 0


def test_measure_tau_recovers_known_lag():
    """Tín hiệu thực = lệnh trễ 120 ms: bộ phân tích phải tìm lại đúng τ và sai số bám > 0."""
    from robot7dof_bridge import measure_tau as mt
    t = np.arange(0.0, 6.0, 0.01)
    lag = 0.12

    def traj(tt):
        s = np.clip((tt - 1.0) / 3.0, 0, 1)
        return np.outer(10 * s**3 - 15 * s**4 + 6 * s**5, np.radians([30, 20, 15, 25, 10, 10, 40])) + Q_HOME

    des = [(ti, list(q)) for ti, q in zip(t, traj(t))]
    act = [(ti, list(q)) for ti, q in zip(t, traj(t - lag))]
    rows, e_tool, e_comp = mt.analyse(des, act)
    for _, tau, _, _ in rows:
        assert tau is not None and abs(tau - lag) <= 0.01
    assert e_tool > 0.001
    assert e_comp < 0.2 * e_tool          # trễ thuần: bù trễ xong thì gần như không còn sai số bám


# ---------------------------------------------------------------- bám đường trong không gian khớp (lọc đường OMPL)
def test_follow_path_tracks_polyline_without_obstacles():
    """Không vật cản: bộ lọc đi đúng đường gấp khúc và dừng đúng điểm cuối."""
    q0 = Q_HOME
    q1 = q0 + np.radians([20, -10, 15, 10, -20, 15, 30])
    q2 = q1 + np.radians([-15, 10, -5, -15, 10, -10, -20])
    r = c.follow_path([q0, q1, q2], None)
    assert r.ok
    assert np.max(np.abs(r.qs[-1] - q2)) < 1e-3
    assert r.info["dev_max_deg"] < 1.5


def test_follow_path_keeps_margin_where_reference_path_dips_below_it():
    """Đường tham chiếu đưa đầu tay xuống sát mặt phẳng (dưới d_s) rồi lên lại. Bộ lọc giữ khoảng cách ≥ d_s
    (sai số rời rạc 0.5 mm), chịu lệch khỏi đường ở đoạn đó và vẫn về đúng điểm cuối."""
    q0 = Q_HOME
    F = k.fk_frames(q0)
    tool = (7, np.zeros(3))
    z0 = _pt(F, *tool)[2]
    T_dn = _goal(q0, np.array([0.04, 0.0, -0.06]))
    q_dn = c.track_line(q0, T_dn, None).qs[-1]
    q2 = q0 + np.radians([25, 0, 0, 0, 0, 0, 0])
    p0 = np.array([0.0, 0.0, z0 - 0.055])                   # tham chiếu chạm tới 5 mm trên mặt < d_s = 10 mm
    fn = plane_dist_fn([tool], [0, 0, 1], p0)
    raw = min(d.d for qq in [q0, q_dn, q2] for d in fn(qq))
    assert raw < 0.010
    prm = c.CBFParams()
    r = c.follow_path([q0, q_dn, q2], fn, prm)
    assert r.ok, r.reason
    assert r.info["h_min"] >= -5e-4
    assert r.info["dev_max_deg"] > 0.5                      # đã phải lệch khỏi đường gốc


def test_follow_path_blocked_reports_reason():
    """Điểm cuối nằm sau vật cản (trong biên): dừng an toàn, báo bị chặn, không xuyên qua."""
    q0 = Q_HOME
    F = k.fk_frames(q0)
    tool = (7, np.zeros(3))
    z0 = _pt(F, *tool)[2]
    q_dn = c.track_line(q0, _goal(q0, np.array([0.0, 0.0, -0.08])), None).qs[-1]
    fn = plane_dist_fn([tool], [0, 0, 1], np.array([0.0, 0.0, z0 - 0.05]))
    r = c.follow_path([q0, q_dn], fn)
    assert not r.ok
    assert "bị chặn" in r.reason
    assert r.info["h_min"] >= -5e-4


def test_stop_test_analyse_measures_drift_and_stop_time():
    """Khớp quay 10 °/s, gọi dừng ở 1.0 s, giảm tốc đều về 0 trong 0.2 s: trôi ≈ 1°, đứng yên sau ≈ 0.2 s."""
    from robot7dof_bridge import stop_test as stt
    ts = np.arange(0.0, 3.0, 0.01)
    v = np.where(ts < 1.0, 10.0, np.clip(10.0 - (ts - 1.0) * 50.0, 0.0, None))      # °/s
    qj = np.concatenate([[0.0], np.cumsum(v[:-1] * 0.01)])
    qs = np.zeros((len(ts), 7))
    qs[:, 0] = np.radians(qj)
    m = stt.analyse(ts, qs, 1.0, 0)
    assert m["stopped"]
    assert abs(m["drift_deg"] - 1.0) < 0.15
    assert 150 <= m["t_stop_ms"] <= 260
    assert m["hold_deg"] < 0.05


def test_line_finishes_near_stretched_arm():
    """Tool thẳng đứng, lùi lên 105 mm ở tầm ngang 435 mm (kịch bản S08): σ_min của J nhỏ, mục tiêu phụ làm sai số cuối tắt
    chậm. Trước 25/12/2026 dừng cách đích ~2 mm và loại oan ("không hội tụ"). Tư thế đầu lấy từ IK ngẫu nhiên có hạt giống."""
    from robot7dof_bridge.move_pose import rpy_to_mat
    rng = np.random.default_rng(0)
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = rpy_to_mat(math.pi, 0, math.radians(20)), [0.400, 0.170, 0.067]
    U = T.copy()
    U[2, 3] += 0.105
    n = 0
    for _ in range(40):
        q = rng.uniform(k.Q_MIN * 0.8, k.Q_MAX * 0.8)
        for _ in range(120):
            e = k.pose_error(T, k.fk(q))
            if np.linalg.norm(e) < 1e-4:
                break
            J = k.jacobian(k.fk_frames(q))
            q = np.clip(q + J.T @ np.linalg.solve(J @ J.T + 1e-5 * np.eye(6), e), k.Q_MIN, k.Q_MAX)
        else:
            continue
        r = c.track_line(q, U, None, "cbf", v_lin=0.05, secondary=k.NullWeights(q_ref=q))
        assert r.ok and r.final_err[0] < 0.5 and r.final_err[1] < 0.5, r.reason
        n += 1
        if n == 8:
            return
    raise AssertionError(f"chỉ tìm được {n} tư thế đầu")


def _two_planes(q0, d_a, d_b):
    """Vật A sát khâu 4 (phía +y), vật B chắn trước đầu công cụ (phía +x). Trả về (dist_fn, hàng vận tốc tiến về B)."""
    F0 = k.fk_frames(q0)
    F7, p4, tip = F0[7], F0[4][:3, 3], F0[-1][:3, 3]
    n_a, n_b = np.array([0.0, 1.0, 0.0]), np.array([-1.0, 0.0, 0.0])
    tip7 = F7[:3, :3].T @ (tip - F7[:3, 3])

    def fn(q):
        F = k.fk_frames(q)
        out = []
        for kk, loc, n, p_o, name in ((4, np.zeros(3), n_a, p4 - d_a * n_a, "A"), (7, tip7, n_b, tip - d_b * n_b, "B")):
            p = F[kk][:3, :3] @ loc + F[kk][:3, 3]
            out.append(k.Proximity(float(n @ (p - p_o)), kk, p, n, -1, p_o, "x", name))
        return out
    return fn


@pytest.mark.parametrize("d_a", [0.040, 0.018])
def test_pair_in_plane_memory_does_not_hide_other_pairs(d_a):
    """A cách 18 mm (vào bộ nhớ mặt phẳng) không được làm mất ràng buộc của B cách 45 mm. Trước 25/12/2026: tiến về B 221 mm/s, trần là 70."""
    q = np.radians([10, 30, 0, -60, 0, 40, 0])
    p, F = c.CBFParams(), k.fk_frames(q)
    prox = _two_planes(q, d_a, 0.045)(q)
    planes = c.update_planes([], prox, F, 0, 0.02, p)
    qd, info = c.cbf_step(q, F, np.zeros(6), np.array([0.3, 0, 0, 0, 0, 0]), prox, 0.02, p, None, planes)
    assert info["n_cbf"] == 2
    assert (k.jacobian(F) @ qd)[0] <= p.alpha * (0.045 - p.d_safe) + 1e-9
    qd, info = c.joint_step(q, F, np.linalg.pinv(k.jacobian(F)) @ [0.3, 0, 0, 0, 0, 0], prox, 0.02, p, planes)
    assert info["n_cbf"] == 2 and (k.jacobian(F) @ qd)[0] <= p.alpha * (0.045 - p.d_safe) + 1e-9
