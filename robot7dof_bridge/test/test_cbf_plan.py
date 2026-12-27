"""Bộ lập đường tự viết trên CBF-QP (cbf_plan), không cần ROS. Robot = chuỗi mặt cầu (safety.robot_spheres), vật cản = hộp."""
import ast
import inspect
import math

import numpy as np
import pytest

from robot7dof_bridge import cbf_plan as cp
from robot7dof_bridge import cbf_qp, kin, smooth
from robot7dof_bridge.safety import box_distance, robot_spheres

# S01, bước [7]: từ chỗ gắp (+y) sang chỗ thả (-y), tường 220x40x180 ở giữa (hệ base)
Q0 = np.array([0.61, 0.67, -0.28, -0.36, 0.08, -0.53, 0.37])
Q1 = np.array([-0.39, 0.38, -0.09, 0.14, -0.10, -0.76, 0.50])
R_LINK = {4: 0.03, 5: 0.03, 6: 0.03, 7: 0.02}            # bán kính gọn hơn thật: mô hình cầu đủ thô để vẫn còn lối đi


def wall(h=0.18, L=0.22, c=(0.38, 0.01)):
    return cp.Box("wall", np.array([c[0], c[1], h / 2]), np.eye(3), np.array([L / 2, 0.02, h / 2]))


def field(boxes, dmax=0.06):
    def fn(q):
        C, _, ks = robot_spheres(kin.fk_frames(q))
        out = []
        for b in boxes:
            d, n = box_distance(C, b.c, b.h, b.R)
            for k in R_LINK:
                i = np.flatnonzero(ks == k)
                if len(i) == 0:
                    continue
                j = i[np.argmin(d[i])]
                dd = float(d[j] - R_LINK[k])
                if dd < dmax:
                    out.append(kin.Proximity(dd, k, C[j] - R_LINK[k] * n[j], n[j], -1, C[j] - d[j] * n[j], f"link{k}", b.name))
        return out
    return fn


def dmin(P, fn):
    return min((x.d for q in smooth.densify(P, math.radians(0.25)) for x in fn(q)), default=1.0)


def check(pl, fn, prm):
    P = np.asarray(pl.r.qs)
    assert np.allclose(P[0], Q0, atol=1e-6) and np.allclose(P[-1], Q1, atol=2e-3)
    assert dmin(P, fn) >= prm.d_safe - 1.5e-3
    assert np.all(P >= kin.Q_MIN - 1e-9) and np.all(P <= kin.Q_MAX + 1e-9)


def test_wall_blocks_plain_cbf_but_not_the_planner():
    b, prm = wall(), cbf_qp.CBFParams()
    fn = field([b])
    assert not cbf_qp.follow_path(np.array([Q0, Q1]), fn, prm).ok
    pl = cp.plan(Q0, Q1, fn, prm, [b], hang=0.03)
    assert pl.r is not None and pl.tier in (2, 3) and pl.r1 is not None and not pl.r1.ok
    check(pl, fn, prm)


def test_free_space_uses_tier_1_only():
    fn = field([])
    pl = cp.plan(Q0, Q1, fn, cbf_qp.CBFParams(), [])
    assert pl.tier == 1 and pl.n_via == 0 and pl.n_sample == 0
    assert smooth.path_len(pl.r.qs) == pytest.approx(np.linalg.norm(Q1 - Q0), rel=1e-3)


def test_tree_alone_finds_a_safe_path_and_is_repeatable():
    b, prm = wall(), cbf_qp.CBFParams()
    fn = field([b])
    pp = cp.PlanParams(n_sol=1, t_tree=60.0)
    a = cp.plan(Q0, Q1, fn, prm, [b], hang=0.03, prm=pp, seed=3, only_tree=True)
    c = cp.plan(Q0, Q1, fn, prm, [b], hang=0.03, prm=pp, seed=3, only_tree=True)
    assert a.tier == c.tier == 3
    check(a, fn, prm)
    assert np.allclose(np.asarray(a.r.qs), np.asarray(c.r.qs))


def test_tree_branches_join_without_jumps():
    b, prm = wall(), cbf_qp.CBFParams()
    fn = field([b])
    pp = cp.PlanParams()
    for seed in range(4):                                   # hai cây đổi vai: phải thử cả lúc nối từ phía đích
        poses = cp.via_poses(Q0, Q1, b, 0.03, pp)
        P, _ = cp.tree_search(Q0, Q1, fn, prm, poses, pp, np.random.default_rng(seed), float("inf"))
        assert np.allclose(P[0], Q0) and np.allclose(P[-1], Q1)
        assert np.max(np.linalg.norm(np.diff(P, axis=0), axis=1)) <= pp.v * pp.dt + 1e-9


def test_lazy_steering_is_as_safe_and_calls_the_qp_less():
    b, prm = wall(), cbf_qp.CBFParams()
    fn, pp, n = field([b]), cp.PlanParams(), [0]

    def counted(q):
        n[0] += 1
        return fn(q)

    def ok(q):
        return dmin([q], fn) >= prm.d_safe - 1e-4
    cost = {}
    for name, f in (("qp", None), ("lazy", ok)):
        n[0], cost[name] = 0, 0
        for seed in range(4):
            P, _ = cp.tree_search(Q0, Q1, counted, prm, cp.via_poses(Q0, Q1, b, 0.03, pp), pp, np.random.default_rng(seed), float("inf"), f)
            assert np.allclose(P[0], Q0) and np.allclose(P[-1], Q1) and dmin(P, fn) >= prm.d_safe - 1.2e-3
            assert np.max(np.linalg.norm(np.diff(P, axis=0), axis=1)) <= pp.v * pp.dt + 1e-9
        cost[name] = n[0]
    assert cost["lazy"] < 0.7 * cost["qp"]


def test_impossible_goal_gives_up_within_budget():
    b, prm = wall(h=0.18), cbf_qp.CBFParams()
    p1 = kin.fk(Q1)[:3, 3]
    cage = [b] + [cp.Box(f"c{i}", p1 + off, np.eye(3), h) for i, (off, h) in enumerate([
        (np.array([0, 0.09, 0]), np.array([.5, .01, .5])), (np.array([0, -0.09, 0]), np.array([.5, .01, .5]))])]
    pl = cp.plan(Q0, Q1, field(cage), prm, cage, hang=0.03, prm=cp.PlanParams(t_via=1.0, t_tree=1.5))
    assert pl.r is None and pl.tier == 0 and not pl.r1.ok
    assert pl.t < 15.0                                       # ngân sách + một nhánh đang dở, máy chậm


def test_start_inside_margin_can_leave():
    """Dừng khẩn sát vật cản (d < d_s): vẫn phải lập được đường đi ra, và không lại gần thêm."""
    b, prm = wall(), cbf_qp.CBFParams()
    fn = field([b])
    r = cbf_qp.follow_path(np.array([Q0, Q1]), fn, cbf_qp.CBFParams(d0=0.002, e_track=0.0))
    q_in = np.asarray(r.qs[-1])                              # kẹt cách tường ~2-5 mm
    d_in = min(x.d for x in fn(q_in))
    assert 0.0 < d_in < prm.d_safe
    pl = cp.plan(q_in, Q0, fn, prm, [b], hang=0.03)
    assert pl.r is not None and dmin(pl.r.qs, fn) >= d_in - 1.5e-3


def test_shorten_never_longer_and_valid():
    ok = lambda q: np.linalg.norm(np.asarray(q)[:2] - [0.5, 0.0]) >= 0.2          # noqa: E731
    P = np.zeros((4, 7))
    P[1, :2], P[2, :2], P[3, :2] = [0.1, 0.6], [0.9, 0.6], [1.0, 0.0]
    S = cp.shorten(P, ok, np.random.default_rng(0))
    assert smooth.path_len(S) < smooth.path_len(P) - 0.2
    assert all(ok(q) for q in smooth.densify(S))
    assert np.allclose(S[0], P[0]) and np.allclose(S[-1], P[-1])


def test_module_does_not_use_ompl_or_ros():
    names = {n.name if isinstance(x, ast.Import) else x.module for x in ast.walk(ast.parse(inspect.getsource(cp)))
             if isinstance(x, (ast.Import, ast.ImportFrom)) for n in x.names}
    assert not [n for n in names if n and any(w in n for w in ("ompl", "rclpy", "moveit", "move_pose"))]


def test_smoother_checks_every_vertex():
    """24/12/2026: path_ok bỏ qua các đỉnh nên cung bo góc dày điểm không được kiểm, đường đã lọc bị kéo vào trong biên."""
    ok = lambda q: np.linalg.norm(np.asarray(q)[:2]) >= 0.1                       # noqa: E731
    fine = np.zeros((41, 7))
    fine[:, 0] = np.linspace(-0.15, 0.15, 41)                # bước 0.43 độ < STEP: giữa hai đỉnh không có điểm kiểm nào
    assert not smooth.path_ok(fine, ok)
