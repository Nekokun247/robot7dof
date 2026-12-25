"""Khử độ rơ J1: khoá J1 khi hạ thẳng, quay lấy rơ một chiều trước khi hạ, lập lại đường vẫn giữ hai điều đó."""
import math
import types

import numpy as np
import pytest

from robot7dof_bridge import cbf_qp, kin

pick_place = pytest.importorskip("robot7dof_bridge.pick_place")
STEP = math.radians(1.0)
BACKLASH = math.radians(0.27)                       # đo trên robot thật: ~2 mm ở bán kính 425 mm
# tư thế ngay trên marker 40, 42, 43 (robot ảo), tay thẳng đứng, TCP cao 172 mm
Q_UP = [np.radians(v) for v in ([-38.2, 7.4, 3.0, 23.2, 2.4, 30.3, -45.0], [44.6, 5.0, -2.0, 25.0, 2.0, 30.0, 49.0],
                                [-22.4, 36.0, 12.0, -8.0, 5.0, 30.0, -32.0])]


def down(q, mm):
    T = kin.fk(q).copy()
    T[2, 3] -= mm / 1000.0
    return T


def play(j1, b=BACKLASH, y0=None):
    """Mô hình rơ: đầu ra chỉ bị motor kéo theo khi chạm mép khe rộng b."""
    y = j1[0] if y0 is None else y0
    for u in j1:
        y = min(max(y, u - b / 2), u + b / 2)
    return y


@pytest.mark.parametrize("q", Q_UP)
def test_locked_line_keeps_j1_and_reaches_goal(q):
    T = down(q, 60.0)
    w = kin.NullWeights(q_ref=q)
    r = cbf_qp.track_line(q, T, None, "cbf", v_lin=0.05, secondary=w, lock=(0,))
    assert r.ok, r.reason
    Q = np.asarray(r.qs)
    assert np.ptp(Q[:, 0]) == 0.0
    assert np.linalg.norm(kin.fk(Q[-1])[:3, 3] - T[:3, 3]) < 5e-4


def test_lock_holds_next_to_an_obstacle():
    """Ràng buộc CBF đang hoạt động cũng không được làm J1 nhúc nhích, và khoảng an toàn vẫn giữ."""
    q = Q_UP[0]
    T = down(q, 60.0)
    p0 = kin.fk(q)[:3, 3]
    n = np.array([-1.0, 0.0, 0.0])
    wall = p0 + [0.0135, 0, 0]                      # mặt phẳng đứng cách đầu công cụ 13.5 mm

    def fn(x):
        p = kin.fk(x)[:3, 3]
        d = float(n @ (p - wall))
        return [kin.Proximity(d=d, k=7, p=p, n=n, body="tool_link", other="tường")] if d < 0.1 else []
    r = cbf_qp.track_line(q, T, fn, "cbf", v_lin=0.05, lock=(0,))
    assert np.ptp(np.asarray(r.qs)[:, 0]) == 0.0
    assert min(fn(x)[0].d for x in r.qs) > 0.0095


def test_unlocked_line_is_unchanged():
    q = Q_UP[2]
    a = cbf_qp.track_line(q, down(q, 60.0), None, "cbf", v_lin=0.05)
    b = cbf_qp.track_line(q, down(q, 60.0), None, "cbf", v_lin=0.05, lock=())
    assert np.array_equal(np.asarray(a.qs), np.asarray(b.qs))


class FakeMP:
    """MoveIt giả: line_own là CBF-QP thật không vật cản."""

    def __init__(self, q, fail=(), risk=(0.05, False, "")):
        self.q, self.fail, self.risk, self.calls = np.asarray(q, float), fail, risk, []
        self.cbf_params = cbf_qp.CBFParams()

    def arm_q(self):
        return self.q.copy()

    def path_risk(self, qs, _e):
        return self.risk

    def line_own(self, _f, p, R, start_q=None, exclude=(), partial=False, lock=(), one_way=None, **_k):
        self.calls.append("khoá" if lock else "một chiều" if one_way else "tự do")
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = R, p
        r = cbf_qp.track_line(self.q if start_q is None else start_q, T, None, "cbf", v_lin=0.05, lock=lock, one_way=one_way)
        r.ok = r.ok and self.calls[-1] not in self.fail
        return r


def make(mp, deg=1.0, line="cbf"):
    pp = pick_place.PickPlace.__new__(pick_place.PickPlace)
    pp._ghost_anchor = None
    pp.mp, pp.line, pp.excl, pp.p = mp, line, (), {**pick_place.DEF_PICK, "j1_takeup": deg}
    return pp


def test_sweep_and_switches():
    pp = make(FakeMP(Q_UP[0]))
    s = np.asarray(pp.j1_sweep(Q_UP[0], STEP))
    assert np.allclose(s[-1], Q_UP[0]) and s[0, 0] == pytest.approx(Q_UP[0][0] - STEP) and np.all(np.diff(s[:, 0]) > 0)
    assert np.all(s[:, 1:] == Q_UP[0][1:])
    assert pp.j1_sweep_ok(s, ())
    assert make(None, 0.0).j1_step() == 0.0 and pick_place.DEF_PICK["j1_takeup"] == 1.5 and make(None, line="own").j1_step() == 0.0
    near = make(FakeMP(Q_UP[0], risk=(0.004, False, "x")))
    assert not near.j1_sweep_ok(s, ())
    edge = Q_UP[0].copy()
    edge[0] = kin.Q_MIN[0] + math.radians(1.5)
    assert not pp.j1_sweep_ok(pp.j1_sweep(edge, STEP), ())


def test_fallback_order():
    T = down(Q_UP[0], 60.0)
    for fail, ok, kept, calls in (((), True, True, ["tự do", "khoá"]), (("khoá",), True, True, ["tự do", "khoá", "một chiều"]),
                                  (("khoá", "một chiều"), True, False, ["tự do", "khoá", "một chiều", "tự do"]),    # J1 tự do: lập lại đường êm
                                  (("tự do",), False, False, ["tự do"])):          # đường thường đã hỏng: không thử thêm
        mp = FakeMP(Q_UP[0], fail=fail)
        r, k = make(mp).precise_line(T[:3, 3], T[:3, :3], ())
        assert r.ok is ok and k is kept and mp.calls == calls


@pytest.mark.parametrize("deg", [1.0, -1.0])
@pytest.mark.parametrize("up", [False, True])
def test_one_way_line_runs_in_takeup_direction(deg, up):
    """Lập xuôi hay lập ngược từ đích lên, lúc chạy thật (đi xuống) J1 chỉ quay theo chiều lấy rơ."""
    q0 = Q_UP[2]
    T = down(q0, -60.0 if up else 60.0)
    r, kept = make(FakeMP(q0, fail=("khoá",)), deg).precise_line(T[:3, 3], T[:3, :3], (), up=up)
    j1 = np.asarray(r.qs)[:, 0]
    j1 = j1[::-1] if up else j1
    assert r.ok and kept and np.all(np.diff(j1) * np.sign(deg) >= -1e-9)
    assert np.linalg.norm(kin.fk(r.qs[-1])[:3, 3] - T[:3, 3]) < 5e-4


@pytest.mark.parametrize("deg", [1.0, -1.0])
def test_replan_before_takeup_sweeps_then_descends(deg):
    """Đang đứng ở đầu quãng lấy rơ thì phải lập lại: vẫn quay lấy rơ rồi mới hạ, và tới đúng đích."""
    step = math.radians(deg)
    q_pre = Q_UP[0].copy()
    q_pre[0] -= step
    pp, T = make(FakeMP(q_pre), deg), down(Q_UP[0], 60.0)
    r = pp._replan_line(T[:3, 3], T[:3, :3], False, True, q_pre)
    Q = np.asarray(r.qs)
    assert r.ok and Q[-1, 0] - Q[0, 0] == pytest.approx(step) and np.linalg.norm(kin.fk(Q[-1])[:3, 3] - T[:3, 3]) < 5e-4
    d = np.diff(Q[:, 0]) * np.sign(step)
    assert np.all(d >= 0)
    # sau khi lấy rơ, đầu ra luôn nằm ở cùng một mép khe, dù trước đó nó ở mép nào
    for y0 in (Q[0, 0] - BACKLASH / 2, Q[0, 0] + BACKLASH / 2):
        assert play(Q[:, 0], y0=y0) - Q[-1, 0] == pytest.approx(-np.sign(step) * BACKLASH / 2)


def test_replan_midway_does_not_sweep_next_to_the_object():
    q_pre = Q_UP[0].copy()
    q_pre[0] -= STEP
    pp, T = make(FakeMP(Q_UP[0])), down(Q_UP[0], 40.0)
    r = pp._replan_line(T[:3, 3], T[:3, :3], False, True, q_pre)
    assert r.ok and np.ptp(np.asarray(r.qs)[:, 0]) == 0.0
    r = pp._replan_line(T[:3, 3], T[:3, :3], False, True, None)              # đường cắt đôi của verify_calib: không có quãng lấy rơ
    assert r.ok and np.ptp(np.asarray(r.qs)[:, 0]) == 0.0


def _run_straight(path, goal, precise=True):
    """_straight với đường lập sẵn; trả về đường thật sự gửi đi."""
    sent = []
    mp = FakeMP(path[0])
    mp.exec_joint_path = lambda qs, _s, monitor=None: sent.append(np.asarray(qs)) or pick_place.MoveItErrorCodes.SUCCESS
    pp = make(mp)
    pp.approach_path, pp.approach_goal, pp.approach_info, pp.stats = path, goal, None, []
    pp.vision, mp.rec = types.SimpleNamespace(require=lambda *_a: None), None
    mp.pose = lambda _f: (kin.fk(mp.q)[:3, 3], kin.fk(mp.q)[:3, :3])
    pp.straight([0, 0, -60], 0.1, precise=precise)
    return sent


def test_planned_path_is_sent_whole():
    pp, T = make(FakeMP(Q_UP[0])), down(Q_UP[0], 60.0)
    line, _ = pp.precise_line(T[:3, 3], T[:3, :3], (), start_q=Q_UP[0])
    path = pp.j1_sweep(Q_UP[0], STEP)[:-1] + list(line.qs)
    sent = _run_straight(path, (T[:3, 3], T[:3, :3]))
    assert len(sent) == 1 and np.allclose(sent[0], path)


def test_prefers_posture_that_keeps_j1_side():
    """Cùng một hướng kẹp có hai nghiệm: nghiệm phải đổi chiều J1 đứng trước vẫn bị để sau, nhưng không bị bỏ."""
    bad, good = Q_UP[0] + 0.001, Q_UP[0]
    mp = FakeMP(good)
    mp.solve_ik = lambda *_a, **_k: [bad, good]
    mp.rank_solutions = lambda sols, **_k: [(q, 0, 0.1, dict(margin_deg=30.0, shape_rad=0.1, self_mm=50.0, obst_mm=60.0)) for q in sols]
    mp.dist_fn = lambda _e: (lambda _q: [])
    mp.robust_valid = lambda *_a, **_k: (True, "")

    def line_own(_f, _p, _R, start_q=None, lock=(), one_way=None, **_k):
        ok = not (lock or one_way) or np.allclose(start_q, good)
        return types.SimpleNamespace(ok=ok, fraction=1.0, reason="", qs=[np.asarray(start_q)] * 3, min_margin_deg=30.0,
                                     min_manip=kin.W_HOME, info={"d_min": 0.05})
    mp.line_own = line_own
    pp = make(mp)
    pp.max_plan_fail = 3
    T = kin.fk(good)
    c = ("thử", T[:3, :3], T[:3, 3] * 1000 + [0, 0, 80], T[:3, 3] * 1000, 28.0)
    got = list(pp.access_options([c], "vật", None, pick_place.new_count(), excl=()))
    assert [bool(o[12]) for o in got] == [False, True]
    assert np.allclose(got[0][6][1:], good[1:]) and got[0][6][0] == pytest.approx(good[0] - STEP)
