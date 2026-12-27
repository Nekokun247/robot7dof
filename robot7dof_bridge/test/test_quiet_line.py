"""Đường thẳng êm (cbf_qp.quiet_line): khớp không quay đi rồi quay lại khi nâng / hạ.

Chạy: python3 -m pytest -q test/test_quiet_line.py   (không cần ROS)"""
import numpy as np
import pytest

from robot7dof_bridge import cbf_qp, kin

P = cbf_qp.CBFParams()
# (góc khớp độ, quãng nâng mm) đọc từ đoạn nâng / hạ của kịch bản S01, S02 trên robot ảo
CASES = [([35.1, 42.8, -16.2, -16.0, 6.2, -39.3, 21.1], 80), ([-20.7, 16.1, -7.5, 1.5, -4.8, -31.2, 27.0], -80), ([-21.5, 27.6, -7.1, 13.6, -5.1, -54.6, 28.9], 80), ([39.6, 49.5, -17.6, -29.8, -17.7, -18.6, -86.4], 80), ([-28.9, 36.1, -13.6, -38.8, 11.3, 33.2, 6.9], -80), ([-29.9, 42.3, -9.4, -22.3, 9.7, 10.4, 5.9], 80)]
POSES = [np.radians(c[0]) for c in CASES]


def up(q, mm=80.0):
    T = kin.fk(q)
    T[2, 3] += mm / 1000.0
    return T


def w(q):
    return kin.NullWeights(manip=kin.MANIP_GAIN, q_ref=q)


def test_back_deg():
    q = np.zeros((4, 7))
    q[:, 0], q[:, 1] = np.radians([0, 3, 1, 2]), np.radians([0, -1, -2, -5])
    assert cbf_qp.back_deg(q)[:3] == pytest.approx([4.0, 0.0, 0.0])
    assert not cbf_qp.back_deg(q[:1]).any()


@pytest.mark.parametrize("deg, mm", CASES)
def test_joints_turn_one_way(deg, mm):
    q = np.radians(deg)
    r0 = cbf_qp.track_line(q, up(q, mm), None, "cbf", P, v_lin=0.05, secondary=w(q))
    r = cbf_qp.quiet_line(q, up(q, mm), None, P, v_lin=0.05, secondary=w(q))
    assert r0.ok and r.ok and r.final_err[0] < 0.5 and r.final_err[1] < 0.5
    assert r.info["back_deg"][:6].sum() < 0.1 < cbf_qp.back_deg(r0.qs)[:6].sum()
    x = np.array([kin.fk(a)[:3, 3] for a in r.qs]) * 1000
    assert np.abs(x[:, :2] - x[0, :2]).max() < 1.0                       # vẫn là đường thẳng đứng


def test_caller_lock_and_direction_are_kept():
    q = POSES[1]
    r = cbf_qp.quiet_line(q, up(q, -60), None, P, v_lin=0.05, secondary=w(q), lock=(0,))
    assert np.ptp(np.array(r.qs)[:, 0]) == pytest.approx(0, abs=1e-9)
    for s in (1, -1):
        r = cbf_qp.quiet_line(q, up(q, -60), None, P, v_lin=0.05, secondary=w(q), one_way={0: s})
        assert (s * np.diff(np.array(r.qs)[:, 0]) >= -1e-9).all()


def _res(margin, ok=True, back=0.0):
    a, b = np.zeros(7), np.zeros(7)
    b[1] = 0.1
    qs = [a, b] if not back else [a, b + [0, back, 0, 0, 0, 0, 0], b]
    return kin.LineResult(ok, qs, 1.0 if ok else 0.4, min_margin_deg=margin, min_manip=kin.W_HOME)


def test_null_space_only_when_quiet_line_is_bad(monkeypatch):
    used = []

    def fake(q0, T, fn, method, prm, secondary=None, **k):
        used.append(secondary is not None)
        return _res(20.0 if secondary is not None else margin)
    monkeypatch.setattr(cbf_qp, "track_line", fake)
    margin = 18.0
    assert cbf_qp.quiet_line(None, None, None, P, secondary=1).min_margin_deg == 18.0 and used == [False]
    used.clear()
    margin = 5.0                                                         # sát giới hạn khớp: lấy đường có null-space
    assert cbf_qp.quiet_line(None, None, None, P, secondary=1).min_margin_deg == 20.0 and used == [False, True]


def test_nearly_equal_points_after_takeup_do_not_make_spikes():
    """Robot ảo 26/12 (S03, S07): sau quãng lấy rơ J1 là các điểm cách nhau phần nghìn độ, gia tốc sai phân thành gai,
    bridge nội suy vọt lố và giãn đoạn 2.4 s thành 10 s."""
    rb = pytest.importorskip("robot7dof_bridge.robot_bridge")
    from robot7dof_bridge.path_timing import MIN_STEP, drop_close, run_law
    d = np.array([0, 4.3, 2.2, 18.7, 1.5, -22.5, 4.8])
    line = np.linspace(0, 1, 80)[:, None] ** 4 * d                       # khởi hành rất chậm
    sweep = np.zeros((5, 7))
    sweep[:, 0] = -1.5 * np.linspace(1, 0.2, 5)
    raw = np.radians(np.vstack([sweep, line]))

    def lost(qs):
        ts, v, a = run_law(qs, 0.4)
        out = rb.quintic_resample(ts, np.degrees(qs), np.degrees(v), np.degrees(a), 0.005)[1]
        return cbf_qp.back_deg(np.radians(out))[:6].max()
    qs = drop_close(raw)
    assert np.allclose(qs[0], raw[0]) and np.allclose(qs[-1], raw[-1]) and np.abs(np.diff(qs, axis=0)).max(1).min() >= MIN_STEP - 1e-12
    assert lost(raw) > 1.0 and lost(qs) < 0.3


def test_drop_close_keeps_short_paths():
    from robot7dof_bridge.path_timing import drop_close
    a, b = np.zeros(7), np.full(7, 1e-6)
    assert len(drop_close([a])) == 1 and len(drop_close([a, b])) == 2 and len(drop_close([a, b, b])) == 2
