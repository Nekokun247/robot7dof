"""ROBOT7DOF_ELBOW=fold: ưu tiên dáng gập sâu ở chỗ gắp. Mặc định phải y như chưa có tuỳ chọn này."""
import math
import types

import numpy as np
import pytest

from robot7dof_bridge import kin

pick_access = pytest.importorskip("robot7dof_bridge.pick_access")
move_pose = pytest.importorskip("robot7dof_bridge.move_pose")

# ba nghiệm của cùng một điểm gắp (470, 400, 67), yaw 0
NEAR, MID, FOLD = (np.radians(v) for v in ([21.0, 54, 0, -39, 0, -15, 21], [12.0, 73, 37, -51, -36, -15, 35], [12.0, 88, 72, -52, -74, -9, 48]))
T = kin.fk(NEAR)


class MP:
    """MoveIt giả: solve_ik trả nghiệm gần hạt giống, rank_solutions là hàm thật."""
    rank_solutions = move_pose.MovePose.rank_solutions

    def __init__(self, sols=(NEAR, MID, FOLD), prox=()):
        self.sols, self.prox, self.seeds = sols, prox, []

    def arm_q(self):
        return np.zeros(7)

    def dist_fn(self, _e=()):
        return lambda q: list(self.prox)

    def refine_q(self, q, *_a, **_k):
        return np.asarray(q, float)

    def solve_ik(self, *_a, seed=None, **_k):
        self.seeds.append(seed)
        return [q for q in self.sols if (seed is None) == (q is not FOLD)]


def options(mp, grasp=True):
    pp = types.SimpleNamespace(mp=mp, line="cbf", low_ghosts=lambda _e: (), base_xy_mm=lambda: (70.0, 250.0))
    g = types.SimpleNamespace(kind=lambda _R: "", lever_mm=lambda *_a: 0.0, axes=None, auto=False) if grasp else None
    c = ("thử", T[:3, :3], np.array([470.0, 400.0, 155.0]), np.array([470.0, 400.0, 67.0]), 28.0)
    return [s for _c, sols in pick_access.PickAccess._cand_sols(pp, [c], (), grasp=g) for s in sols]


def test_default_never_asks_for_the_folded_pose(monkeypatch):
    for v in (None, "", "auto"):
        monkeypatch.delenv("ROBOT7DOF_ELBOW", raising=False) if v is None else monkeypatch.setenv("ROBOT7DOF_ELBOW", v)
        mp = MP()
        assert np.allclose(options(mp)[0], NEAR) and mp.seeds == [None]


def test_fold_is_preferred_at_the_grasp_only(monkeypatch):
    monkeypatch.setenv("ROBOT7DOF_ELBOW", "fold")
    assert np.allclose(options(MP())[0], FOLD)
    mp = MP()
    assert np.allclose(options(mp, grasp=False)[0], NEAR) and mp.seeds == [None]              # chỗ thả sát đế: như mặc định


def test_fold_gives_way_when_it_does_not_fit(monkeypatch):
    """Không có nghiệm gập, hoặc nghiệm gập sát giới hạn khớp: vẫn có tư thế để dùng, dáng thường đứng trước."""
    monkeypatch.setenv("ROBOT7DOF_ELBOW", "fold")
    assert len(options(MP(sols=(NEAR,)))) == 1
    tight = FOLD.copy()
    tight[2] = kin.Q_MAX[2] - math.radians(3.0)
    mp = MP()
    mp.solve_ik = lambda *_a, seed=None, **_k: [NEAR] if seed is None else [tight]
    assert np.allclose(options(mp)[0], NEAR)


def test_refining_does_not_undo_the_fold():
    """Bước nắn có thể kéo tay ra khỏi dáng gập: giữ nghiệm gốc nếu nó tốt hơn."""
    mp = MP()
    mp.refine_q = lambda q, *_a, **_k: MID.copy()
    assert np.allclose(mp.rank_solutions([FOLD], extra=kin.fold_penalty)[0], FOLD)
    assert np.allclose(mp.rank_solutions([FOLD])[0], MID)                                     # không có extra: như cũ


def test_wrong_value_is_refused(monkeypatch):
    monkeypatch.setenv("ROBOT7DOF_ELBOW", "far")
    with pytest.raises(pick_access.Fail):
        pick_access.elbow_fold()


def test_penalty_follows_j3():
    assert kin.fold_penalty(FOLD) == 0.0 < kin.fold_penalty(MID) < kin.fold_penalty(NEAR)
